"""search_manager 回归测试（纯本地 stub，不创建 ROS 节点、不触发运动）。

覆盖重点：
- /target_query 只注入词表（空=清除），永不触发；/search/trigger 才触发且要求词表非空；
- 词表/触发乱序的 0.5s 等待路径（成功与超时）；
- 启动与 _finish 强制发布 /search/mode=stop、/search/state=IDLE，_finish 发零并清残留；
- /search/mode 0.2s 授权心跳；
- /search/abort 从非 IDLE 回 IDLE/stop；
- 规划/导航服务未就绪或被拒时的 1s 有界重试与超时；
- 导航非 SUCCEEDED 回 IDLE；
- 扫视任意阶段 target_valid 立即切 TRACKING；
- 无航点 / 5s 无 robot_pose 回 IDLE。
"""

import json
import math
import os
import shutil
import sys
import tempfile
import unittest
from types import SimpleNamespace as _NS

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import ros_stubs as stubs  # noqa: E402


class SearchManagerTestBase(unittest.TestCase):
    def setUp(self):
        stubs.install()
        stubs.FakeThread.instances.clear()
        stubs.reset_rclpy_ok()
        self.clock = stubs.FakeClock()
        self.tmpdir = tempfile.mkdtemp(prefix='go2_sm_test_')
        self.addCleanup(shutil.rmtree, self.tmpdir, True)
        self.addCleanup(stubs.set_param_overrides, {})
        # 先加载共享词表模块，供 search_manager 的 `import query_state` 与路径校验用
        self.qstate = stubs.load_query_state_module()
        self.sm_mod = stubs.load_script_module(
            'go2_test_search_manager', 'scripts/search_manager.py')
        self.sm_mod.time = self.clock.time
        self.make_manager()

    # ------------------------------------------------------------ helpers
    def make_manager(self, **overrides):
        params = {
            'waypoints_file': os.path.join(self.tmpdir, 'waypoints.txt'),
            # 词表文件指向临时目录，不读写真实 ~/go2/target_query.txt
            'query_file': os.path.join(self.tmpdir, 'target_query.txt'),
        }
        params.update(overrides)
        stubs.set_param_overrides(params)
        try:
            sm = self.sm_mod.SearchManager()
        finally:
            stubs.set_param_overrides({})
        self.sm = sm
        self._amcl_autofeed = None
        # 测试注入钩子：发 initialpose 时投递「本任务新到达」的 AMCL 位姿。
        # 新语义（H-03）要求 AMCL 在 initialpose 之后到达，不再预置旧位姿。
        orig_publish = sm.init_pub.publish
        def _publish_initpose(msg):
            orig_publish(msg)
            feed = self._amcl_autofeed
            if feed is not None:
                self._amcl_autofeed = None
                self.feed_amcl(*feed)
        sm.init_pub.publish = _publish_initpose
        self.mode_pub = sm.mode_pub
        self.state_pub = sm.state_pub
        self.scan_pub = sm.scan_pub
        self.init_pub = sm.init_pub
        self.progress_pub = sm.progress_pub
        self.estop_pub = sm.estop_pub
        return sm

    def add_waypoint(self, x, y):
        self.sm._on_waypoint(stubs.make_pose(x, y))

    def feed_amcl(self, x, y, yaw=0.0, topic=None):
        """通过已注册的 /amcl_pose 订阅回调投递一条 map 系位姿。"""
        topic = topic or self.sm.amcl_pose_topic
        self.sm.deliver(topic, stubs.make_amcl_pose(x, y, yaw))

    def feed_robot_pose(self, x, y, yaw=0.0):
        """通过已注册的 bootstrap 订阅回调投递一条 uslam 系位姿。"""
        self.sm.deliver(self.sm.bootstrap_pose_topic,
                        stubs.make_pose(x, y, yaw=yaw))

    def last_progress(self):
        self.assertTrue(self.progress_pub.messages, '尚未发布 /search/progress')
        return json.loads(self.progress_pub.messages[-1].data)

    def start_search(self, waypoints=((1.0, 0.0),), robot_pose=(0.0, 0.0),
                     query='red cup', amcl_pose=(0.0, 0.0)):
        sm = self.sm
        if robot_pose is not None:
            sm.robot_pose = stubs.make_pose(*robot_pose)
        if amcl_pose is not None:
            # 模拟「发 initialpose 后本次任务新到达」的 AMCL（首次发布时注入）；
            # 需要验证晚到/无位姿的用例传 None 并自行 feed_amcl。
            self._amcl_autofeed = amcl_pose
        else:
            self._amcl_autofeed = None
        for x, y in waypoints:
            self.add_waypoint(x, y)
        if query is not None:
            sm._on_query(stubs.String(data=query))
        sm._on_trigger(stubs.Empty())
        sm._tick()   # IDLE -> INIT_WAIT
        return sm

    def to_planning(self, path_ready=True):
        sm = self.sm
        sm._tick()   # INIT_WAIT: 发 initialpose
        self.clock.advance(1.5)
        sm.path_client.wait_default = path_ready
        sm._tick()   # -> PLANNING（若服务就绪则发 path goal）
        return sm

    def complete_path(self, path_poses=((0.0, 0.0), (3.0, 0.0))):
        client = self.sm.path_client
        self.assertTrue(client.futures, '没有待完成的 path goal')
        handle = stubs.FakeGoalHandle(accepted=True)
        client.futures[-1].complete(handle)
        path = _NS(poses=[stubs.make_pose(x, y) for x, y in path_poses])
        handle.result_future.complete(
            _NS(result=_NS(path=path)))
        return handle

    def enter_nav(self, path_poses=((0.0, 0.0), (3.0, 0.0))):
        self.start_search(waypoints=[(3.0, 0.0)])
        self.to_planning(path_ready=True)
        self.complete_path(path_poses=path_poses)
        self.assertEqual(self.sm.state, 'NAV')
        return self.sm

    def put_in_nav(self, service_ready=True):
        """直接构造「正在导航」状态（比走完整流程更短，但仍用生产方法）。"""
        sm = self.sm
        sm._busy = True
        sm.scan_points = [(1.0, 0.0)]
        sm.nav_client.wait_default = service_ready
        sm._start_nav(0)
        return sm

    def complete_nav_accepted(self):
        client = self.sm.nav_client
        self.assertTrue(client.futures, '没有待完成的 nav goal')
        handle = stubs.FakeGoalHandle(accepted=True)
        client.futures[-1].complete(handle)
        return handle

    def enter_scan(self):
        self.enter_nav()
        handle = self.complete_nav_accepted()
        handle.result_future.complete(
            _NS(status=stubs.GoalStatus.STATUS_SUCCEEDED))
        self.sm._tick()   # NAV + _nav_done -> _scan_start()
        self.assertEqual(self.sm.state, 'SCAN')
        return handle


class StartupHeartbeatAbortTests(SearchManagerTestBase):
    def test_startup_publishes_stop_and_idle(self):
        self.assertEqual(self.sm.mode, 'stop')
        self.assertEqual(self.sm.state, 'IDLE')
        self.assertFalse(self.sm._busy)
        self.assertEqual([m.data for m in self.mode_pub.messages], ['stop'])
        self.assertEqual([m.data for m in self.state_pub.messages], ['IDLE'])

    def test_mode_heartbeat_republishes_current_mode_every_0_2s(self):
        sm = self.sm
        # 启动后第一次 tick 会补一次心跳（_hb_t 初值 0）
        sm._tick()
        self.assertEqual(len(self.mode_pub.messages), 2)
        self.assertEqual(self.mode_pub.messages[-1].data, 'stop')

        self.clock.advance(0.1)
        sm._tick()
        self.assertEqual(len(self.mode_pub.messages), 2, '未到周期不应重发')

        self.clock.advance(0.11)
        sm._tick()
        self.assertEqual(len(self.mode_pub.messages), 3)
        self.assertEqual(self.mode_pub.messages[-1].data, 'stop')

    def test_mode_heartbeat_keeps_republishing_scan_mode(self):
        self.enter_scan()
        sm = self.sm
        before = len(self.mode_pub.messages)
        self.assertEqual(self.mode_pub.messages[-1].data, 'scan')

        self.clock.advance(0.21)
        sm._tick()
        self.assertEqual(len(self.mode_pub.messages), before + 1)
        self.assertEqual(self.mode_pub.messages[-1].data, 'scan')
        self.assertEqual(sm.state, 'SCAN')

    def test_abort_from_idle_latches_estop_and_refreshes_stop(self):
        sm = self.sm
        mode_before = len(self.mode_pub.messages)
        state_before = len(self.state_pub.messages)
        estop_before = len(self.estop_pub.messages)
        sm._on_abort(stubs.Empty())
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(len(self.mode_pub.messages), mode_before + 1)
        self.assertEqual(self.mode_pub.messages[-1].data, 'stop')
        self.assertEqual(len(self.state_pub.messages), state_before)
        self.assertTrue(sm._estop_latched)
        self.assertEqual(len(self.estop_pub.messages), estop_before + 1)
        self.assertTrue(self.estop_pub.messages[-1].data)
        # 日志包含「急停锁存」
        warns = [m for lvl, m in sm.get_logger().records if lvl == 'warn']
        self.assertTrue(any('急停锁存' in m for m in warns), warns)

    def test_abort_from_nav_cancels_nav_and_returns_idle(self):
        sm = self.put_in_nav()
        handle = self.complete_nav_accepted()
        self.assertEqual(sm.state, 'NAV')
        self.assertEqual(sm.mode, 'nav')

        sm._on_abort(stubs.Empty())

        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertEqual(self.mode_pub.messages[-1].data, 'stop')
        self.assertEqual(handle.cancel_calls, 1)
        self.assertIsNone(sm._nav_handle)
        self.assertIsNone(sm._nav_goal)
        self.assertEqual(sm.scan_points, [])
        self.assertFalse(sm._busy)
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._pending_trigger)
        self.assertEqual(sm._plan_queue, [])
        self.assertIsNone(sm._plan_seg)
        self.assertEqual(sm._scan_phase, '')
        self.assertIsNone(sm._arrived_since)
        self.assertEqual(sm._track_t0, 0.0)
        # _finish 必定向 /cmd_vel_scan 发零
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))

    def test_abort_from_scan_returns_idle_and_stop(self):
        self.enter_scan()
        sm = self.sm
        self.assertEqual(sm.mode, 'scan')
        sm._on_abort(stubs.Empty())
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertEqual(self.mode_pub.messages[-1].data, 'stop')
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))

    def test_finish_forces_stop_even_when_mode_already_stop(self):
        self.start_search()
        self.to_planning()
        sm = self.sm
        self.assertEqual(sm.state, 'PLANNING')
        self.assertEqual(sm.mode, 'stop')   # 规划阶段本来不发运动授权

        mode_before = len(self.mode_pub.messages)
        state_before = len(self.state_pub.messages)
        sm._finish()

        self.assertEqual(len(self.mode_pub.messages), mode_before + 1,
                         'force=True：mode 未变化也必须重发 stop')
        self.assertEqual(self.mode_pub.messages[-1].data, 'stop')
        self.assertEqual(len(self.state_pub.messages), state_before + 1)
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertEqual(sm.state, 'IDLE')

    def test_finish_sends_zero_to_scan_and_clears_residuals(self):
        handle = self.enter_scan()
        sm = self.sm
        sm._scan_tick()   # prime 阶段发非零弧线
        self.assertNotEqual(self.scan_pub.messages[-1].linear.x, 0.0)

        sm._finish()

        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.linear.y, zero.angular.z),
                         (0.0, 0.0, 0.0))
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._pending_trigger)
        self.assertEqual(sm.scan_points, [])
        self.assertEqual(sm._plan_queue, [])
        self.assertIsNone(sm._plan_seg)
        self.assertIsNone(sm._nav_handle)
        self.assertIsNone(sm._nav_goal)
        self.assertEqual(sm._scan_phase, '')
        self.assertEqual(sm._nav_idx, 0)
        self.assertEqual(sm._nav_retry_at, 0.0)
        self.assertIsNone(sm._arrived_since)


class QueryTriggerTests(SearchManagerTestBase):
    def test_non_empty_query_only_injects_and_never_triggers(self):
        sm = self.sm
        sm._on_query(stubs.String(data='  red cup  '))
        self.assertEqual(sm.query, 'red cup')
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._pending_trigger)
        self.assertFalse(sm._busy)
        self.assertEqual(sm.state, 'IDLE')

        state_before = len(self.state_pub.messages)
        self.clock.advance(1.0)
        sm._tick()
        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertFalse(sm.triggered)
        self.assertEqual(len(self.state_pub.messages), state_before)
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])

    def test_empty_query_clears_vocab_without_trigger(self):
        sm = self.sm
        sm._on_query(stubs.String(data='red cup'))
        self.assertEqual(sm.query, 'red cup')
        sm._on_query(stubs.String(data='   '))
        self.assertEqual(sm.query, '')
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._busy)
        self.assertEqual(sm.state, 'IDLE')
        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)

    def test_trigger_with_empty_vocab_is_ignored_after_0_5s_timeout(self):
        sm = self.sm
        sm._on_trigger(stubs.Empty())
        self.assertTrue(sm._pending_trigger)
        self.assertFalse(sm.triggered)

        self.clock.advance(0.4)
        sm._tick()
        self.assertTrue(sm._pending_trigger, '0.4s 时仍应等待词表')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.state, 'IDLE')

        self.clock.advance(0.11)
        sm._tick()
        self.assertFalse(sm._pending_trigger)
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._busy)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.path_client.sent_goals, [])

        # 超时后词表才到，也不能补触发
        sm._on_query(stubs.String(data='red cup'))
        self.clock.advance(0.1)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertFalse(sm.triggered)
        self.assertEqual(sm.path_client.sent_goals, [])

    def test_trigger_before_query_accepts_when_query_arrives_within_0_5s(self):
        sm = self.sm
        sm._on_trigger(stubs.Empty())
        self.clock.advance(0.2)
        sm._on_query(stubs.String(data='red cup'))
        sm._tick()
        self.assertFalse(sm._pending_trigger)
        self.assertFalse(sm.triggered)
        self.assertTrue(sm._busy)
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertEqual(self.state_pub.messages[-1].data, 'INIT_WAIT')

    def test_trigger_before_query_times_out_even_if_query_arrives_later(self):
        sm = self.sm
        sm._on_trigger(stubs.Empty())
        self.clock.advance(0.6)
        sm._tick()
        self.assertFalse(sm._pending_trigger)

        sm._on_query(stubs.String(data='red cup'))
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertFalse(sm.triggered)

    def test_trigger_with_vocab_enters_init_wait(self):
        sm = self.sm
        sm._on_query(stubs.String(data='red cup'))
        sm._on_trigger(stubs.Empty())
        self.assertTrue(sm.triggered)
        self.assertEqual(sm.state, 'IDLE', '触发后要等下一次 tick 才启动')

        sm._tick()
        self.assertFalse(sm.triggered)
        self.assertTrue(sm._busy)
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertEqual(self.state_pub.messages[-1].data, 'INIT_WAIT')
        self.assertEqual(self.mode_pub.messages[-1].data, 'stop')

    def test_trigger_rejected_when_vocab_cleared_before_tick(self):
        sm = self.sm
        sm._on_query(stubs.String(data='red cup'))
        sm._on_trigger(stubs.Empty())
        sm._on_query(stubs.String(data=''))
        sm._tick()
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._busy)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.path_client.sent_goals, [])

    def test_trigger_ignored_when_not_idle(self):
        sm = self.put_in_nav()
        sm._on_trigger(stubs.Empty())
        self.assertFalse(sm._pending_trigger)
        self.assertFalse(sm.triggered)
        self.assertEqual(sm.state, 'NAV')


class PlanningTests(SearchManagerTestBase):
    def test_init_wait_sends_initialpose_then_planning_and_sends_goal(self):
        self.start_search(waypoints=[(1.0, 0.5)], robot_pose=(0.0, 0.0))
        sm = self.sm
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertEqual(len(self.init_pub.messages), 0)

        sm._tick()   # 发 initialpose
        self.assertEqual(len(self.init_pub.messages), 3)
        self.assertTrue(sm._init_pose_sent)
        first = self.init_pub.messages[0]
        self.assertEqual(first.header.frame_id, 'map')
        self.assertEqual(first.pose.covariance[0], 0.25)
        self.assertEqual(first.pose.covariance[7], 0.25)
        self.assertEqual(first.pose.covariance[35], 0.0685)

        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')
        self.assertEqual(self.state_pub.messages[-1].data, 'PLANNING')
        self.assertEqual(len(sm.path_client.sent_goals), 1)
        goal = sm.path_client.sent_goals[0]
        self.assertTrue(goal.use_start)
        self.assertEqual(goal.goal.pose.position.x, 1.0)
        self.assertEqual(goal.goal.pose.position.y, 0.5)
        self.assertEqual(goal.start.pose.position.x, 0.0)
        self.assertEqual(goal.start.pose.position.y, 0.0)
        self.assertEqual(sm.mode, 'stop')

    def test_path_goal_success_starts_nav_and_heads_to_scan(self):
        self.start_search(waypoints=[(3.0, 0.0)])
        self.to_planning()
        sm = self.sm
        self.assertEqual(sm.state, 'PLANNING')
        handle = self.complete_path()
        # 单个航点：path 回来后拆分扫视点并开始导航
        self.assertIsNone(sm._plan_seg)
        self.assertEqual(sm.state, 'NAV')
        self.assertEqual(sm.mode, 'nav')
        self.assertEqual(self.state_pub.messages[-1].data, 'NAV')
        self.assertEqual(len(sm.nav_client.sent_goals), 1)
        self.assertTrue(sm.scan_points)
        self.assertEqual(handle.accepted, True)

    def test_path_service_not_ready_retries_each_second_then_succeeds(self):
        self.start_search(waypoints=[(1.0, 0.0)])
        self.to_planning(path_ready=False)
        sm = self.sm
        self.assertEqual(sm.state, 'PLANNING')
        self.assertEqual(len(sm.path_client.sent_goals), 0)
        self.assertEqual(len(sm.path_client.wait_calls), 1)
        self.assertEqual(sm.path_client.wait_calls[0], 0.2)
        first_retry_at = sm._plan_retry_at
        self.assertAlmostEqual(first_retry_at, self.clock.t + 1.0, places=6)

        self.clock.advance(0.9)
        sm._tick()
        self.assertEqual(len(sm.path_client.wait_calls), 1,
                         '未到 1s 不应重试')

        self.clock.advance(0.11)
        sm._tick()
        self.assertEqual(len(sm.path_client.wait_calls), 2)
        self.assertEqual(sm.state, 'PLANNING')
        self.assertEqual(len(sm.path_client.sent_goals), 0)

        sm.path_client.wait_default = True
        self.clock.advance(1.05)
        sm._tick()
        self.assertEqual(len(sm.path_client.sent_goals), 1)
        self.assertEqual(sm.state, 'PLANNING')

    def test_path_goal_rejected_retries_after_one_second(self):
        self.start_search(waypoints=[(1.0, 0.0)])
        self.to_planning(path_ready=True)
        sm = self.sm
        rejected = stubs.FakeGoalHandle(accepted=False)
        sm.path_client.futures[-1].complete(rejected)
        self.assertEqual(sm.state, 'PLANNING')
        self.assertAlmostEqual(sm._plan_retry_at, self.clock.t + 1.0,
                               places=6)
        self.assertEqual(len(sm.path_client.sent_goals), 1)

        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(len(sm.path_client.sent_goals), 2)
        self.assertEqual(sm.state, 'PLANNING')

        # 第二次被接受并返回路径 → 进入 NAV
        self.complete_path()
        self.assertEqual(sm.state, 'NAV')

    def test_path_send_exception_retries(self):
        self.start_search(waypoints=[(1.0, 0.0)])
        self.to_planning(path_ready=True)
        sm = self.sm
        sm.path_client.futures[-1].fail(RuntimeError('send failed'))
        self.assertEqual(sm.state, 'PLANNING')
        self.assertAlmostEqual(sm._plan_retry_at, self.clock.t + 1.0,
                               places=6)
        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(len(sm.path_client.sent_goals), 2)

    def test_plan_retry_timeout_returns_idle(self):
        self.make_manager(plan_timeout=2.0)
        self.start_search(waypoints=[(1.0, 0.0)])
        self.to_planning(path_ready=False)
        sm = self.sm
        self.assertEqual(sm.state, 'PLANNING')
        self.assertTrue(sm._plan_retry_at)

        self.clock.advance(2.5)   # 超过 plan_timeout=2s
        sm._tick()

        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertIsNone(sm._plan_seg)

    def test_plan_tick_timeout_before_retry_due_returns_idle(self):
        # plan_timeout 小于 1s 重试间隔：由 _tick 的规划超时分支收尾
        self.make_manager(plan_timeout=0.5)
        self.start_search(waypoints=[(1.0, 0.0)])
        self.to_planning(path_ready=False)
        sm = self.sm
        self.assertEqual(sm.state, 'PLANNING')
        self.assertGreater(sm._plan_retry_at, sm._plan_t0 + 0.5)

        self.clock.advance(0.6)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)

    def test_no_waypoints_returns_idle_after_init_wait(self):
        self.start_search(waypoints=(), robot_pose=(0.0, 0.0))
        sm = self.sm
        self.assertEqual(sm.state, 'INIT_WAIT')
        sm._tick()                      # initialpose
        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.path_client.sent_goals, [])

    def test_no_robot_pose_returns_idle_after_5s(self):
        self.start_search(waypoints=[(1.0, 0.0)], robot_pose=None)
        sm = self.sm
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.clock.advance(4.9)
        sm._tick()
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertFalse(sm._init_pose_sent)

        self.clock.advance(0.2)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertEqual(self.init_pub.messages, [])


class NavigationTests(SearchManagerTestBase):
    def test_nav_service_not_ready_retries_then_times_out_to_idle(self):
        sm = self.put_in_nav(service_ready=False)
        self.assertEqual(sm.state, 'NAV')
        self.assertEqual(sm.mode, 'nav')
        self.assertEqual(len(sm.nav_client.sent_goals), 0)
        self.assertEqual(len(sm.nav_client.wait_calls), 1)
        self.assertEqual(sm.nav_client.wait_calls[0], 0.2)
        self.assertAlmostEqual(sm._nav_retry_at, self.clock.t + 1.0,
                               places=6)

        self.clock.advance(0.9)
        sm._tick()
        self.assertEqual(len(sm.nav_client.wait_calls), 1)

        self.clock.advance(0.11)
        sm._tick()
        self.assertEqual(len(sm.nav_client.wait_calls), 2)
        self.assertEqual(sm.state, 'NAV')

        self.clock.advance(25.0)   # 超过 nav_ready_timeout=20s
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertIsNone(sm._nav_goal)
        self.assertEqual(sm.nav_client.sent_goals, [])
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))

    def test_nav_goal_rejected_retries_within_deadline(self):
        sm = self.put_in_nav(service_ready=True)
        self.assertEqual(len(sm.nav_client.sent_goals), 1)
        rejected = stubs.FakeGoalHandle(accepted=False)
        sm.nav_client.futures[0].complete(rejected)
        self.assertEqual(sm.state, 'NAV')
        self.assertIsNone(sm._nav_handle)
        self.assertAlmostEqual(sm._nav_retry_at, self.clock.t + 1.0,
                               places=6)

        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(len(sm.nav_client.sent_goals), 2)
        self.assertEqual(sm.state, 'NAV')

        handle = self.complete_nav_accepted()
        self.assertIs(sm._nav_handle, handle)
        self.assertEqual(sm.state, 'NAV')

    def test_nav_send_exception_retries(self):
        sm = self.put_in_nav(service_ready=True)
        sm.nav_client.futures[0].fail(RuntimeError('send failed'))
        self.assertEqual(sm.state, 'NAV')
        self.assertAlmostEqual(sm._nav_retry_at, self.clock.t + 1.0,
                               places=6)
        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(len(sm.nav_client.sent_goals), 2)

    def test_nav_result_not_succeeded_returns_idle(self):
        sm = self.put_in_nav(service_ready=True)
        handle = self.complete_nav_accepted()
        handle.result_future.complete(
            _NS(status=stubs.GoalStatus.STATUS_ABORTED))

        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertFalse(sm._nav_done)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertIsNone(sm._nav_handle)
        self.assertIsNone(sm._nav_goal)
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))

    def test_nav_result_exception_returns_idle(self):
        sm = self.put_in_nav(service_ready=True)
        handle = self.complete_nav_accepted()
        handle.result_future.fail(RuntimeError('result failed'))
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)

    def test_nav_success_then_tick_starts_scan(self):
        self.enter_nav()
        sm = self.sm
        handle = self.complete_nav_accepted()
        handle.result_future.complete(
            _NS(status=stubs.GoalStatus.STATUS_SUCCEEDED))
        self.assertTrue(sm._nav_done)
        self.assertEqual(sm.state, 'NAV')

        sm._tick()
        self.assertFalse(sm._nav_done)
        self.assertEqual(sm.state, 'SCAN')
        self.assertEqual(sm.mode, 'scan')
        self.assertEqual(self.state_pub.messages[-1].data, 'SCAN')
        self.assertEqual(self.mode_pub.messages[-1].data, 'scan')
        self.assertEqual(sm._scan_phase, 'prime')

    def test_target_during_nav_cancels_nav_and_starts_tracking(self):
        sm = self.put_in_nav(service_ready=True)
        handle = self.complete_nav_accepted()
        sm._on_target(stubs.Target(valid=True, distance_m=2.0))
        self.assertTrue(sm.target_valid)

        sm._tick()

        self.assertEqual(handle.cancel_calls, 1)
        self.assertIsNone(sm._nav_handle)
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')
        self.assertEqual(self.state_pub.messages[-1].data, 'TRACKING')
        self.assertEqual(self.mode_pub.messages[-1].data, 'servo')
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))


class CoordinateSystemTests(SearchManagerTestBase):
    """坐标系修复：/amcl_pose（map）用于规划/任务位姿，robot_pose 仅 bootstrap。"""

    def test_defaults_and_topics(self):
        sm = self.sm
        self.assertEqual(sm.amcl_pose_topic, '/amcl_pose')
        self.assertEqual(sm.bootstrap_pose_topic, '/utlidar/robot_pose')
        self.assertEqual(sm.amcl_pose_timeout, 5.0)
        self.assertIsNone(sm.initial_pose_xy_yaw)
        self.assertIn('/amcl_pose', sm._subscriptions)
        self.assertIn('/utlidar/robot_pose', sm._subscriptions)
        self.assertIn('/search/progress', sm._publishers)
        self.assertEqual(sm.progress_pub.topic, '/search/progress')

    def test_planning_start_uses_amcl_while_initialpose_uses_robot_pose(self):
        self.start_search(waypoints=[(3.0, 0.5)], robot_pose=(9.0, 8.0),
                          amcl_pose=(1.5, 2.5))
        sm = self.sm
        self.assertEqual(sm.state, 'INIT_WAIT')

        # bootstrap 带 yaw：initialpose 仍应使用 robot_pose（uslam 系猜测）
        sm.robot_pose = stubs.make_pose(9.0, 8.0, yaw=0.7)
        sm._tick()
        self.assertEqual(len(self.init_pub.messages), 3)
        init = self.init_pub.messages[-1]
        self.assertAlmostEqual(init.pose.pose.position.x, 9.0)
        self.assertAlmostEqual(init.pose.pose.position.y, 8.0)
        self.assertAlmostEqual(init.pose.pose.orientation.z,
                               math.sin(0.35), places=6)
        self.assertAlmostEqual(init.pose.pose.orientation.w,
                               math.cos(0.35), places=6)

        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')
        self.assertEqual(len(sm.path_client.sent_goals), 1)
        goal = sm.path_client.sent_goals[0]
        self.assertTrue(goal.use_start)
        # 规划起点 = AMCL（map 系），不是 robot_pose
        self.assertAlmostEqual(goal.start.pose.position.x, 1.5)
        self.assertAlmostEqual(goal.start.pose.position.y, 2.5)
        self.assertAlmostEqual(goal.goal.pose.position.x, 3.0)
        self.assertAlmostEqual(goal.goal.pose.position.y, 0.5)

    def test_no_amcl_pose_times_out_and_aborts(self):
        self.make_manager(amcl_pose_timeout=5.0)
        self.start_search(waypoints=[(1.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=None)
        sm = self.sm
        self.assertEqual(sm.state, 'INIT_WAIT')
        sm._tick()   # 发 initialpose；随后等 /amcl_pose
        self.assertTrue(sm._init_pose_sent)
        self.assertEqual(len(self.init_pub.messages), 3)

        self.clock.advance(4.8)   # 距 initialpose 4.95s（含 sleep 0.15）仍等待
        sm._tick()
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertFalse(sm._amcl_ready)

        self.clock.advance(0.1)   # 超过 5s
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.scan_points, [])
        errors = [m for lvl, m in sm.get_logger().records if lvl == 'error']
        self.assertTrue(any('/amcl_pose' in m and '超时' in m for m in errors),
                        errors)
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['task_id'], 1)

    def test_amcl_late_arrival_waits_for_amcl_then_1_5s_then_plans(self):
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=None)
        sm = self.sm
        sm._tick()   # initialpose
        self.clock.advance(1.5)
        sm._tick()   # 还没 AMCL → 不能规划
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertFalse(sm._amcl_ready)
        self.assertEqual(sm.path_client.sent_goals, [])

        self.clock.advance(1.0)
        self.feed_amcl(4.0, 5.0)   # AMCL 晚到（仍在 amcl_pose_timeout 内）
        sm._tick()   # 观察到 AMCL，开始等 map→odom 1.5s
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertTrue(sm._amcl_ready)
        self.assertAlmostEqual(sm._t_init, self.clock.t)
        self.assertEqual(sm.path_client.sent_goals, [])

        self.clock.advance(1.6)
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')
        goal = sm.path_client.sent_goals[0]
        self.assertAlmostEqual(goal.start.pose.position.x, 4.0)
        self.assertAlmostEqual(goal.start.pose.position.y, 5.0)

    def test_amcl_received_before_initialpose_is_not_reused(self):
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=None)
        sm = self.sm
        self.feed_amcl(6.0, 7.0)   # 发 initialpose 前到达：旧值不算本次新位姿
        sm._tick()                 # 发 initialpose；不把旧位姿当新位姿
        self.assertFalse(sm._amcl_ready)
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'INIT_WAIT', '未收到新位姿不得规划')
        self.assertEqual(sm.path_client.sent_goals, [])

        self.feed_amcl(2.0, 1.0)   # 发 initialpose 后新到达的位姿
        sm._tick()
        self.assertTrue(sm._amcl_ready)
        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')
        goal = sm.path_client.sent_goals[0]
        self.assertAlmostEqual(goal.start.pose.position.x, 2.0)
        self.assertAlmostEqual(goal.start.pose.position.y, 1.0)

    def test_initial_pose_xy_yaw_override_replaces_robot_pose_bootstrap(self):
        self.make_manager(initial_pose_xy_yaw='4.0,-1.5,1.0')
        self.start_search(waypoints=[(4.0, 0.0)], robot_pose=None,
                          amcl_pose=(4.0, -1.5))
        sm = self.sm
        self.assertIsNone(sm.robot_pose)
        self.assertEqual(sm.initial_pose_xy_yaw, (4.0, -1.5, 1.0))

        sm._tick()   # 无 robot_pose 也应直接发 initialpose（无需等 5s）
        self.assertEqual(len(self.init_pub.messages), 3)
        init = self.init_pub.messages[-1]
        self.assertAlmostEqual(init.pose.pose.position.x, 4.0)
        self.assertAlmostEqual(init.pose.pose.position.y, -1.5)
        self.assertAlmostEqual(init.pose.pose.orientation.z,
                               math.sin(0.5), places=6)
        self.assertAlmostEqual(init.pose.pose.orientation.w,
                               math.cos(0.5), places=6)

        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')
        goal = sm.path_client.sent_goals[0]
        self.assertAlmostEqual(goal.start.pose.position.x, 4.0)
        self.assertAlmostEqual(goal.start.pose.position.y, -1.5)

    def test_custom_pose_topics_are_used(self):
        self.make_manager(amcl_pose_topic='/amcl_pose_custom',
                          bootstrap_pose_topic='/bootstrap_pose_custom')
        sm = self.sm
        self.assertIn('/amcl_pose_custom', sm._subscriptions)
        self.assertIn('/bootstrap_pose_custom', sm._subscriptions)
        self.assertNotIn('/amcl_pose', sm._subscriptions)
        self.assertNotIn('/utlidar/robot_pose', sm._subscriptions)
        self.assertEqual(sm.amcl_pose_topic, '/amcl_pose_custom')
        self.assertEqual(sm.bootstrap_pose_topic, '/bootstrap_pose_custom')

        self.start_search(waypoints=[(2.0, 0.0)], robot_pose=None,
                          amcl_pose=(0.0, 0.0))
        self.feed_robot_pose(1.0, 1.0)   # 走自定义 bootstrap 订阅
        sm._tick()
        self.assertEqual(len(self.init_pub.messages), 3)
        init = self.init_pub.messages[-1]
        self.assertAlmostEqual(init.pose.pose.position.x, 1.0)
        self.assertAlmostEqual(init.pose.pose.position.y, 1.0)
        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')


class TaskTimeoutTests(SearchManagerTestBase):
    def test_default_task_timeout_is_1800s(self):
        self.assertEqual(self.sm.task_timeout_sec, 1800.0)

    def test_task_timeout_in_init_wait_returns_idle(self):
        self.make_manager(task_timeout_sec=2.0)
        self.start_search(waypoints=[(1.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=None)
        sm = self.sm
        sm._tick()   # initialpose（带 0.15s 假 sleep）
        self.assertEqual(sm.state, 'INIT_WAIT')

        self.clock.advance(2.1)   # 总用时 > 2s（即使还在等 AMCL）
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertEqual(sm._task_t0, 0.0)
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['task_id'], 1)
        self.assertGreater(p['elapsed_sec'], 2.0)

    def test_task_timeout_in_nav_cancels_handle_and_finishes(self):
        self.make_manager(task_timeout_sec=10.0)
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        sm = self.sm
        sm._tick()                 # initialpose
        self.clock.advance(1.5)
        sm._tick()                 # PLANNING
        self.complete_path()       # -> NAV，发出 nav goal
        handle = self.complete_nav_accepted()
        self.assertEqual(sm.state, 'NAV')
        self.assertEqual(sm.mode, 'nav')

        self.clock.advance(10.1)   # 任务总用时远超 10s
        sm._tick()

        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.state_pub.messages[-1].data, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertIsNone(sm._nav_handle)
        self.assertIsNone(sm._nav_goal)
        self.assertEqual(sm._task_t0, 0.0)
        self.assertEqual(handle.cancel_calls, 1)
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
        errors = [m for lvl, m in sm.get_logger().records if lvl == 'error']
        self.assertTrue(any('任务总超时' in m for m in errors), errors)
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['task_id'], 1)
        self.assertGreater(p['elapsed_sec'], 10.0)

    def test_task_timeout_zero_disables_total_limit(self):
        self.make_manager(task_timeout_sec=0.0)
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        sm = self.sm
        sm._tick()
        self.clock.advance(1.5)
        sm._tick()
        self.complete_path()
        self.assertEqual(sm.state, 'NAV')

        self.clock.advance(5000.0)   # 远超默认 1800s
        sm._tick()
        self.assertEqual(sm.state, 'NAV')
        self.assertTrue(sm._busy)
        self.assertEqual(sm._task_t0 > 0.0, True)
        self.assertEqual(self.last_progress()['timeout_sec'], 0.0)


class ProgressTests(SearchManagerTestBase):
    def test_initial_idle_progress_fields(self):
        sm = self.sm
        self.assertTrue(self.progress_pub.messages)
        p = self.last_progress()
        self.assertEqual(p, {
            'state': 'IDLE',
            'task_id': 0,
            'started_at': None,
            'elapsed_sec': 0.0,
            'waypoints_total': 0,
            'scan_points_total': 0,
            'nav_idx': 0,
            'target_valid': False,
            'target_label': '',
            'timeout_sec': 1800.0,
            'estop': False,
            'search_mode': 'waypoint',
            'scan_in_place': False,
            'result': '',
            'options_rev': 0,
        })

    def test_progress_throttled_at_1hz_and_immediate_on_state_change(self):
        sm = self.sm
        n0 = len(self.progress_pub.messages)
        self.clock.advance(0.5)
        sm._tick()
        self.assertEqual(len(self.progress_pub.messages), n0,
                         '距上次发布不足 1s 不应重复发布')
        self.clock.advance(0.6)
        sm._tick()
        self.assertEqual(len(self.progress_pub.messages), n0 + 1)
        self.assertEqual(self.last_progress()['state'], 'IDLE')

        # 状态变化立即发（不等 1s）
        n1 = len(self.progress_pub.messages)
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        self.assertEqual(len(self.progress_pub.messages), n1 + 1)
        p = self.last_progress()
        self.assertEqual(p['state'], 'INIT_WAIT')
        self.assertEqual(p['task_id'], 1)
        self.assertAlmostEqual(p['started_at'], self.clock.t)

    def test_progress_publish_does_not_touch_state_mode_or_scan(self):
        sm = self.sm
        mode_n = len(self.mode_pub.messages)
        state_n = len(self.state_pub.messages)
        scan_n = len(self.scan_pub.messages)
        prog_n = len(self.progress_pub.messages)
        sm._publish_progress(force=True)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(len(self.mode_pub.messages), mode_n)
        self.assertEqual(len(self.state_pub.messages), state_n)
        self.assertEqual(len(self.scan_pub.messages), scan_n)
        self.assertEqual(len(self.progress_pub.messages), prog_n + 1)

    def test_progress_fields_through_planning_nav_scan_tracking_and_terminal(self):
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        sm = self.sm
        self.assertAlmostEqual(self.last_progress()['started_at'], 1000.0)
        p0 = self.last_progress()
        self.assertEqual(p0['state'], 'INIT_WAIT')
        self.assertEqual(p0['task_id'], 1)
        self.assertEqual(p0['waypoints_total'], 1)
        self.assertEqual(p0['scan_points_total'], 0)

        sm._tick()                  # initialpose
        self.clock.advance(1.5)
        sm._tick()                  # PLANNING
        p1 = self.last_progress()
        self.assertEqual(p1['state'], 'PLANNING')
        self.assertGreater(p1['elapsed_sec'], 0.0)
        self.assertEqual(p1['started_at'], p0['started_at'])

        self.complete_path()        # -> NAV
        p2 = self.last_progress()
        self.assertEqual(p2['state'], 'NAV')
        self.assertEqual(p2['scan_points_total'], len(sm.scan_points))
        self.assertGreater(p2['scan_points_total'], 0)
        self.assertEqual(p2['nav_idx'], 0)

        handle = self.complete_nav_accepted()
        handle.result_future.complete(
            _NS(status=stubs.GoalStatus.STATUS_SUCCEEDED))
        sm._tick()                  # -> SCAN
        p3 = self.last_progress()
        self.assertEqual(p3['state'], 'SCAN')
        self.assertEqual(p3['scan_points_total'], p2['scan_points_total'])

        sm._on_target(stubs.Target(valid=True, label='box', distance_m=1.0))
        sm._tick()                  # SCAN + valid -> TRACKING
        p4 = self.last_progress()
        self.assertEqual(p4['state'], 'TRACKING')
        self.assertTrue(p4['target_valid'])
        self.assertEqual(p4['target_label'], 'box')

        elapsed_before = p4['elapsed_sec']
        sm._finish()                # 终态立即发布
        p5 = self.last_progress()
        self.assertEqual(p5['state'], 'IDLE')
        self.assertEqual(p5['task_id'], 1)
        self.assertEqual(p5['scan_points_total'], p2['scan_points_total'])
        self.assertEqual(p5['nav_idx'], 0)
        self.assertFalse(p5['target_valid'], '_finish 重置目标有效性（H-04）')
        self.assertEqual(p5['target_label'], 'box')
        self.assertGreaterEqual(p5['elapsed_sec'], elapsed_before)
        self.assertEqual(sm._task_t0, 0.0)

        # 结束后 IDLE 的周期进度保留最后用时（不继续增长）
        final_elapsed = p5['elapsed_sec']
        self.clock.advance(5.0)
        sm._tick()
        p6 = self.last_progress()
        self.assertEqual(p6['state'], 'IDLE')
        self.assertEqual(p6['task_id'], 1)
        self.assertEqual(p6['elapsed_sec'], final_elapsed)

    def test_progress_task_id_increments_and_elapsed_resets_on_new_search(self):
        sm = self.sm
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        self.assertEqual(self.last_progress()['task_id'], 1)
        sm._finish()
        self.assertEqual(self.last_progress()['task_id'], 1)
        self.assertEqual(self.last_progress()['state'], 'IDLE')

        self.clock.advance(1.0)
        self.start_search(waypoints=(), robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        p = self.last_progress()
        self.assertEqual(p['task_id'], 2)
        self.assertEqual(p['state'], 'INIT_WAIT')
        self.assertAlmostEqual(p['started_at'], self.clock.t)
        self.assertEqual(p['elapsed_sec'], 0.0)
        self.assertEqual(p['scan_points_total'], 0)
        self.assertEqual(p['nav_idx'], 0)


class ScanTests(SearchManagerTestBase):
    def test_target_during_scan_tick_switches_to_tracking(self):
        self.enter_scan()
        sm = self.sm
        self.assertEqual(sm._scan_phase, 'prime')
        sm._on_target(stubs.Target(valid=True, distance_m=1.5))

        sm._tick()

        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')
        self.assertEqual(self.state_pub.messages[-1].data, 'TRACKING')
        self.assertEqual(self.mode_pub.messages[-1].data, 'servo')
        self.assertGreaterEqual(len(self.scan_pub.messages), 1)
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
        self.assertEqual(sm._track_t0, self.clock.t)
        self.assertIsNone(sm._arrived_since)

    def test_scan_tick_target_valid_in_every_phase_switches_to_tracking(self):
        for phase in ('prime', 'wait', 'turn', 'pause'):
            with self.subTest(phase=phase):
                sm = self.make_manager()
                sm._scan_start()   # 进入 SCAN / mode=scan
                self.assertEqual(sm.state, 'SCAN')
                self.assertEqual(sm.mode, 'scan')
                sm._scan_phase = phase
                sm._scan_t0 = self.clock.t
                sm._on_target(stubs.Target(valid=True, distance_m=1.5))
                self.assertEqual(sm._scan_dir, 0)

                sm._scan_tick()

                self.assertEqual(sm.state, 'TRACKING')
                self.assertEqual(sm.mode, 'servo')
                self.assertEqual(self.state_pub.messages[-1].data, 'TRACKING')
                self.assertEqual(self.mode_pub.messages[-1].data, 'servo')
                zero = self.scan_pub.messages[-1]
                self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
                self.assertEqual(sm._scan_dir, 0,
                                 '发现目标不应继续推进扫视方向')

    def test_scan_tick_without_target_advances_phases(self):
        self.enter_scan()
        sm = self.sm
        self.assertEqual(sm._scan_phase, 'prime')

        sm._scan_tick()
        prime = self.scan_pub.messages[-1]
        self.assertEqual((prime.linear.x, prime.angular.z), (0.15, 0.30))
        self.assertEqual(sm._scan_phase, 'prime')

        self.clock.advance(0.51)
        sm._scan_tick()
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
        self.assertEqual(sm._scan_phase, 'wait')
        self.assertEqual(sm.state, 'SCAN')

        self.clock.advance(0.51)
        sm._scan_tick()
        self.assertEqual(sm._scan_phase, 'turn')
        sm._scan_tick()
        turn = self.scan_pub.messages[-1]
        self.assertEqual((turn.linear.x, turn.angular.z), (0.0, sm.scan_wz))
        self.assertEqual(sm.state, 'SCAN')


class EstopLatchTests(SearchManagerTestBase):
    """C-07：/search/abort 锁存 + /search/estop 发布 + /search/reset 显式复位。"""

    def test_estop_topic_subscriptions_and_node_kwargs(self):
        sm = self.sm
        self.assertEqual(self.estop_pub.topic, '/search/estop')
        self.assertIn('/search/abort', sm._subscriptions)
        self.assertIn('/search/reset', sm._subscriptions)
        self.assertIn('/search/estop', sm._publishers)
        self.assertFalse(sm._estop_latched)
        self.assertTrue(self.estop_pub.messages)
        self.assertFalse(self.estop_pub.messages[-1].data)
        self.assertEqual(sm.init_kwargs.get('start_parameter_services'), False)
        self.assertFalse(sm.start_parameter_services)

    def test_abort_latches_and_rejects_direct_and_pending_trigger(self):
        sm = self.sm
        sm._on_abort(stubs.Empty())
        self.assertTrue(sm._estop_latched)
        self.assertTrue(self.estop_pub.messages[-1].data)

        # 直接 trigger 被拒（即使词表非空）
        sm._on_query(stubs.String(data='red cup'))
        sm._on_trigger(stubs.Empty())
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._pending_trigger)

        # 等待词表路径也不能突破锁存
        sm._on_query(stubs.String(data=''))
        sm._on_trigger(stubs.Empty())
        self.assertFalse(sm._pending_trigger)
        sm._on_query(stubs.String(data='red cup'))
        self.assertEqual(sm.state, 'IDLE')
        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        warns = [m for lvl, m in sm.get_logger().records if lvl == 'warn']
        self.assertTrue(any('急停' in m and '拒绝' in m for m in warns), warns)

    def test_abort_clears_pending_trigger_and_keeps_latch(self):
        sm = self.sm
        sm._on_trigger(stubs.Empty())   # 词表为空 → pending（0.5s 等待）
        self.assertTrue(sm._pending_trigger)
        sm._on_abort(stubs.Empty())
        self.assertFalse(sm._pending_trigger)
        self.assertFalse(sm.triggered)
        self.assertTrue(sm._estop_latched)
        sm._on_query(stubs.String(data='red cup'))
        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.path_client.sent_goals, [])

    def test_abort_during_nav_latches_finishes_and_progress_reports_estop(self):
        self.enter_nav()
        sm = self.sm
        handle = self.complete_nav_accepted()
        self.assertEqual(sm.state, 'NAV')
        sm._on_abort(stubs.Empty())
        self.assertTrue(sm._estop_latched)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(handle.cancel_calls, 1)
        self.assertIsNone(sm._nav_handle)
        self.assertFalse(sm._busy)
        self.assertEqual(sm._task_t0, 0.0)
        self.assertTrue(self.estop_pub.messages[-1].data)
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertTrue(p['estop'])

    def test_reset_clears_latch_without_starting_search_then_trigger_works(self):
        sm = self.sm
        sm._on_abort(stubs.Empty())
        self.assertTrue(sm._estop_latched)
        sm._on_query(stubs.String(data='red cup'))
        sm._on_reset(stubs.Empty())
        self.assertFalse(sm._estop_latched)
        self.assertFalse(self.estop_pub.messages[-1].data)
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.clock.advance(1.0)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE', '复位不触发任务')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.path_client.sent_goals, [])

        # 复位后仍需显式 /search/trigger 才开始
        sm._on_trigger(stubs.Empty())
        sm._tick()
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertTrue(sm._busy)

    def test_reset_is_idempotent_when_not_latched(self):
        sm = self.sm
        sm._on_reset(stubs.Empty())
        self.assertFalse(sm._estop_latched)
        self.assertFalse(self.estop_pub.messages[-1].data)
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)

    def test_estop_republished_periodically_within_one_second(self):
        sm = self.sm
        sm._on_abort(stubs.Empty())
        n = len(self.estop_pub.messages)
        self.clock.advance(0.4)
        sm._tick()
        self.assertEqual(len(self.estop_pub.messages), n, '0.4s 未到周期')
        self.clock.advance(0.2)
        sm._tick()
        self.assertEqual(len(self.estop_pub.messages), n + 1)
        self.assertTrue(self.estop_pub.messages[-1].data)

    def test_finish_without_abort_does_not_latch_estop(self):
        self.enter_scan()
        self.sm._finish()
        self.assertFalse(self.sm._estop_latched)
        self.assertFalse(self.estop_pub.messages[-1].data)


class AmclFreshnessTests(SearchManagerTestBase):
    """H-03：AMCL 位姿新鲜度 + 任务间重置。"""

    def test_defaults(self):
        self.assertEqual(self.sm.amcl_pose_max_age, 10.0)

    def test_stale_amcl_at_planning_returns_idle_without_planning(self):
        self.make_manager(amcl_pose_max_age=1.0)
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        sm = self.sm
        sm._tick()   # 发 initialpose + 本任务新 AMCL
        self.assertTrue(sm._amcl_ready)
        self.clock.advance(1.6)   # age > max_age=1.0，且已过 1.5s map→odom 等待
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertIsNone(sm.amcl_pose)
        errors = [m for lvl, m in sm.get_logger().records if lvl == 'error']
        self.assertTrue(any('AMCL' in m and '过期' in m for m in errors), errors)

    def test_build_plan_queue_rejects_missing_or_stale_amcl(self):
        sm = self.sm
        self.add_waypoint(3.0, 0.0)
        self.assertFalse(sm._build_plan_queue())
        self.assertEqual(sm._plan_queue, [])
        errors = [m for lvl, m in sm.get_logger().records if lvl == 'error']
        self.assertTrue(any('AMCL' in m and '缺失' in m for m in errors), errors)

        self.feed_amcl(1.0, 2.0)
        self.assertTrue(sm._build_plan_queue())
        self.assertEqual(len(sm._plan_queue), 1)
        self.assertAlmostEqual(
            sm._plan_queue[0][0].pose.position.x, 1.0)
        self.assertAlmostEqual(
            sm._plan_queue[0][1].pose.position.x, 3.0)

        self.clock.advance(10.01)   # 超过默认 max_age=10s
        self.assertFalse(sm._build_plan_queue())
        self.assertEqual(sm._plan_queue, [])

    def test_amcl_max_age_zero_disables_freshness_check(self):
        self.make_manager(amcl_pose_max_age=0.0)
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(1.0, 1.0))
        sm = self.sm
        sm._tick()
        self.clock.advance(100.0)   # 远大于 1.5s；陈旧检查已禁用
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')
        goal = sm.path_client.sent_goals[0]
        self.assertAlmostEqual(goal.start.pose.position.x, 1.0)

    def test_new_task_does_not_reuse_previous_task_amcl_pose(self):
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(5.0, 5.0))
        sm = self.sm
        sm._tick()   # initialpose + 新 AMCL(5,5)
        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')
        self.assertAlmostEqual(
            sm.path_client.sent_goals[0].start.pose.position.x, 5.0)
        sm._finish()
        self.assertIsNone(sm.amcl_pose)
        self.assertFalse(sm._amcl_ready)
        self.assertEqual(sm.amcl_pose_t, 0.0)
        path_goals_before = len(sm.path_client.sent_goals)

        # 第二次任务：发 initialpose 后必须先收到本次新位姿，不能沿用 (5,5)
        sm.waypoints = []
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=None)
        sm._tick()
        self.assertFalse(sm._amcl_ready)
        self.assertIsNone(sm.amcl_pose)
        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertEqual(len(sm.path_client.sent_goals), path_goals_before)

        self.feed_amcl(9.0, 9.0)
        sm._tick()
        self.assertTrue(sm._amcl_ready)
        self.clock.advance(1.5)
        sm._tick()
        self.assertEqual(sm.state, 'PLANNING')
        goal = sm.path_client.sent_goals[-1]
        self.assertAlmostEqual(goal.start.pose.position.x, 9.0)
        self.assertAlmostEqual(goal.start.pose.position.y, 9.0)

    def test_amcl_timeout_zero_waits_without_timeout(self):
        self.make_manager(amcl_pose_timeout=0.0)
        self.start_search(waypoints=[(1.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=None)
        sm = self.sm
        sm._tick()   # initialpose；无新 AMCL
        self.clock.advance(100.0)
        sm._tick()
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertFalse(sm._amcl_ready)


class TargetFreshnessTests(SearchManagerTestBase):
    """H-04：/target/state 新鲜度。"""

    def test_default_timeout_and_on_target_updates_timestamp(self):
        sm = self.sm
        self.assertEqual(sm.target_timeout_sec, 1.5)
        sm._on_target(stubs.Target(valid=True, distance_m=1.0, label='cup'))
        self.assertTrue(sm.target_valid)
        self.assertEqual(sm._target_t, self.clock.t)
        self.assertTrue(sm._target_fresh())
        sm._on_target(stubs.Target(valid=False))
        self.assertFalse(sm.target_valid)
        self.assertFalse(sm._target_fresh())

    def test_nav_does_not_start_tracking_on_stale_target(self):
        sm = self.put_in_nav(service_ready=True)
        handle = self.complete_nav_accepted()
        sm._on_target(stubs.Target(valid=True, distance_m=2.0))
        self.clock.advance(1.6)
        sm._tick()
        self.assertEqual(sm.state, 'NAV')
        self.assertEqual(handle.cancel_calls, 0)

        # 新鲜目标到达后仍可切 TRACKING
        sm._on_target(stubs.Target(valid=True, distance_m=2.0))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(handle.cancel_calls, 1)

    def test_scan_does_not_start_tracking_on_stale_target(self):
        self.enter_scan()
        sm = self.sm
        sm._on_target(stubs.Target(valid=True, distance_m=1.5))
        self.clock.advance(1.6)
        sm._tick()
        self.assertEqual(sm.state, 'SCAN')
        self.assertEqual(sm.mode, 'scan')

        sm._on_target(stubs.Target(valid=True, distance_m=1.5))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')

    def test_tracking_ends_when_target_stale(self):
        self.enter_scan()
        sm = self.sm
        sm._on_target(stubs.Target(valid=True, distance_m=1.5))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.clock.advance(1.6)
        sm._tick()
        # 丢失宽限内（默认 1.5s）：保持 TRACKING/mode=servo，不立即结束
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')
        self.assertIsNotNone(sm._track_lost_since)
        self.assertFalse(sm._last_result)
        # 超过 track_lost_grace_sec 仍无新鲜目标 → target_lost/IDLE/stop
        self.clock.advance(sm.track_lost_grace_sec + 0.01)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(sm._last_result, 'target_lost')
        self.assertFalse(sm.target_valid)
        self.assertFalse(sm._busy)
        self.assertIsNone(sm._track_lost_since)
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))

    def test_tracking_brief_invalid_keeps_tracking_heartbeat_and_recovers(self):
        self.enter_scan()
        sm = self.sm
        sm._on_target(stubs.Target(valid=True, distance_m=1.5))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')

        # 单次 valid=false：不立即结束，进入丢失宽限
        sm._on_target(stubs.Target(valid=False))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')
        self.assertTrue(sm._busy)
        self.assertIsNotNone(sm._track_lost_since)
        self.assertFalse(sm._last_result)
        self.assertEqual((self.scan_pub.messages[-1].linear.x,
                          self.scan_pub.messages[-1].angular.z), (0.0, 0.0))
        # 宽限内保持 mode=servo 心跳（mux 不失稳）
        modes_before = len(self.mode_pub.messages)
        self.clock.advance(0.21)
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertGreater(len(self.mode_pub.messages), modes_before)
        self.assertEqual(self.mode_pub.messages[-1].data, 'servo')

        # 宽限内目标恢复：清丢失计时、继续跟踪（不结束）
        self.clock.advance(0.1)
        sm._on_target(stubs.Target(valid=True, distance_m=1.5, label='cup'))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')
        self.assertTrue(sm._busy)
        self.assertIsNone(sm._track_lost_since)
        self.assertFalse(sm._last_result)
        logs = [m for lvl, m in sm.get_logger().records if lvl == 'info']
        self.assertTrue(any('目标恢复，继续跟踪' in m for m in logs), logs)

        # 复位后再次丢失：重新从本次时刻起算宽限，不沿用旧的丢失时间
        sm._on_target(stubs.Target(valid=False))
        sm._tick()
        self.assertEqual(sm._track_lost_since, self.clock.t)
        self.clock.advance(sm.track_lost_grace_sec - 0.1)
        sm._on_target(stubs.Target(valid=False))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.clock.advance(0.2)
        sm._on_target(stubs.Target(valid=False))
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(sm._last_result, 'target_lost')
        self.assertFalse(sm._busy)
        self.assertIsNone(sm._track_lost_since)

    def test_tracking_lost_grace_zero_disables_grace(self):
        self.make_manager(track_lost_grace_sec=0.0)
        sm = self.sm
        self.assertEqual(sm.track_lost_grace_sec, 0.0)
        self.put_in_nav(service_ready=True)
        self.complete_nav_accepted()
        sm._on_target(stubs.Target(valid=True, distance_m=2.0))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        sm._on_target(stubs.Target(valid=False))
        sm._tick()
        # 宽限禁用：保持旧行为，立即结束
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(sm._last_result, 'target_lost')
        self.assertFalse(sm._busy)
        self.assertIsNone(sm._track_lost_since)

    def test_tracking_abort_during_lost_grace_is_immediate(self):
        sm = self.sm
        sm._busy = True
        sm._start_track()
        sm._on_target(stubs.Target(valid=True, distance_m=1.5))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        sm._on_target(stubs.Target(valid=False))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertIsNotNone(sm._track_lost_since)

        sm._on_abort(stubs.Empty())
        self.assertTrue(sm._estop_latched)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertIsNone(sm._track_lost_since)
        self.assertEqual(sm._last_result, 'estop')
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['result'], 'estop')
        self.assertTrue(p['estop'])
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
        # 不等宽限：下一 tick 仍保持 IDLE/stop/锁存
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.last_progress()['result'], 'estop')

    def test_tracking_120s_timeout_still_applies_in_lost_grace(self):
        sm = self.sm
        sm._busy = True
        sm._start_track()
        sm._on_target(stubs.Target(valid=True, distance_m=1.5))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        for remain in (60.0, 59.0):
            self.clock.advance(remain)
            sm._on_target(stubs.Target(valid=True, distance_m=1.5))
            sm._tick()
            self.assertEqual(sm.state, 'TRACKING')
        # 约 119s，进入丢失宽限后跨过 120s：仍按 tracking 超时结束（不被宽限延长）
        sm._on_target(stubs.Target(valid=False))
        self.clock.advance(1.6)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(sm._last_result, 'timeout')
        self.assertFalse(sm._busy)

    def test_target_reset_on_start_and_finish(self):
        sm = self.sm
        sm._on_target(stubs.Target(valid=True, distance_m=1.0))
        self.assertTrue(sm.target_valid)
        self.start_search(waypoints=[(1.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        self.assertFalse(sm.target_valid)
        self.assertEqual(sm._target_t, 0.0)
        sm._on_target(stubs.Target(valid=True, distance_m=1.0))
        sm._finish()
        self.assertFalse(sm.target_valid)
        self.assertEqual(sm._target_t, 0.0)

    def test_target_timeout_zero_disables_timeout(self):
        self.make_manager(target_timeout_sec=0.0)
        sm = self.put_in_nav(service_ready=True)
        self.complete_nav_accepted()
        sm._on_target(stubs.Target(valid=True, distance_m=2.0))
        self.clock.advance(100.0)
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')


class AsyncGoalRaceTests(SearchManagerTestBase):
    """H-14：abort 后迟到的 action accepted/result 回调。"""

    def test_late_nav_accepted_after_abort_is_cancelled(self):
        sm = self.put_in_nav(service_ready=True)
        self.assertEqual(len(sm.nav_client.futures), 1)
        self.assertIsNone(sm._nav_handle)
        sm._on_abort(stubs.Empty())
        self.assertEqual(sm.state, 'IDLE')
        self.assertTrue(sm._estop_latched)

        handle = stubs.FakeGoalHandle(accepted=True)
        sm.nav_client.futures[-1].complete(handle)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(handle.result_future._callbacks, [],
                         '不得再注册结果回调等待')
        self.assertIsNone(sm._nav_handle)
        self.assertFalse(sm._nav_done)
        self.assertEqual(sm.state, 'IDLE')
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')

    def test_late_nav_accepted_after_finish_is_cancelled(self):
        sm = self.put_in_nav(service_ready=True)
        sm._finish()
        handle = stubs.FakeGoalHandle(accepted=True)
        sm.nav_client.futures[-1].complete(handle)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertIsNone(sm._nav_handle)
        self.assertFalse(sm._nav_done)
        self.assertEqual(sm.state, 'IDLE')

    def test_late_path_accepted_after_abort_is_cancelled(self):
        self.start_search(waypoints=[(3.0, 0.0)], robot_pose=(0.0, 0.0),
                          amcl_pose=(0.0, 0.0))
        sm = self.sm
        self.to_planning(path_ready=True)
        self.assertEqual(sm.state, 'PLANNING')
        self.assertEqual(len(sm.path_client.futures), 1)
        sm._on_abort(stubs.Empty())
        self.assertEqual(sm.state, 'IDLE')

        handle = stubs.FakeGoalHandle(accepted=True)
        sm.path_client.futures[-1].complete(handle)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(handle.result_future._callbacks, [])
        self.assertIsNone(sm._plan_handle)
        self.assertEqual(sm.state, 'IDLE')
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')

    def test_late_nav_result_after_abort_is_ignored(self):
        sm = self.put_in_nav(service_ready=True)
        handle = self.complete_nav_accepted()
        sm._on_abort(stubs.Empty())
        handle.result_future.complete(
            _NS(status=stubs.GoalStatus.STATUS_SUCCEEDED))
        self.assertFalse(sm._nav_done)
        self.assertEqual(sm.state, 'IDLE')


class QueryFilePathSecurityTests(SearchManagerTestBase):
    """C-04：Node 关闭参数服务 + query_file 路径限制。"""

    def test_node_disables_parameter_services(self):
        sm = self.sm
        self.assertEqual(sm.init_kwargs.get('start_parameter_services'), False)
        self.assertFalse(sm.start_parameter_services)

    def test_allowed_query_file_under_tmp_is_accepted_and_persisted(self):
        path = os.path.join(self.tmpdir, 'nested', 'target_query.txt')
        self.make_manager(query_file=path)
        sm = self.sm
        self.assertEqual(sm.query_file, os.path.realpath(path))
        sm._on_query(stubs.String(data=' red cup '))
        with open(path, 'r', encoding='utf-8') as f:
            self.assertEqual(f.read(), 'red cup')

    def test_query_file_outside_allowed_dirs_or_directory_falls_back(self):
        default = os.path.realpath(os.path.expanduser('~/go2/target_query.txt'))
        bad_paths = [
            '/etc/passwd',
            '/tmp',                                  # 目录必须拒绝
            os.path.join(self.tmpdir, '..', '..', 'etc', 'x.txt'),
        ]
        for bad in bad_paths:
            with self.subTest(bad=bad):
                self.make_manager(query_file=bad)
                self.assertEqual(self.sm.query_file, default)
                warns = [m for lvl, m in self.sm.get_logger().records
                         if lvl in ('warn', 'warning')]
                self.assertTrue(
                    any('query_file' in m and '回退' in m for m in warns),
                    warns)

    def test_query_state_helper_validation(self):
        q = self.qstate
        self.assertTrue(q.is_safe_query_path(
            os.path.join(self.tmpdir, 'q.txt')))
        self.assertFalse(q.is_safe_query_path('/etc/passwd'))
        self.assertFalse(q.is_safe_query_path('/tmp'))
        self.assertFalse(q.is_safe_query_path('/tmp/..'))
        self.assertEqual(
            q.resolve_query_file('/etc/passwd'),
            os.path.realpath(os.path.expanduser('~/go2/target_query.txt')))


class SearchOptionsTests(SearchManagerTestBase):
    """/search/options（waypoint/in_view + scan_in_place）与 in_view 流程。"""

    def send_options(self, payload):
        data = payload if isinstance(payload, str) else json.dumps(payload)
        self.sm._on_options(stubs.String(data=data))

    def start_in_view(self, scan_in_place=False, target=None, query='red cup'):
        sm = self.sm
        self.send_options({'mode': 'in_view',
                           'scan_in_place': bool(scan_in_place)})
        if target is not None:
            sm._on_target(target)
        if query is not None:
            sm._on_query(stubs.String(data=query))
        sm._on_trigger(stubs.Empty())
        sm._tick()
        return sm

    def warns(self):
        return [m for lvl, m in self.sm.get_logger().records
                if lvl in ('warn', 'warning')]

    # ------------------------------------------------------------ options 通道
    def test_defaults_subscription_and_idle_progress(self):
        sm = self.sm
        self.assertEqual(sm.search_mode, 'waypoint')
        self.assertFalse(sm.scan_in_place)
        self.assertIn('/search/options', sm._subscriptions)
        p = self.last_progress()
        self.assertEqual(p['search_mode'], 'waypoint')
        self.assertFalse(p['scan_in_place'])
        self.assertEqual(p['result'], '')
        self.assertEqual(p['options_rev'], 0)
        self.assertEqual(sm._options_rev, 0)

    def test_idle_accepts_options_without_triggering_or_touching_state(self):
        sm = self.sm
        state_before = len(self.state_pub.messages)
        mode_before = len(self.mode_pub.messages)
        self.send_options({'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(sm.search_mode, 'in_view')
        self.assertTrue(sm.scan_in_place)
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertFalse(sm.triggered)
        self.assertEqual(len(self.state_pub.messages), state_before,
                         '改选项不能改状态/发 /search/state')
        self.assertEqual(len(self.mode_pub.messages), mode_before,
                         '改选项不能发运动授权 /search/mode')
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(self.init_pub.messages, [])
        p = self.last_progress()
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertTrue(p['scan_in_place'])
        self.assertEqual(p['result'], '')
        self.assertEqual(p['state'], 'IDLE')
        # 只给一个字段：省略字段保持当前值
        self.send_options({'mode': 'waypoint'})
        self.assertEqual(sm.search_mode, 'waypoint')
        self.assertTrue(sm.scan_in_place)
        self.send_options({'scan_in_place': False})
        self.assertEqual(sm.search_mode, 'waypoint')
        self.assertFalse(sm.scan_in_place)

    def test_invalid_options_are_ignored_with_warning(self):
        sm = self.sm
        self.send_options({'mode': 'in_view', 'scan_in_place': True})
        rev_before = sm._options_rev
        before = len(self.warns())
        bad = [
            'not json', '{broken', '', 'null', '[]', '[1, 2]', '"in_view"',
            '42', '{}',
            {'mode': 'fly', 'scan_in_place': False},
            {'mode': 'in_view', 'scan_in_place': 1},
            {'mode': 'in_view', 'scan_in_place': 'true'},
            {'mode': 'in_view', 'scan_in_place': None},
            {'mode': True, 'scan_in_place': False},
            {'mode': None, 'scan_in_place': False},
            {'mode': 'waypoint', 'scan_in_place': False, 'rev': -1},
            {'mode': 'waypoint', 'scan_in_place': False, 'rev': True},
            {'mode': 'waypoint', 'scan_in_place': False, 'rev': '1'},
            {'mode': 'waypoint', 'scan_in_place': False, 'rev': 1.5},
            {'mode': 'waypoint', 'scan_in_place': False, 'rev': None},
        ]
        for payload in bad:
            self.send_options(payload)
            self.assertEqual(sm.search_mode, 'in_view',
                             '非法请求不得改变 mode：%r' % (payload,))
            self.assertTrue(sm.scan_in_place,
                            '非法请求不得改变 scan_in_place：%r' % (payload,))
            self.assertEqual(sm._options_rev, rev_before,
                             '非法请求不得改变 rev：%r' % (payload,))
        # 非字符串消息
        sm._on_options(stubs.String(data=None))
        self.assertEqual(sm.search_mode, 'in_view')
        self.assertTrue(sm.scan_in_place)
        self.assertEqual(sm._options_rev, rev_before)
        new_warns = self.warns()[before:]
        self.assertEqual(len(new_warns), len(bad) + 1, new_warns)
        for msg in new_warns:
            self.assertIn('/search/options', msg)
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertFalse(sm.triggered)

    def test_busy_states_reject_options_and_request_is_discarded(self):
        cases = ('NAV', 'SCAN', 'TRACKING')
        for case in cases:
            with self.subTest(state=case):
                # 每个子用例用独立航点文件，避免前一子用例写入的航点被重复加载
                sm = self.make_manager(waypoints_file=os.path.join(
                    self.tmpdir, 'wp_busy_%s.txt' % case.lower()))
                if case == 'NAV':
                    self.put_in_nav()
                elif case == 'SCAN':
                    self.enter_scan()
                else:
                    self.enter_scan()
                    sm._on_target(stubs.Target(valid=True, distance_m=1.5))
                    sm._tick()
                    self.assertEqual(sm.state, 'TRACKING')
                self.assertEqual(sm.state, case)
                self.assertTrue(sm._busy)
                rev_before = sm._options_rev
                self.send_options({'mode': 'in_view', 'scan_in_place': True,
                                   'rev': 9})
                self.assertEqual(sm.search_mode, 'waypoint',
                                 '任务中拒绝修改 mode')
                self.assertFalse(sm.scan_in_place,
                                 '任务中拒绝修改 scan_in_place')
                self.assertEqual(sm._options_rev, rev_before,
                                 '任务中拒绝/丢弃不得更新 rev')
                self.assertTrue(any('/search/options 拒绝' in m
                                    for m in self.warns()))
                self.assertEqual(sm.state, case)
                # 丢弃：任务结束后仍不生效（不排队到下次）
                sm._finish()
                self.assertEqual(sm.state, 'IDLE')
                self.assertEqual(sm.search_mode, 'waypoint')
                self.assertFalse(sm.scan_in_place)
                self.assertEqual(sm._options_rev, rev_before)
                p = self.last_progress()
                self.assertEqual(p['search_mode'], 'waypoint')
                self.assertFalse(p['scan_in_place'])
                self.assertEqual(p['options_rev'], rev_before)

    def test_options_rev_accepted_echoed_and_stale_rev_ignored(self):
        sm = self.sm
        self.assertEqual(sm._options_rev, 0)
        self.assertEqual(self.last_progress()['options_rev'], 0)
        self.send_options({'mode': 'in_view', 'scan_in_place': True,
                           'rev': 7})
        self.assertEqual(sm._options_rev, 7)
        self.assertEqual(sm.search_mode, 'in_view')
        self.assertTrue(sm.scan_in_place)
        p = self.last_progress()
        self.assertEqual(p['options_rev'], 7,
                         'IDLE 接受后立即在 progress 回显 options_rev')
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertTrue(p['scan_in_place'])
        # 更旧的 rev（迟到/乱序）不得覆盖已接受的新版本与选项
        self.send_options({'mode': 'waypoint', 'scan_in_place': False,
                           'rev': 6})
        self.assertEqual(sm._options_rev, 7)
        self.assertEqual(sm.search_mode, 'in_view')
        self.assertTrue(sm.scan_in_place)
        self.assertEqual(self.last_progress()['options_rev'], 7)
        self.assertTrue(any('rev=6 不大于' in m for m in self.warns()))
        # 重复的相同 rev 同样丢弃（rev 必须严格递增，不更新选项/版本）
        self.send_options({'mode': 'waypoint', 'scan_in_place': False,
                           'rev': 7})
        self.assertEqual(sm._options_rev, 7)
        self.assertEqual(sm.search_mode, 'in_view')
        self.assertTrue(sm.scan_in_place)
        self.assertEqual(self.last_progress()['options_rev'], 7)
        self.assertTrue(any('rev=7 不大于' in m for m in self.warns()))
        self.send_options({'mode': 'in_view', 'scan_in_place': False,
                           'rev': 8})
        self.assertEqual(sm._options_rev, 8)
        self.assertEqual(self.last_progress()['options_rev'], 8)
        # 不带 rev 的旧格式/直发消息仍接受，并在内部单调递增回显
        self.send_options({'mode': 'waypoint', 'scan_in_place': True})
        self.assertEqual(sm._options_rev, 9)
        self.assertEqual(self.last_progress()['options_rev'], 9)
        self.assertEqual(self.last_progress()['search_mode'], 'waypoint')
        self.assertTrue(self.last_progress()['scan_in_place'])

    def test_waypoint_scan_keeps_forward_prime_arc(self):
        # waypoint 模式到航点后的 SCAN 行为不变：仍保留 0.5s 前向预热弧线
        self.enter_scan()
        sm = self.sm
        self.assertEqual(sm.state, 'SCAN')
        self.assertEqual(sm.mode, 'scan')
        sm._tick()
        prime = self.scan_pub.messages[-1]
        self.assertEqual((prime.linear.x, prime.angular.z), (0.15, 0.30),
                         'waypoint SCAN 必须保留 prime 预热弧线')
        self.assertEqual(sm._scan_phase, 'prime')

    # ------------------------------------------------------------ in_view 流程
    def test_in_view_fresh_target_tracks_directly_without_nav_or_pose(self):
        sm = self.start_in_view(
            scan_in_place=False,
            target=stubs.Target(valid=True, distance_m=1.2, label='cup'))
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')
        self.assertTrue(sm._busy)
        self.assertIsNone(sm.amcl_pose)
        self.assertIsNone(sm.robot_pose)
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(sm.path_client.wait_calls, [])
        self.assertEqual(sm.nav_client.wait_calls, [])
        self.assertEqual(self.init_pub.messages, [],
                         'in_view 不得发 /initialpose')
        states = [m.data for m in self.state_pub.messages]
        for forbidden in ('INIT_WAIT', 'PLANNING', 'NAV'):
            self.assertNotIn(forbidden, states)
        self.assertEqual(states[-1], 'TRACKING')
        modes = [m.data for m in self.mode_pub.messages]
        self.assertNotIn('nav', modes)
        self.assertEqual(modes[-1], 'servo')
        p = self.last_progress()
        self.assertEqual(p['state'], 'TRACKING')
        self.assertEqual(p['task_id'], 1)
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertFalse(p['scan_in_place'])
        self.assertEqual(p['result'], '')
        self.assertEqual(p['waypoints_total'], 0)
        self.assertEqual(p['scan_points_total'], 0)
        self.assertEqual(p['nav_idx'], 0)
        self.assertFalse(p['estop'])

    def test_in_view_without_target_no_scan_finishes_no_target_without_motion(self):
        sm = self.start_in_view(scan_in_place=False, target=None)
        # 初始无目标宽限：进入 WAIT_TARGET（busy，但 mode=stop、零运动）
        self.assertEqual(sm.state, 'WAIT_TARGET')
        self.assertTrue(sm._busy)
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(sm.path_client.wait_calls, [])
        self.assertEqual(sm.nav_client.wait_calls, [])
        self.assertEqual(self.init_pub.messages, [])
        self.assertTrue(all(m.data == 'stop' for m in self.mode_pub.messages),
                        [m.data for m in self.mode_pub.messages])
        self.assertEqual(set(m.data for m in self.state_pub.messages),
                         {'IDLE', 'WAIT_TARGET'})
        for m in self.scan_pub.messages:
            self.assertEqual((m.linear.x, m.linear.y, m.angular.z),
                             (0.0, 0.0, 0.0),
                             '无目标等待/不扫视时不得发任何非零 /cmd_vel_scan')
        p = self.last_progress()
        self.assertEqual(p['state'], 'WAIT_TARGET')
        self.assertEqual(p['task_id'], 1)
        self.assertEqual(p['result'], '')
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertFalse(p['scan_in_place'])
        self.assertEqual(p['elapsed_sec'], 0.0)
        self.assertGreater(sm._task_t0, 0.0)
        # 宽限内仍无目标 → 超时结束 no_target/IDLE/stop（无运动）
        self.clock.advance(sm.in_view_no_target_grace_sec + 0.01)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertEqual(sm._wait_target_t0, 0.0)
        for m in self.scan_pub.messages:
            self.assertEqual((m.linear.x, m.linear.y, m.angular.z),
                             (0.0, 0.0, 0.0))
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['task_id'], 1)
        self.assertEqual(p['result'], 'no_target')
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertFalse(p['scan_in_place'])
        self.assertGreater(p['elapsed_sec'], 0.0)
        self.assertEqual(sm._task_t0, 0.0)
        self.assertTrue(any('no_target' in m for m in
                            [x for lvl, x in sm.get_logger().records
                             if lvl == 'info']))

    def test_in_view_wait_target_rejects_trigger_and_options_then_tracks(self):
        sm = self.start_in_view(scan_in_place=False, target=None)
        self.assertEqual(sm.state, 'WAIT_TARGET')
        self.assertTrue(sm._busy)
        rev_before = sm._options_rev
        warns_before = len(self.warns())

        # 等待期间任务视为 busy：重复触发与 options 都必须被拒绝（不排队）
        sm._on_trigger(stubs.Empty())
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._pending_trigger)
        self.send_options({'mode': 'waypoint', 'scan_in_place': True,
                           'rev': 9})
        self.assertEqual(sm.search_mode, 'in_view')
        self.assertFalse(sm.scan_in_place)
        self.assertEqual(sm._options_rev, rev_before)
        warns = self.warns()[warns_before:]
        self.assertTrue(any('不在 IDLE' in m for m in warns), warns)
        self.assertTrue(any('/search/options 拒绝' in m for m in warns), warns)
        p = self.last_progress()
        self.assertEqual(p['state'], 'WAIT_TARGET')
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertFalse(p['scan_in_place'])
        self.assertEqual(p['elapsed_sec'], 0.0)
        self.assertGreater(sm._task_t0, 0.0)

        # 宽限内出现新鲜目标 → TRACKING/servo（仍不导航/不发 initialpose）
        self.clock.advance(sm.in_view_no_target_grace_sec - 0.2)
        sm._tick()
        self.assertEqual(sm.state, 'WAIT_TARGET')
        sm._on_target(stubs.Target(valid=True, distance_m=1.2, label='cup'))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')
        self.assertTrue(sm._busy)
        self.assertEqual(sm._wait_target_t0, 0.0)
        self.assertIsNone(sm._track_lost_since)
        self.assertEqual(sm._track_t0, self.clock.t)
        p = self.last_progress()
        self.assertEqual(p['state'], 'TRACKING')
        self.assertEqual(p['task_id'], 1)
        self.assertEqual(p['result'], '')
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertFalse(p['scan_in_place'])
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(self.init_pub.messages, [])
        modes = [m.data for m in sm.mode_pub.messages]
        self.assertNotIn('nav', modes)
        self.assertNotIn('scan', modes)
        self.assertEqual(modes[-1], 'servo')
        for m in self.scan_pub.messages:
            self.assertEqual((m.linear.x, m.linear.y, m.angular.z),
                             (0.0, 0.0, 0.0))
        # 进入 TRACKING 后 options 仍拒绝，任务继续
        self.send_options({'mode': 'waypoint', 'scan_in_place': True,
                           'rev': 10})
        self.assertEqual(sm.search_mode, 'in_view')
        self.assertEqual(sm._options_rev, rev_before)

    def test_in_view_wait_target_abort_is_immediate(self):
        sm = self.start_in_view(scan_in_place=False, target=None)
        self.assertEqual(sm.state, 'WAIT_TARGET')
        sm._on_abort(stubs.Empty())
        self.assertTrue(sm._estop_latched)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertEqual(sm._wait_target_t0, 0.0)
        self.assertEqual(sm._last_result, 'estop')
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['result'], 'estop')
        self.assertTrue(p['estop'])
        self.assertEqual(self.init_pub.messages, [])
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        for m in self.scan_pub.messages:
            self.assertEqual((m.linear.x, m.linear.y, m.angular.z),
                             (0.0, 0.0, 0.0))
        # 锁存后即使目标出现也不能触发（不绕过急停）
        sm._on_target(stubs.Target(valid=True, distance_m=1.0))
        sm._on_trigger(stubs.Empty())
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._pending_trigger)
        self.clock.advance(0.2)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertEqual(self.last_progress()['result'], 'estop')

    def test_in_view_wait_target_disabled_grace_finishes_immediately(self):
        self.make_manager(in_view_no_target_grace_sec=0.0)
        sm = self.start_in_view(scan_in_place=False, target=None)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertEqual(sm._last_result, 'no_target')
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['result'], 'no_target')
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertEqual(p['elapsed_sec'], 0.0)
        self.assertEqual(sm._task_t0, 0.0)
        self.assertNotIn('WAIT_TARGET', [m.data for m in sm.state_pub.messages])
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(self.init_pub.messages, [])
        for m in self.scan_pub.messages:
            self.assertEqual((m.linear.x, m.linear.y, m.angular.z),
                             (0.0, 0.0, 0.0))

    def test_in_view_wait_target_task_timeout_still_finishes_timeout(self):
        self.make_manager(task_timeout_sec=0.5,
                          in_view_no_target_grace_sec=5.0)
        sm = self.start_in_view(scan_in_place=False, target=None)
        self.assertEqual(sm.state, 'WAIT_TARGET')
        self.clock.advance(0.51)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertEqual(sm._last_result, 'timeout')
        self.assertEqual(sm._wait_target_t0, 0.0)
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['result'], 'timeout')

    def test_in_view_without_target_scan_in_place_covers_full_circle_then_no_target(self):
        sm = self.start_in_view(scan_in_place=True, target=None)
        self.assertEqual(sm.state, 'SCAN')
        self.assertEqual(sm.mode, 'scan')
        self.assertEqual(self.init_pub.messages, [])
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])

        sm._tick()   # in_view prime：仅零速启动，不得有前向预热弧线
        prime = self.scan_pub.messages[-1]
        self.assertEqual((prime.linear.x, prime.angular.z), (0.0, 0.0))
        self.assertTrue(all(m.linear.x == 0.0 for m in self.scan_pub.messages),
                        'in_view SCAN 任何阶段（含 prime）都不得有非零 linear.x')
        p = self.last_progress()
        self.assertEqual(p['state'], 'SCAN')
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertTrue(p['scan_in_place'])
        self.assertEqual(p['scan_points_total'], 0)
        self.assertEqual(p['nav_idx'], 0)

        steps = 0
        while sm.state == 'SCAN' and steps < 400:
            self.clock.advance(0.25)
            sm._tick()
            steps += 1
        self.assertLess(steps, 400, '扫视一圈应在有限步数内结束')
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(sm.path_client.wait_calls, [])
        self.assertEqual(sm.nav_client.wait_calls, [])
        modes = [m.data for m in self.mode_pub.messages]
        self.assertNotIn('nav', modes)   # 扫完一圈不得转 nav/下一航点
        self.assertEqual(modes[-1], 'stop')
        self.assertTrue(any(m.angular.z > 0 for m in self.scan_pub.messages),
                        '扫视必须真实发过旋转指令')
        self.assertTrue(all(m.linear.x == 0.0 for m in self.scan_pub.messages),
                        'in_view 扫视全程仅原地转向：不得有非零 linear.x')
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['result'], 'no_target')
        self.assertEqual(p['search_mode'], 'in_view')
        self.assertTrue(p['scan_in_place'])
        self.assertEqual(sm._task_t0, 0.0)

    def test_in_view_scan_finds_target_and_tracks(self):
        sm = self.start_in_view(scan_in_place=True, target=None)
        self.assertEqual(sm.state, 'SCAN')
        self.assertEqual(sm.mode, 'scan')
        sm._tick()   # prime
        sm._on_target(stubs.Target(valid=True, distance_m=1.4, label='cup'))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(sm.mode, 'servo')
        self.assertTrue(all(m.linear.x == 0.0 for m in self.scan_pub.messages),
                        'in_view 扫视（含 prime）不得有非零 linear.x')
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(self.last_progress()['search_mode'], 'in_view')
        self.assertTrue(self.last_progress()['scan_in_place'])
        self.assertEqual(self.last_progress()['result'], '')

    def test_in_view_tracking_loses_target_ends_target_lost_without_rescan(self):
        for how in ('stale', 'invalid'):
            with self.subTest(how=how):
                sm = self.start_in_view(
                    scan_in_place=True,
                    target=stubs.Target(valid=True, distance_m=1.5))
                self.assertEqual(sm.state, 'TRACKING')
                if how == 'stale':
                    self.clock.advance(1.6)
                else:
                    sm._on_target(stubs.Target(valid=False))
                sm._tick()
                # 丢失宽限内：保持 TRACKING/mode=servo，不立即结束也不重扫
                self.assertEqual(sm.state, 'TRACKING')
                self.assertEqual(sm.mode, 'servo')
                self.assertTrue(sm._busy)
                self.assertIsNotNone(sm._track_lost_since)
                self.assertFalse(sm._last_result)
                self.assertEqual([m.data for m in self.mode_pub.messages
                                  if m.data == 'scan'], [],
                                 '丢目标不得重新扫视')
                # 超过宽限仍无新鲜目标 → 结束 target_lost/IDLE/stop
                self.clock.advance(sm.track_lost_grace_sec + 0.01)
                sm._tick()
                self.assertEqual(sm.state, 'IDLE')
                self.assertEqual(sm.mode, 'stop')
                self.assertFalse(sm._busy)
                self.assertEqual([m.data for m in self.mode_pub.messages
                                  if m.data == 'scan'], [],
                                 '丢目标不得重新扫视')
                for m in self.scan_pub.messages:
                    self.assertEqual((m.linear.x, m.angular.z), (0.0, 0.0))
                self.assertEqual(sm.path_client.sent_goals, [])
                self.assertEqual(sm.nav_client.sent_goals, [])
                p = self.last_progress()
                self.assertEqual(p['state'], 'IDLE')
                self.assertEqual(p['result'], 'target_lost')
                self.assertEqual(p['search_mode'], 'in_view')
                self.assertTrue(p['scan_in_place'])

    def test_in_view_tracking_arrival_stands_down_done(self):
        sm = self.start_in_view(
            scan_in_place=False,
            target=stubs.Target(valid=True, distance_m=self.sm.standoff_m))
        self.assertEqual(sm.state, 'TRACKING')
        sm._tick()   # 进入到位窗口开始 2s 计时
        self.assertIsNotNone(sm._arrived_since)
        self.assertEqual(len(sm.pose_pub.messages), 0)

        self.clock.advance(1.0)
        sm._on_target(stubs.Target(valid=True, distance_m=sm.standoff_m))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(len(sm.pose_pub.messages), 0)

        self.clock.advance(1.1)   # 距首次到位 2.1s
        sm._on_target(stubs.Target(valid=True, distance_m=sm.standoff_m))
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.pose_pub.messages[-1].data, 'stand_down')
        p = self.last_progress()
        self.assertEqual(p['state'], 'IDLE')
        self.assertEqual(p['result'], 'done')

    def test_tracking_arrival_timer_only_accumulates_while_target_fresh(self):
        sm = self.start_in_view(
            scan_in_place=False,
            target=stubs.Target(valid=True, distance_m=0.6))
        self.assertEqual(sm.state, 'TRACKING')
        sm._tick()   # 新鲜且在到位窗口 → 开始 2s 计时
        self.assertIsNotNone(sm._arrived_since)
        self.assertEqual(len(sm.pose_pub.messages), 0)

        # 丢失 0.9s（宽限内）：到位计时清零，不累计
        self.clock.advance(0.9)
        sm._on_target(stubs.Target(valid=False))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertIsNone(sm._arrived_since)

        # 目标恢复（宽限内）：到位计时重新开始
        self.clock.advance(0.1)
        sm._on_target(stubs.Target(valid=True, distance_m=0.6))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertIsNotNone(sm._arrived_since)
        self.assertIsNone(sm._track_lost_since)

        # 恢复后新鲜累计 1.5s：总时长虽已 2.5s，但丢失期不计 → 不 stand_down
        self.clock.advance(1.5)
        sm._on_target(stubs.Target(valid=True, distance_m=0.6))
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        self.assertEqual(len(sm.pose_pub.messages), 0)

        # 新鲜累计超过 2s → 到位 done
        self.clock.advance(0.6)
        sm._on_target(stubs.Target(valid=True, distance_m=0.6))
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm._last_result, 'done')
        self.assertEqual(sm.pose_pub.messages[-1].data, 'stand_down')

    def test_in_view_task_timeout_still_finishes_with_timeout(self):
        self.make_manager(task_timeout_sec=2.0)
        sm = self.start_in_view(
            scan_in_place=False,
            target=stubs.Target(valid=True, distance_m=1.0))
        self.assertEqual(sm.state, 'TRACKING')
        self.clock.advance(2.1)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        self.assertEqual(sm._task_t0, 0.0)
        p = self.last_progress()
        self.assertEqual(p['result'], 'timeout')
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))

    def test_in_view_abort_still_latches_and_blocks_next_trigger(self):
        sm = self.start_in_view(
            scan_in_place=False,
            target=stubs.Target(valid=True, distance_m=1.0))
        self.assertEqual(sm.state, 'TRACKING')
        sm._on_abort(stubs.Empty())
        self.assertTrue(sm._estop_latched)
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(sm.mode, 'stop')
        self.assertFalse(sm._busy)
        p = self.last_progress()
        self.assertEqual(p['result'], 'estop')
        self.assertTrue(p['estop'])
        zero = self.scan_pub.messages[-1]
        self.assertEqual((zero.linear.x, zero.angular.z), (0.0, 0.0))

        # in_view 模式也不绕过急停锁存的触发拒绝
        sm._on_target(stubs.Target(valid=True, distance_m=1.0))
        sm._on_trigger(stubs.Empty())
        self.assertFalse(sm.triggered)
        self.assertFalse(sm._pending_trigger)
        self.clock.advance(0.5)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(self.last_progress()['result'], 'estop')

    def test_result_is_kept_after_finish_and_cleared_on_next_task_start(self):
        sm = self.start_in_view(scan_in_place=False, target=None)
        # 初始宽限内结果为空，宽限超时后才是 no_target
        self.assertEqual(self.last_progress()['result'], '')
        self.clock.advance(sm.in_view_no_target_grace_sec + 0.01)
        sm._tick()
        self.assertEqual(self.last_progress()['result'], 'no_target')
        self.clock.advance(2.0)
        sm._tick()
        self.assertEqual(sm.state, 'IDLE')
        self.assertEqual(self.last_progress()['result'], 'no_target',
                         '结束后保留最终结果直到下次任务开始')

        sm._on_target(stubs.Target(valid=True, distance_m=1.0))
        sm._on_trigger(stubs.Empty())
        sm._tick()
        self.assertEqual(sm.state, 'TRACKING')
        p = self.last_progress()
        self.assertEqual(p['task_id'], 2)
        self.assertEqual(p['result'], '', '新任务开始时清空 result')
        self.assertEqual(p['search_mode'], 'in_view')

    def test_options_change_accepted_during_estop_latch_but_never_triggers(self):
        sm = self.sm
        sm._on_abort(stubs.Empty())
        self.assertTrue(sm._estop_latched)
        sm._on_query(stubs.String(data='red cup'))
        self.send_options({'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(sm.search_mode, 'in_view')
        self.assertTrue(sm.scan_in_place)
        self.assertTrue(sm._estop_latched)
        self.assertEqual(sm.state, 'IDLE')
        self.assertFalse(sm._busy)
        self.assertFalse(sm.triggered)
        self.assertEqual(sm.path_client.sent_goals, [])
        self.assertEqual(sm.nav_client.sent_goals, [])
        self.assertEqual(sm.mode, 'stop')
        self.assertEqual(self.last_progress()['search_mode'], 'in_view')
        self.assertEqual(self.last_progress()['result'], 'estop')

    def test_waypoint_default_after_invalid_options_still_uses_init_wait(self):
        sm = self.sm
        sm._on_options(stubs.String(data='{"mode":"nope","scan_in_place":true}'))
        self.assertEqual(sm.search_mode, 'waypoint')
        self.assertFalse(sm.scan_in_place)
        sm._on_query(stubs.String(data='red cup'))
        sm._on_trigger(stubs.Empty())
        sm._tick()
        self.assertEqual(sm.state, 'INIT_WAIT')
        self.assertEqual(self.last_progress()['search_mode'], 'waypoint')


if __name__ == '__main__':
    unittest.main()

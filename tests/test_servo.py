"""go2_servo 授权门控与默认安全回归测试（纯本地 stub，不创建真实 ROS 节点）。

覆盖：
- 默认 prime_gait=false、enable=false、dry_run=true；arm_topic=/search/mode，
  arm_timeout_sec=1.5；
- 未授权时即使 target valid 也只输出零（dry_run=false 时验证 pub 收到零 Twist）；
- stop/nav/scan 撤销授权；未知值不刷新心跳；
- 授权心跳超时（1.5s）后输出零并把状态重置回 INIT；
- 收到 /search/mode=servo 且有效目标后正常输出；
- 授权撤销后输出零并重置，重新授权后再按逻辑走；
- prime_gait=true 只在授权后才预热（启动/非授权期间不预热）；
- prime_gait=false 授权后直接跟踪（无预热弧线）；
- /search/abort：立即锁存急停、撤销授权、输出零、状态回 INIT（未授权/启动
  状态也生效）；锁存期间忽略 servo 心跳且不刷新 _arm_last_t；
- /search/reset：清急停锁存但不自动授权，需新的新鲜 servo 心跳；不清 _halted；
- 节点构造使用 start_parameter_services=False（C-04 关闭参数服务）；
- cmd_topic 默认 /cmd_vel_servo；
- 原有 lost_hold_sec / too-close / max_runtime / target_timeout 行为不回归；
- launch 默认参数安全。
"""

import json
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import ros_stubs as stubs  # noqa: E402


class LaserScan:
    """sensor_msgs/msg/LaserScan 的最小替身（按实测 /scan 字段构造）。"""

    def __init__(self, angle_min=-math.pi, angle_increment=math.radians(1.0),
                 range_min=0.0, range_max=10.0, ranges=None):
        self.angle_min = float(angle_min)
        self.angle_increment = float(angle_increment)
        self.angle_max = float(angle_min + (len(ranges or []) - 1)
                               * angle_increment)
        self.time_increment = 0.0
        self.scan_time = 0.1
        self.range_min = float(range_min)
        self.range_max = float(range_max)
        self.ranges = list(ranges or [])
        self.intensities = []


class ServoTestBase(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        stubs.install()
        # 自包含补 LaserScan 类型（不改共享 ros_stubs.py）
        sys.modules['sensor_msgs.msg'].LaserScan = LaserScan
        cls.mod = stubs.load_script_module(
            'go2_test_servo', 'src/go2_servo/go2_servo/servo_node.py')

    def setUp(self):
        stubs.reset_rclpy_ok()
        self.clock = stubs.FakeClock()
        self.mod.time = self.clock.time
        self.addCleanup(stubs.set_param_overrides, {})
        self.node = None
        self.pub = None

    # ------------------------------------------------------------ helpers
    def make_servo(self, **overrides):
        """按测试参数构造；不传时使用生产默认值。"""
        stubs.set_param_overrides(overrides)
        try:
            node = self.mod.Servo()
        finally:
            stubs.set_param_overrides({})
        self.node = node
        self.pub = node._pub
        return node

    def arm(self, node, mode='servo'):
        node._on_arm(stubs.String(data=mode))

    def abort(self, node):
        node._on_abort(stubs.Empty())

    def reset(self, node):
        node._on_reset(stubs.Empty())

    def target(self, node, valid=True, dx=200.0, dist=1.0):
        node._on_target(stubs.Target(
            valid=valid, dx_px=float(dx), distance_m=float(dist)))

    def scan(self, node, ranges=None, angle_min=-math.pi,
             angle_increment=math.radians(1.0),
             range_min=0.0, range_max=10.0):
        """默认注入一圈 10m（无遮挡）的新鲜 LaserScan；可传 ranges 覆盖。"""
        if ranges is None:
            ranges = [10.0] * 360
        node._on_scan(LaserScan(
            angle_min=angle_min, angle_increment=angle_increment,
            range_min=range_min, range_max=range_max, ranges=ranges))

    @staticmethod
    def front_index(angle_deg):
        """默认 -pi..pi、1° 步进扫描里 angle_deg 对应的数组下标。"""
        return int(round((math.radians(angle_deg) + math.pi)
                         / math.radians(1.0)))

    def tick(self, node):
        node._tick()

    def logs(self, node):
        return '\n'.join(msg for _level, msg in node.get_logger().records)

    def assert_zero(self, msg):
        self.assertEqual(msg.linear.x, 0.0)
        self.assertEqual(msg.linear.y, 0.0)
        self.assertEqual(msg.linear.z, 0.0)
        self.assertEqual(msg.angular.x, 0.0)
        self.assertEqual(msg.angular.y, 0.0)
        self.assertEqual(msg.angular.z, 0.0)


class DefaultsTests(ServoTestBase):

    def test_defaults_are_safe(self):
        node = self.make_servo()
        self.assertFalse(node.prime_gait, 'prime_gait 默认必须为 false')
        self.assertFalse(node.enable)
        self.assertTrue(node.dry_run)
        self.assertEqual(node.arm_topic, '/search/mode')
        self.assertEqual(node.arm_timeout_sec, 1.5)
        self.assertFalse(node._authorized)
        self.assertFalse(node._estop_latched)
        self.assertEqual(node.cmd_topic, '/cmd_vel_servo',
                         '节点默认输出 topic 应与部署一致')
        self.assertIs(node.init_kwargs.get('start_parameter_services'), False,
                      '必须用 start_parameter_services=False 关闭参数服务')
        self.assertFalse(node.start_parameter_services)

        # enable=false 时即使授权也不发布任何 Twist
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(self.pub.messages, [])

    def test_launch_defaults_are_safe(self):
        path = (stubs.REPO_ROOT / 'src' / 'go2_servo' / 'launch'
                / 'servo.launch.py')
        text = path.read_text(encoding='utf-8')
        for needle in (
                "DeclareLaunchArgument('cmd_topic', default_value='/cmd_vel_servo')",
                "DeclareLaunchArgument('enable', default_value='false')",
                "DeclareLaunchArgument('dry_run', default_value='true')",
                "DeclareLaunchArgument('prime_gait', default_value='false')",
                "DeclareLaunchArgument('arm_topic', default_value='/search/mode')",
                "DeclareLaunchArgument('arm_timeout_sec', default_value='1.5')",
                "DeclareLaunchArgument('min_distance_m', default_value='0.55')",
                "DeclareLaunchArgument('obstacle_topic', default_value='/scan')",
                "DeclareLaunchArgument('require_clear_scan', default_value='true')",
                "DeclareLaunchArgument('obstacle_stop_distance', default_value='0.55')",
                "DeclareLaunchArgument('obstacle_fov_deg', default_value='60.0')",
                "DeclareLaunchArgument('obstacle_timeout_sec', default_value='1.0')",
                "'cmd_topic': p('cmd_topic', str)",
                "'arm_topic': p('arm_topic', str)",
                "'arm_timeout_sec': p('arm_timeout_sec', float)",
                "'min_distance_m': p('min_distance_m', float)",
                "'obstacle_topic': p('obstacle_topic', str)",
                "'require_clear_scan': p('require_clear_scan', bool)",
                "'obstacle_stop_distance': p('obstacle_stop_distance', float)",
                "'obstacle_fov_deg': p('obstacle_fov_deg', float)",
                "'obstacle_timeout_sec': p('obstacle_timeout_sec', float)",
        ):
            self.assertIn(needle, text)


class AuthorizationTests(ServoTestBase):

    def test_unauthorized_with_valid_target_publishes_only_zero(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.target(node, valid=True, dx=200.0)
        self.target(node, valid=True, dx=-200.0)
        for _ in range(5):
            self.clock.advance(0.05)
            node._tick()
        self.assertTrue(self.pub.messages, '未授权时也应持续输出零')
        for msg in self.pub.messages:
            self.assert_zero(msg)
        self.assertEqual(node._state, self.mod.ST_INIT)
        self.assertEqual(node._last_out, (0.0, 0.0))
        self.assertFalse(node._authorized)

    def test_nav_stop_scan_revoke_authorization(self):
        for mode in ('stop', 'nav', 'scan'):
            with self.subTest(mode=mode):
                node = self.make_servo(enable=True, dry_run=False)
                self.arm(node, 'servo')
                self.target(node, valid=True, dx=200.0)
                self.clock.advance(0.05)
                node._tick()
                last = self.pub.messages[-1]
                self.assertNotEqual(last.angular.z, 0.0)

                self.arm(node, mode)
                self.assertFalse(node._authorized)
                self.clock.advance(0.05)
                self.target(node, valid=True, dx=200.0)
                node._tick()
                self.assert_zero(self.pub.messages[-1])
                self.assertEqual(node._state, self.mod.ST_INIT)

                # 后续 tick 仍为零，不残留跟踪输出
                for _ in range(3):
                    self.clock.advance(0.05)
                    node._tick()
                    self.assert_zero(self.pub.messages[-1])

    def test_authorized_servo_mode_with_valid_target_tracks(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, '  SeRvO  ')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        first = self.pub.messages[-1]
        self.assertEqual(first.linear.x, 0.0,
                         'prime_gait=false 时不应有预热前进')
        self.assertLess(first.angular.z, 0.0, 'sign=-1：dx>0 应右转（wz<0）')

        # 持续授权/目标保持，低通收敛到 max_wz
        for _ in range(40):
            self.clock.advance(0.05)
            self.arm(node, 'servo')
            self.target(node, valid=True, dx=200.0)
            node._tick()
        last = self.pub.messages[-1]
        self.assertEqual(last.linear.x, 0.0)
        self.assertAlmostEqual(last.angular.z, -node.max_wz, delta=0.01)
        self.assertEqual(node._state, self.mod.ST_TRACK)

    def test_heartbeat_timeout_zeroes_output_and_resets_state(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(1.49)
        self.target(node, valid=True, dx=200.0)   # 目标新鲜
        node._tick()
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)
        self.assertTrue(node._authorized)

        self.clock.advance(0.02)                  # 距 servo 心跳 1.51s > 1.5s
        self.target(node, valid=True, dx=200.0)   # 目标仍新鲜
        node._tick()
        self.assertFalse(node._authorized)
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(node._state, self.mod.ST_INIT)
        self.assertIn('授权心跳超时', self.logs(node))

        # 之后即使目标有效也保持零
        self.clock.advance(0.05)
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assert_zero(self.pub.messages[-1])

    def test_heartbeat_refresh_keeps_authorization(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.clock.advance(1.0)
        self.arm(node, 'servo')                   # 刷新
        self.clock.advance(0.6)                   # 距首次 1.6s、距刷新 0.6s
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assertTrue(node._authorized)
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

        self.clock.advance(0.91)                  # 距刷新 1.51s
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assertFalse(node._authorized)
        self.assert_zero(self.pub.messages[-1])

    def test_unknown_mode_does_not_refresh_heartbeat(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        arm_t = node._arm_last_t
        self.clock.advance(0.8)
        self.arm(node, 'fly')
        self.assertTrue(node._authorized, '未知值不改变授权')
        self.assertEqual(node._arm_last_t, arm_t,
                         '未知值不应刷新心跳时间戳')

        self.clock.advance(0.71)                  # 距 servo 1.51s
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assertFalse(node._authorized)
        self.assert_zero(self.pub.messages[-1])

    def test_unknown_mode_does_not_grant_authorization(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'fly')
        self.assertFalse(node._authorized)
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        for msg in self.pub.messages:
            self.assert_zero(msg)

    def test_reauthorization_tracks_again_after_reset(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

        self.arm(node, 'stop')
        self.clock.advance(0.05)
        node._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(node._state, self.mod.ST_INIT)

        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)
        self.assertEqual(node._state, self.mod.ST_TRACK)

    def test_dry_run_authorized_does_not_publish(self):
        node = self.make_servo(enable=True, dry_run=True)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(self.pub.messages, [])
        self.assertIn('[DRY]', self.logs(node))


class PrimeGaitTests(ServoTestBase):

    def test_prime_gait_true_waits_for_authorization(self):
        node = self.make_servo(enable=True, dry_run=False, prime_gait=True)
        self.target(node, valid=True, dx=200.0)
        for _ in range(10):
            self.clock.advance(0.05)
            node._tick()
        self.assertTrue(self.pub.messages)
        for msg in self.pub.messages:
            self.assert_zero(msg)
        self.assertEqual(node._state, self.mod.ST_INIT,
                         '未授权期间不能进入 PRIME/TRACK')

        # 授权后才开始预热（H-05：预热前进也要有新鲜无遮挡 /scan）
        self.arm(node, 'servo')
        self.scan(node)
        self.clock.advance(0.05)
        self.target(node, valid=True, dx=200.0)
        node._tick()
        prime = self.pub.messages[-1]
        self.assertEqual(prime.linear.x, node.prime_vx)
        self.assertEqual(prime.angular.z, node.prime_wz)
        self.assertEqual(node._state, self.mod.ST_PRIME)

    def test_prime_gait_only_on_authorized_then_settle_then_track(self):
        node = self.make_servo(enable=True, dry_run=False, prime_gait=True)
        self.arm(node, 'servo')
        self.scan(node)
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(node._state, self.mod.ST_PRIME)
        self.assertEqual(self.pub.messages[-1].linear.x, node.prime_vx)

        # 预热结束 -> SETTLE（发零）
        self.clock.advance(node.prime_duration)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assertEqual(node._state, self.mod.ST_SETTLE)
        self.assert_zero(self.pub.messages[-1])

        # settle 中仍为零
        self.clock.advance(1.0)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assertEqual(node._state, self.mod.ST_SETTLE)
        self.assert_zero(self.pub.messages[-1])

        # settle 结束 -> TRACK，开始按目标输出
        self.clock.advance(1.01)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assertEqual(node._state, self.mod.ST_TRACK)
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

    def test_deauthorization_during_prime_resets_to_init(self):
        node = self.make_servo(enable=True, dry_run=False, prime_gait=True)
        self.arm(node, 'servo')
        self.scan(node)
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(node._state, self.mod.ST_PRIME)

        self.arm(node, 'stop')
        self.clock.advance(0.05)
        node._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(node._state, self.mod.ST_INIT)

        # 重新授权后重新从 INIT 走（prime_gait=true 会再预热）
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(node._state, self.mod.ST_PRIME)
        self.assertEqual(self.pub.messages[-1].linear.x, node.prime_vx)

    def test_prime_gait_false_tracks_directly(self):
        node = self.make_servo(enable=True, dry_run=False, prime_gait=False)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(node._state, self.mod.ST_TRACK)
        last = self.pub.messages[-1]
        self.assertEqual(last.linear.x, 0.0)
        self.assertNotEqual(last.angular.z, 0.0)


class EstopTests(ServoTestBase):

    def test_abort_before_authorization_publishes_zero_and_latches(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.assertFalse(node._authorized)
        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.assertFalse(node._authorized)
        self.assertEqual(node._state, self.mod.ST_INIT)
        self.assertEqual(node._last_out, (0.0, 0.0))
        self.assertTrue(self.pub.messages, 'abort 应立即输出零')
        self.assert_zero(self.pub.messages[-1])
        self.assertIn('/search/abort', self.logs(node))

        # 锁存期间 servo 心跳不授权、不刷新 _arm_last_t
        self.arm(node, 'servo')
        self.assertFalse(node._authorized)
        self.assertIsNone(node._arm_last_t)
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(node._state, self.mod.ST_INIT)

        # reset 清锁存但不自动授权；仍要新的 servo 心跳
        self.reset(node)
        self.assertFalse(node._estop_latched)
        self.assertFalse(node._authorized)
        self.assertIsNone(node._arm_last_t)
        self.clock.advance(0.05)
        node._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(node._state, self.mod.ST_INIT)

        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertTrue(node._authorized)
        self.assertEqual(node._state, self.mod.ST_TRACK)
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

    def test_abort_when_authorized_zeroes_output_resets_and_requires_heartbeat(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.assertFalse(node._authorized)
        self.assertEqual(node._state, self.mod.ST_INIT)
        self.assertEqual(node._last_out, (0.0, 0.0))
        self.assert_zero(self.pub.messages[-1])
        self.assertIn('急停', self.logs(node))

        # 锁存期间心跳被忽略，tick 仍为零且保持 INIT
        self.arm(node, 'servo')
        self.assertFalse(node._authorized)
        self.assertIsNone(node._arm_last_t)
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(node._state, self.mod.ST_INIT)

        # reset 清锁存后不自动授权，直到新的 servo 心跳
        self.reset(node)
        self.assertFalse(node._estop_latched)
        self.assertFalse(node._authorized)
        self.assertIsNone(node._arm_last_t)
        self.clock.advance(0.05)
        node._tick()
        self.assert_zero(self.pub.messages[-1])

        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertTrue(node._authorized)
        self.assertEqual(node._state, self.mod.ST_TRACK)
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

    def test_abort_at_startup_with_enable_false_latches_without_publishing(self):
        node = self.make_servo()          # 生产默认 enable=false dry_run=true
        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.assertFalse(node._authorized)
        self.assertEqual(self.pub.messages, [],
                         'enable=false 时 abort 也不得发布任何 Twist')

        self.arm(node, 'servo')
        self.assertFalse(node._authorized)
        self.assertIsNone(node._arm_last_t)

        self.reset(node)
        self.assertFalse(node._estop_latched)
        self.arm(node, 'servo')
        self.assertTrue(node._authorized, 'reset 后收到新 servo 心跳应可重新授权')
        self.assertFalse(node._estop_latched)

    def test_reset_without_latch_does_not_deauthorize(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertTrue(node._authorized)
        self.reset(node)
        self.assertFalse(node._estop_latched)
        self.assertTrue(node._authorized, '未锁存时 reset 不应改变授权')
        self.clock.advance(0.05)
        node._tick()
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

    def test_reset_does_not_clear_halted(self):
        node = self.make_servo(
            enable=True, dry_run=False, max_runtime_sec=1.0)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

        self.clock.advance(0.97)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assertTrue(node._halted)
        self.assert_zero(self.pub.messages[-1])
        n = len(self.pub.messages)

        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.reset(node)
        self.assertFalse(node._estop_latched)
        self.assertTrue(node._halted, '/search/reset 不得清 _halted')
        self.assertFalse(node._authorized)

        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(len(self.pub.messages), n,
                         '已锁死节点不得再发布任何 Twist')
        self.assertTrue(node._halted)


class RegressionTests(ServoTestBase):

    def test_lost_hold_keeps_output_briefly_then_stops(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        held = self.pub.messages[-1].angular.z
        self.assertNotEqual(held, 0.0)

        # valid=false 立即到达，0.05s < lost_hold_sec(0.30) -> 保持上次输出
        self.target(node, valid=False)
        self.clock.advance(0.05)
        self.arm(node, 'servo')
        node._tick()
        self.assertAlmostEqual(self.pub.messages[-1].angular.z, held,
                               places=9)

        # 超过 lost_hold_sec -> 发零
        self.clock.advance(0.31)
        self.arm(node, 'servo')
        self.target(node, valid=False)
        node._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertIsNone(node._last_cmd)

    def test_too_close_stops_even_with_target(self):
        node = self.make_servo(
            enable=True, dry_run=False, enable_approach=True)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0, dist=0.30)  # < min_distance 0.55
        self.clock.advance(0.05)
        node._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(node._last_cmd, (0.0, 0.0))
        self.assertIn('最小', self.logs(node))

    def test_approach_min_vx_and_arrive_band(self):
        node = self.make_servo(
            enable=True, dry_run=False, enable_approach=True)
        self.arm(node, 'servo')
        self.scan(node)                                     # 新鲜且无遮挡
        self.target(node, valid=True, dx=200.0, dist=2.0)   # 远，需前进
        self.clock.advance(0.05)
        node._tick()
        self.assertGreaterEqual(self.pub.messages[-1].linear.x, node.min_vx)

        # 到位窗口内（0.60–0.80）vx=0
        self.clock.advance(0.05)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=0.0, dist=0.75)
        node._tick()
        self.assertEqual(self.pub.messages[-1].linear.x, 0.0)

    def test_target_timeout_when_authorized_publishes_zero(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

        self.clock.advance(1.51)                  # > target_timeout(1.5)
        self.arm(node, 'servo')                   # 授权仍有效
        node._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertIn('目标数据过期', self.logs(node))

    def test_max_runtime_halts_and_stops_publishing(self):
        node = self.make_servo(
            enable=True, dry_run=False, max_runtime_sec=1.0)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertNotEqual(self.pub.messages[-1].angular.z, 0.0)

        self.clock.advance(0.97)                  # 超过 max_runtime_sec
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        node._tick()
        self.assertTrue(node._halted)
        self.assert_zero(self.pub.messages[-1])
        self.assertIn('已锁死', self.logs(node))

        n = len(self.pub.messages)
        self.clock.advance(0.1)
        node._tick()
        self.assertEqual(len(self.pub.messages), n)


# ---------------------------------------------------------------- 避障门控 H-05
class ObstacleGateTests(ServoTestBase):

    def make_approach(self, **overrides):
        params = {'enable': True, 'dry_run': False, 'enable_approach': True}
        params.update(overrides)
        node = self.make_servo(**params)
        self.arm(node, 'servo')
        return node

    def test_obstacle_defaults_are_safe(self):
        node = self.make_servo()
        self.assertEqual(node.obstacle_topic, '/scan')
        self.assertTrue(node.require_clear_scan)
        self.assertEqual(node.obstacle_stop_distance, 0.55)
        self.assertEqual(node.obstacle_fov_deg, 60.0)
        self.assertEqual(node.obstacle_timeout_sec, 1.0)
        self.assertIn('前进避障门控', self.logs(node))

    def test_clear_scan_allows_forward(self):
        node = self.make_approach()
        self.scan(node)
        self.target(node, valid=True, dx=200.0, dist=2.0)
        self.clock.advance(0.05)
        node._tick()
        last = self.pub.messages[-1]
        self.assertGreater(last.linear.x, 0.0)
        self.assertLess(last.angular.z, 0.0)

    def test_front_obstacle_blocks_vx_but_keeps_turning(self):
        node = self.make_approach()
        ranges = [10.0] * 360
        ranges[self.front_index(0.0)] = 0.40
        self.scan(node, ranges=ranges)
        self.target(node, valid=True, dx=200.0, dist=2.0)
        self.clock.advance(0.05)
        node._tick()
        last = self.pub.messages[-1]
        self.assertEqual(last.linear.x, 0.0, '前方障碍必须强制 vx=0')
        self.assertNotEqual(last.angular.z, 0.0, '避障只约束 vx，不影响转向 wz')
        self.assertEqual(node._last_cmd[0], 0.0)
        self.assertIn('禁止前进', self.logs(node))

    def test_fov_boundary_inclusive_and_outside_ignored(self):
        for angle, blocked in ((30.0, True), (-30.0, True),
                               (31.0, False), (-31.0, False),
                               (90.0, False), (179.0, False)):
            with self.subTest(angle=angle):
                node = self.make_approach()
                ranges = [10.0] * 360
                ranges[self.front_index(angle)] = 0.40
                self.scan(node, ranges=ranges)
                self.target(node, valid=True, dx=0.0, dist=2.0)
                self.clock.advance(0.05)
                node._tick()
                vx = self.pub.messages[-1].linear.x
                if blocked:
                    self.assertEqual(vx, 0.0, '扇区边界角度应计入')
                else:
                    self.assertGreater(vx, 0.0, '扇区外障碍应忽略')

    def test_nan_inf_out_of_range_mixed_with_obstacle_still_blocks(self):
        node = self.make_approach()
        ranges = [10.0] * 360
        ranges[self.front_index(0.0)] = 0.40
        ranges[self.front_index(5.0)] = float('nan')
        ranges[self.front_index(10.0)] = float('inf')
        ranges[self.front_index(15.0)] = -float('inf')
        ranges[self.front_index(20.0)] = 11.0       # > range_max
        ranges[self.front_index(-10.0)] = -0.5      # < range_min
        self.scan(node, ranges=ranges)
        self.target(node, valid=True, dx=0.0, dist=2.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(self.pub.messages[-1].linear.x, 0.0)

    def test_invalid_readings_ignored_when_other_clear_readings_exist(self):
        for bad in (float('nan'), float('inf'), -float('inf'), 11.0, -0.5):
            with self.subTest(bad=bad):
                node = self.make_approach()
                ranges = [10.0] * 360
                ranges[self.front_index(0.0)] = bad
                self.scan(node, ranges=ranges)
                self.target(node, valid=True, dx=0.0, dist=2.0)
                self.clock.advance(0.05)
                node._tick()
                self.assertGreater(self.pub.messages[-1].linear.x, 0.0)

    def test_all_invalid_readings_in_fov_fail_safe(self):
        for bad in (float('nan'), float('inf'), 11.0):
            with self.subTest(bad=bad):
                node = self.make_approach()
                self.scan(node, ranges=[bad] * 360)
                self.target(node, valid=True, dx=0.0, dist=2.0)
                self.clock.advance(0.05)
                node._tick()
                self.assertEqual(self.pub.messages[-1].linear.x, 0.0,
                                 '前方扇区无任何有限有效读数应按无数据 fail-safe')

    def test_truncated_or_empty_ranges_fail_safe(self):
        cases = (
            ('empty', []),
            ('truncated_no_front', [10.0] * 100),   # -180°..-81°，覆盖不到 ±30°
        )
        for name, ranges in cases:
            with self.subTest(case=name):
                node = self.make_approach()
                self.scan(node, ranges=ranges)
                self.target(node, valid=True, dx=0.0, dist=2.0)
                self.clock.advance(0.05)
                node._tick()
                self.assertEqual(self.pub.messages[-1].linear.x, 0.0)

    def test_narrow_scan_not_covering_front_fails_safe(self):
        node = self.make_approach()
        # 只覆盖 60°..70°，不含前方 ±30°
        self.scan(node, ranges=[10.0] * 10,
                  angle_min=math.radians(60.0),
                  angle_increment=math.radians(1.0))
        self.target(node, valid=True, dx=0.0, dist=2.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(self.pub.messages[-1].linear.x, 0.0)

    def test_missing_or_stale_scan_blocks_forward_but_turning_works(self):
        node = self.make_approach()
        # 从未收到 /scan：vx=0，但转向仍按 dx 计算
        self.target(node, valid=True, dx=200.0, dist=2.0)
        self.clock.advance(0.05)
        node._tick()
        last = self.pub.messages[-1]
        self.assertEqual(last.linear.x, 0.0)
        self.assertNotEqual(last.angular.z, 0.0)

        # 收到新鲜扫描后允许前进
        self.scan(node)
        self.clock.advance(0.05)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0, dist=2.0)
        node._tick()
        self.assertGreater(self.pub.messages[-1].linear.x, 0.0)

        # 扫描过期 >1.0s：再次 vx=0（arm 心跳仍新鲜）
        self.clock.advance(1.01)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0, dist=2.0)
        node._tick()
        last = self.pub.messages[-1]
        self.assertEqual(last.linear.x, 0.0)
        self.assertNotEqual(last.angular.z, 0.0)
        self.assertIn('扫描超时', self.logs(node))

    def test_require_clear_scan_false_bypasses_gate(self):
        node = self.make_approach(require_clear_scan=False)
        self.target(node, valid=True, dx=0.0, dist=2.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertGreater(self.pub.messages[-1].linear.x, 0.0,
                           '关闭避障门控后恢复旧行为（不检查 /scan）')
        self.assertIn('require_clear_scan=false', self.logs(node))

    def test_prime_gait_forward_also_gated(self):
        node = self.make_servo(
            enable=True, dry_run=False, prime_gait=True)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=0.0, dist=2.0)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(node._state, self.mod.ST_PRIME)
        last = self.pub.messages[-1]
        self.assertEqual(last.linear.x, 0.0, '无扫描时预热也不得前进')
        self.assertEqual(last.angular.z, node.prime_wz, '转向保持')

        self.scan(node)
        self.clock.advance(0.05)
        self.arm(node, 'servo')
        node._tick()
        self.assertEqual(self.pub.messages[-1].linear.x, node.prime_vx)

    def test_lost_hold_forward_also_gated(self):
        node = self.make_approach()
        self.scan(node)
        self.target(node, valid=True, dx=200.0, dist=2.0)
        self.clock.advance(0.05)
        node._tick()
        held_wz = self.pub.messages[-1].angular.z
        self.assertGreater(self.pub.messages[-1].linear.x, 0.0)

        # 目标短暂丢失（lost_hold 内），同时前方出现障碍：保持转向但不前进
        ranges = [10.0] * 360
        ranges[self.front_index(0.0)] = 0.40
        self.scan(node, ranges=ranges)
        self.target(node, valid=False)
        self.clock.advance(0.05)
        self.arm(node, 'servo')
        node._tick()
        last = self.pub.messages[-1]
        self.assertEqual(last.linear.x, 0.0)
        self.assertAlmostEqual(last.angular.z, held_wz, places=9)

    def test_min_distance_and_standoff_validation(self):
        for overrides in (
                {'min_distance_m': 0.70, 'standoff_m': 0.70},
                {'min_distance_m': 0.80, 'standoff_m': 0.70},
                {'obstacle_stop_distance': 0.0},
                {'obstacle_fov_deg': 0.0},
                {'obstacle_fov_deg': 400.0},
                {'obstacle_timeout_sec': 0.0},
                {'obstacle_topic': ''},
        ):
            with self.subTest(overrides=overrides):
                with self.assertRaises(ValueError):
                    self.make_servo(**overrides)

    def test_min_distance_default_is_more_safe_than_old_launch(self):
        node = self.make_servo(enable=True, dry_run=False, enable_approach=True)
        self.assertLess(node.min_distance_m, node.standoff_m)
        self.assertLessEqual(node.min_distance_m, node.obstacle_stop_distance)


class StatusHeartbeatTests(ServoTestBase):
    """只读状态心跳 /go2/servo/status（约 1 Hz，字段与关键状态）。"""

    def status(self, node):
        node._publish_status()
        self.assertTrue(node.status_pub.messages,
                        '状态心跳应发布到 /go2/servo/status')
        return json.loads(node.status_pub.messages[-1].data)

    def test_status_publisher_topic_timer_and_initial_fields(self):
        node = self.make_servo()
        self.assertEqual(node.status_pub.topic, '/go2/servo/status')
        self.assertIs(node.status_pub.msg_type, stubs.String)
        self.assertIn(1.0, [t.period for t in node._timers],
                      '状态心跳应约 1 Hz（定时器周期 1.0s）')
        st = self.status(node)
        for key in ('online', 'authorized', 'estop', 'halted', 'enable',
                    'dry_run', 'state', 'reason'):
            self.assertIn(key, st)
        self.assertIs(st['online'], True)
        self.assertIs(st['authorized'], False)
        self.assertIs(st['estop'], False)
        self.assertIs(st['halted'], False)
        self.assertIs(st['enable'], False)
        self.assertIs(st['dry_run'], True)
        self.assertEqual(st['state'], 'INIT')
        self.assertEqual(st['reason'], 'disabled')
        # 只读遥测：enable=false 时发布状态也不输出 Twist
        self.assertEqual(self.pub.messages, [])

    def test_status_dry_run_and_tracking_state(self):
        node = self.make_servo(enable=True, dry_run=True)
        st = self.status(node)
        self.assertIs(st['enable'], True)
        self.assertIs(st['dry_run'], True)
        self.assertIs(st['authorized'], False)
        self.assertEqual(st['state'], 'INIT')
        self.assertEqual(st['reason'], 'dry_run')

        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        st = self.status(node)
        self.assertIs(st['authorized'], True)
        self.assertIs(st['dry_run'], True)
        self.assertEqual(st['state'], 'TRACK')
        self.assertEqual(st['reason'], 'dry_run')
        self.assertEqual(self.pub.messages, [], 'dry_run 不发布 Twist')

    def test_status_authorized_reason_and_revoke(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.target(node, valid=True, dx=200.0)
        self.clock.advance(0.05)
        node._tick()
        st = self.status(node)
        self.assertIs(st['authorized'], True)
        self.assertIs(st['dry_run'], False)
        self.assertEqual(st['state'], 'TRACK')
        self.assertEqual(st['reason'], 'authorized')

        self.arm(node, 'stop')
        self.clock.advance(0.05)
        node._tick()
        st = self.status(node)
        self.assertIs(st['authorized'], False)
        self.assertEqual(st['state'], 'INIT')
        self.assertEqual(st['reason'], 'idle')

    def test_status_estop_and_reset(self):
        node = self.make_servo(enable=True, dry_run=False)
        self.arm(node, 'servo')
        self.abort(node)
        st = self.status(node)
        self.assertIs(st['estop'], True)
        self.assertIs(st['authorized'], False)
        self.assertEqual(st['state'], 'INIT')
        self.assertEqual(st['reason'], 'estop')

        self.reset(node)
        st = self.status(node)
        self.assertIs(st['estop'], False)
        self.assertIs(st['authorized'], False)
        self.assertEqual(st['reason'], 'idle')

    def test_status_halted(self):
        node = self.make_servo(enable=True, dry_run=False, max_runtime_sec=1.0)
        self.clock.advance(1.01)
        node._tick()
        st = self.status(node)
        self.assertIs(st['halted'], True)
        self.assertEqual(st['reason'], 'halted')
        self.reset(node)
        self.assertIs(self.status(node)['halted'], True,
                      '/search/reset 不清 _halted')

    def test_status_publish_error_is_contained(self):
        node = self.make_servo(enable=True, dry_run=False)

        def boom(_msg):
            raise RuntimeError('publish failed')

        node.status_pub.publish = boom
        node._publish_status()               # 不得抛出异常
        self.clock.advance(1.1)
        node._publish_status()
        self.assertIn('状态心跳失败', self.logs(node))


class BringupLaunchParamsTests(unittest.TestCase):
    """H-06：launch 参数静态检查 + py_compile 等价的 compile()。"""

    def test_jetson_stack_min_distance_tightened_and_safe_defaults(self):
        path = (stubs.REPO_ROOT / 'src' / 'go2_bringup' / 'launch'
                / 'jetson_stack.launch.py')
        text = path.read_text(encoding='utf-8')
        compile(text, str(path), 'exec')
        self.assertIn("('min_distance_m', '0.55')", text)
        self.assertIn("('standoff_m', '0.6')", text)
        self.assertIn("('arrive_band', '0.1')", text)
        self.assertNotIn("('min_distance_m', '0.45')", text)
        # 其它安全默认不得被改动
        self.assertIn("DeclareLaunchArgument(\n            'enable_camera', default_value='true'", text)
        self.assertIn("DeclareLaunchArgument(\n            'enable_bridge', default_value='true'", text)
        self.assertIn("DeclareLaunchArgument(\n            'enable_servo', default_value='true'", text)
        self.assertIn("DeclareLaunchArgument(\n            'enable_motion', default_value='false'", text)
        self.assertIn("DeclareLaunchArgument(\n            'dry_run', default_value='true'", text)

    def test_wsl_stack_detector_target_height_parameterized(self):
        path = (stubs.REPO_ROOT / 'src' / 'go2_bringup' / 'launch'
                / 'wsl_stack.launch.py')
        text = path.read_text(encoding='utf-8')
        compile(text, str(path), 'exec')
        self.assertIn(
            "DeclareLaunchArgument(\n            'detector_target_height_m', "
            "default_value='0.12'", text)
        self.assertIn(
            "('target_height_m', LaunchConfiguration('detector_target_height_m'))",
            text)
        # 其它 detector 默认值保持不变
        for needle in (
                "('compressed', 'true')",
                "('image_topic', '/d435i/color/image_raw/compressed')",
                "('classes', 'cardboard box,box,carton')",
                "('imgsz', '640')",
                "('conf', '0.20')",
                "('conf_min', '0.25')",
                "('h_min', '0.05')",
                "('h_max', '0.90')",
                "('ar_min', '0.15')",
                "('ar_max', '6.0')",
                "('stable_frames', '2')",
                "('iou_min', '0.2')",
                "('lost_frames', '5')",
                "('output_topic', '/target/state')",
        ):
            self.assertIn(needle, text)


if __name__ == '__main__':
    unittest.main()

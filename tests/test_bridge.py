"""go2_bridge 安全状态机回归测试（纯本地 stub，不创建真实 ROS 节点/不发 DDS）。

覆盖：
- 启动默认 disarmed：enable_motion=true dry_run=false 时也不 claim、不发 Move，
  且 disarmed 期间忽略 /cmd_vel_mux（含零），不缓存旧指令；
- 节点构造使用 start_parameter_services=False（C-04 关闭参数服务）；
- /search/mode=nav/scan/servo（strip/lower）且心跳新鲜、state 门通过 ->
  armed 并先 claim 再 Move；
- claim 前先过 state 门：无状态/非 Agile/超时不 arm、不 claim、不发 Move，
  并进入 _state_fault 锁存，需 /search/reset；
- armed 期间 state 失效（超时/非 100/缺失）立即 disarm（一次 StopMove + 归还）
  并置 _state_fault，状态恢复后不自动 arm/Move；
- stop -> 立即 disarm：一次 StopMove + 一次归还 SwitchJoystick(data:false)，之后不再 claim；
- 心跳超时（1.5s）-> disarm + StopMove + 归还；未知 mode 不改变 armed/不刷新心跳；
- /search/abort：急停锁存（即使 disarmed），已 armed 立即 disarm；锁存期间忽略
  arm 心跳/pose/cmd/claim 且 _tick 不输出，不刷新 _arm_last_t；
- /search/reset：清急停/状态故障锁存，不自动 arm、不清 _halted，需新的新鲜心跳；
- _halted 后 /search/reset 不清除，arm/pose/claim 一律拒绝；
- /go2/pose：必须 enable_motion、非 halted/急停/状态故障、已授权且 state 门通过；
  stand_down 在解除后 pose_grace_sec 宽限内也要过 state 门；
- require_agile_state=false 时 state 门不启用（不触发 _state_fault）；
- dry_run=true 只打印不真发；enable_motion=false 不发任何请求；
- max_runtime_sec / shutdown 行为不回归；限幅、软启动、command_timeout 归零；
- launch 默认安全且 cmd_vel_topic 默认 /cmd_vel_mux。

unitree_api / unitree_go / std_msgs Empty 的 stub 在本文件内自包含注入，
不改共享的 tests/ros_stubs.py。
"""

import json
import math
import os
import sys
import types
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import ros_stubs as stubs  # noqa: E402

API_MOVE = 1008
API_STOP_MOVE = 1003
API_SWITCH_JOYSTICK = 1027
API_STAND_UP = 1004
API_STAND_DOWN = 1005


# ---------------------------------------------------------------- 自包含 stub
class _RequestIdentity:
    def __init__(self):
        self.id = 0
        self.api_id = 0


class _RequestHeader:
    def __init__(self):
        self.identity = _RequestIdentity()


class Request:
    def __init__(self):
        self.header = _RequestHeader()
        self.parameter = ''


class SportModeState:
    def __init__(self, error_code=100):
        self.error_code = int(error_code)


class LowState:
    """unitree_go/msg/LowState 的最小类型替身（测试用 SimpleNamespace 构造数据）。"""
    pass


def make_lowstate(soc=70, bq=(31, 32), mcu=(33, 34), motor_temps=(40, 41),
                  roll_deg=0.0, pitch_deg=0.0, quaternion=None,
                  include_rpy=True):
    """按实测 /lf/lowstate 字段构造健康数据。

    bms_state.soc=%；bq_ntc/mcu_ntc=°C；motor_state[].temperature=°C；
    imu_state.rpy=弧度（与实测一致，roll/pitch 用度数传入后转弧度）。
    """
    imu_kwargs = {}
    if include_rpy:
        imu_kwargs['rpy'] = [math.radians(roll_deg),
                             math.radians(pitch_deg), 0.0]
    if quaternion is not None:
        imu_kwargs['quaternion'] = list(quaternion)
    else:
        imu_kwargs['quaternion'] = [1.0, 0.0, 0.0, 0.0]
    return SimpleNamespace(
        bms_state=SimpleNamespace(
            soc=int(soc), bq_ntc=list(bq), mcu_ntc=list(mcu)),
        motor_state=[SimpleNamespace(temperature=int(t))
                     for t in motor_temps],
        imu_state=SimpleNamespace(**imu_kwargs),
    )


def _new_module(name, is_package=False, **attrs):
    module = types.ModuleType(name)
    if is_package:
        module.__path__ = []
    for key, value in attrs.items():
        setattr(module, key, value)
    sys.modules[name] = module
    return module


def _install_unitree_stubs():
    """注入 unitree_api/unitree_go 最小替身（幂等；仅本测试模块使用）。"""
    api = _new_module('unitree_api', is_package=True)
    api_msg = _new_module('unitree_api.msg', Request=Request)
    api.msg = api_msg

    go = _new_module('unitree_go', is_package=True)
    go_msg = _new_module(
        'unitree_go.msg', SportModeState=SportModeState, LowState=LowState)
    go.msg = go_msg


class BridgeTestBase(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        stubs.install()
        _install_unitree_stubs()
        cls.mod = stubs.load_script_module(
            'go2_test_bridge', 'src/go2_bridge/go2_bridge/bridge_node.py')

    def setUp(self):
        stubs.reset_rclpy_ok()
        self.clock = stubs.FakeClock()
        self.mod.time = self.clock.time
        self.addCleanup(stubs.set_param_overrides, {})
        self.node = None
        self.pub = None

    # ------------------------------------------------------------ helpers
    def make_bridge(self, **overrides):
        params = {'enable_motion': True, 'dry_run': False}
        params.update(overrides)
        stubs.set_param_overrides(params)
        try:
            node = self.mod.Bridge()
        finally:
            stubs.set_param_overrides({})
        self.node = node
        self.pub = node._pub
        return node

    def arm(self, node, mode='nav'):
        node._on_arm(stubs.String(data=mode))

    def state(self, node, code=100):
        node._on_state(SimpleNamespace(error_code=code))

    def health(self, node, **kwargs):
        node._on_health(make_lowstate(**kwargs))

    def cmd(self, node, vx=0.20, vy=0.0, wz=0.20):
        node._on_cmd(stubs.make_twist(vx, vy, wz))

    def tick(self, node):
        node._tick()

    def abort(self, node):
        node._on_abort(stubs.Empty())

    def reset(self, node):
        node._on_reset(stubs.Empty())

    def ids(self):
        return [m.header.identity.api_id for m in self.pub.messages]

    def payloads(self, api_id):
        return [json.loads(m.parameter) for m in self.pub.messages
                if m.header.identity.api_id == api_id]

    def logs(self, node):
        return '\n'.join(msg for _level, msg in node.get_logger().records)

    def assert_zero_move(self, payload):
        self.assertEqual(payload['x'], 0.0)
        self.assertEqual(payload['y'], 0.0)
        self.assertEqual(payload['z'], 0.0)

    def arm_ready(self, node, mode='nav'):
        """状态 Agile + 健康数据通过 + 授权心跳，使节点进入 armed（标准准备步骤）。"""
        self.state(node, 100)
        self.health(node)
        self.arm(node, mode)


# ---------------------------------------------------------------- 默认/授权
class ArmGateTests(BridgeTestBase):

    def test_startup_is_disarmed_never_claims_or_moves(self):
        node = self.make_bridge()
        self.assertFalse(node._armed)
        self.assertFalse(node._estop_latched)
        self.assertFalse(node._state_fault)
        self.assertEqual(self.pub.messages, [],
                         'enable_motion=true dry_run=false 启动也不能夺权')

        # 模拟旧行为的 3s claim 周期过去，仍然不能 claim
        self.clock.advance(3.5)
        node._tick()
        node._claim_tick()
        self.assertEqual(self.pub.messages, [])

        # disarmed 期间的 /cmd_vel_mux（包括零）一律忽略且不缓存
        self.cmd(node, 0.25, 0.0, 0.30)
        self.cmd(node, 0.0, 0.0, 0.0)
        self.clock.advance(0.1)
        node._tick()
        self.assertEqual(self.pub.messages, [])
        self.assertIsNone(node._last_cmd_t)
        self.assertFalse(node._armed)

    def test_parameter_services_disabled_and_default_topic_is_mux(self):
        node = self.make_bridge()
        self.assertIs(node.init_kwargs.get('start_parameter_services'), False,
                      '必须用 start_parameter_services=False 关闭参数服务')
        self.assertFalse(node.start_parameter_services)
        self.assertEqual(node.cmd_topic, '/cmd_vel_mux',
                         '节点默认输入 topic 应与部署一致')
        self.assertEqual(node.request_topic, '/api/sport/request')

    def test_all_authorized_modes_arm_and_claim_first(self):
        for mode in ('nav', 'scan', 'servo', '  NaV  ', 'SeRvO'):
            with self.subTest(mode=mode):
                node = self.make_bridge()
                self.arm_ready(node, mode)
                self.assertTrue(node._armed)
                self.assertFalse(node._state_fault)
                self.assertEqual(self.ids(), [API_SWITCH_JOYSTICK])
                self.assertEqual(self.payloads(API_SWITCH_JOYSTICK),
                                 [{'data': True}])

    def test_nav_arms_then_claim_before_move(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.assertEqual(self.ids(), [API_SWITCH_JOYSTICK])

        self.state(node, 100)
        self.cmd(node, 0.20, 0.0, 0.30)
        self.clock.advance(0.05)
        node._tick()

        ids = self.ids()
        self.assertEqual(ids[0], API_SWITCH_JOYSTICK, '必须先 claim 再允许 Move')
        self.assertIn(API_MOVE, ids)
        first_move = self.payloads(API_MOVE)[0]
        self.assertGreater(first_move['x'], 0.0)
        self.assertLess(first_move['x'], 0.30, '软启动首帧应小于限幅')
        self.assertLessEqual(first_move['z'], 0.60)

    def test_stop_disarms_immediately_with_stop_and_release_once(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.state(node, 100)
        self.cmd(node)
        self.clock.advance(0.05)
        node._tick()
        self.assertIn(API_MOVE, self.ids())

        self.arm(node, 'stop')
        self.assertFalse(node._armed)
        ids = self.ids()
        self.assertEqual(ids[-2:], [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})

        # 之后不再 claim、不再 Move，即使有新指令/状态
        n = len(self.pub.messages)
        self.state(node, 100)
        self.cmd(node)
        node._tick()
        node._claim_tick()
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(len(self.pub.messages), n)
        self.assertFalse(node._armed)

    def test_disarm_after_armed_without_move_still_sends_stop_and_release(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.assertEqual(self.ids(), [API_SWITCH_JOYSTICK])
        self.arm(node, 'stop')
        self.assertEqual(self.ids(),
                         [API_SWITCH_JOYSTICK, API_STOP_MOVE,
                          API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})

    def test_heartbeat_timeout_disarms_with_stop_and_release(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')

        # 1.49s 内仍 armed：刷新指令/状态后可正常 Move
        self.clock.advance(1.49)
        self.state(node, 100)
        self.cmd(node)
        self.tick(node)
        self.assertTrue(node._armed)
        self.assertIn(API_MOVE, self.ids())

        # 1.51s > 1.5s：心跳超时，tick 立即 disarm
        self.clock.advance(0.02)
        self.state(node, 100)
        self.cmd(node)
        node._tick()
        self.assertFalse(node._armed)
        ids = self.ids()
        self.assertEqual(ids[-2:], [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})

        # 超时后不残留、不再 claim / Move
        n = len(self.pub.messages)
        self.clock.advance(0.05)
        self.state(node, 100)
        self.cmd(node)
        node._tick()
        node._claim_tick()
        self.assertEqual(len(self.pub.messages), n)

    def test_unknown_mode_does_not_arm_or_refresh_heartbeat(self):
        node = self.make_bridge()
        # 未 armed 时未知值不能授权，也不触发 state 故障
        self.arm(node, 'fly')
        self.assertFalse(node._armed)
        self.assertFalse(node._state_fault)
        self.assertEqual(self.pub.messages, [])

        self.arm_ready(node, 'nav')
        self.clock.advance(1.0)
        arm_t = node._arm_last_t
        self.arm(node, 'fly')
        self.assertTrue(node._armed, '未知值不改变 armed')
        self.assertEqual(node._arm_last_t, arm_t,
                         '未知值不应刷新心跳时间戳')

        self.clock.advance(0.51)   # 距 nav 心跳 1.51s > 1.5s
        self.state(node, 100)
        self.cmd(node)
        node._tick()
        self.assertFalse(node._armed)
        self.assertIn(API_STOP_MOVE, self.ids())
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})

    def test_empty_mode_is_unknown_and_does_not_arm(self):
        node = self.make_bridge()
        self.arm(node, '   ')
        self.assertFalse(node._armed)
        self.assertEqual(self.pub.messages, [])

    def test_armed_heartbeat_refresh_keeps_alive(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.clock.advance(1.0)
        self.arm(node, 'nav')          # 刷新心跳（state 仍新鲜）
        self.clock.advance(1.0)        # 距首次 2.0s、距刷新 1.0s
        self.state(node, 100)
        self.health(node)              # 健康数据也要保持新鲜（2.0s 超时）
        self.cmd(node)
        self.clock.advance(0.05)
        node._tick()
        self.assertTrue(node._armed)
        self.assertIn(API_MOVE, self.ids())


# ---------------------------------------------------------------- state_code
class StateGateTests(BridgeTestBase):

    def test_arm_without_any_state_is_rejected_without_claim(self):
        node = self.make_bridge()
        self.arm(node, 'nav')
        self.assertFalse(node._armed, 'state 门未通过绝不允许 armed')
        self.assertTrue(node._state_fault, '未通过 state 门应进入状态故障锁存')
        self.assertEqual(self.pub.messages, [], '未通过 state 门绝不能 claim/Move')
        self.assertIn('/search/reset', self.logs(node))

        # 状态随后 Agile，但故障锁存期间心跳仍被忽略且不刷新
        self.state(node, 100)
        self.arm(node, 'nav')
        self.assertFalse(node._armed)
        self.assertTrue(node._state_fault)
        self.assertIsNone(node._arm_last_t)
        self.cmd(node)
        self.tick(node)
        node._claim_tick()
        self.tick(node)
        self.assertEqual(self.pub.messages, [])

    def test_arm_with_non_agile_state_is_rejected_without_claim(self):
        node = self.make_bridge()
        self.state(node, 1001)         # Damping
        self.arm(node, 'nav')
        self.assertFalse(node._armed)
        self.assertTrue(node._state_fault)
        self.assertEqual(self.pub.messages, [])
        self.assertIn('/search/reset', self.logs(node))

    def test_state_timeout_after_move_disarms_and_latches_once(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        # 状态 1.01s 未更新、arm 心跳仍在 1.5s 内：tick 立刻 disarm 并锁存
        self.clock.advance(1.01)
        node._tick()
        self.assertFalse(node._armed)
        self.assertTrue(node._state_fault)
        self.assertEqual(self.ids()[-2:],
                         [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.ids().count(API_STOP_MOVE), 1)
        self.assertEqual(node._out, [0.0, 0.0, 0.0])
        self.assertIn('机器人状态不允许运动', self.logs(node))
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})

        # 状态恢复 Agile 也不自动恢复：arm 心跳被忽略，不再输出
        n = len(self.pub.messages)
        for _ in range(3):
            self.clock.advance(0.05)
            self.state(node, 100)
            self.arm(node, 'nav')
            self.cmd(node)
            node._tick()
            node._claim_tick()
        self.assertEqual(len(self.pub.messages), n)
        self.assertTrue(node._state_fault)
        self.assertFalse(node._armed)

    def test_non_agile_after_move_disarms_immediately_once(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        self.state(node, 1001)
        self.assertFalse(node._armed, 'armed 期间收到非 Agile 应立即 disarm')
        self.assertTrue(node._state_fault)
        self.assertEqual(self.ids()[-2:],
                         [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.ids().count(API_STOP_MOVE), 1)
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})

        n = len(self.pub.messages)
        self.clock.advance(0.05)
        self.state(node, 100)
        self.arm(node, 'nav')
        self.cmd(node)
        node._tick()
        node._claim_tick()
        self.assertEqual(len(self.pub.messages), n)

    def test_state_fault_reset_requires_new_arm_heartbeat_and_no_auto_move(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        self.state(node, 1001)         # armed 期间非 Agile -> 立即 disarm + 锁存
        self.assertTrue(node._state_fault)
        self.assertFalse(node._armed)
        n = len(self.pub.messages)
        moves_before = self.ids().count(API_MOVE)

        # 状态恢复 Agile 也不自动 arm / Move
        self.state(node, 100)
        self.clock.advance(0.05)
        self.arm(node, 'nav')          # 故障锁存期间心跳被忽略
        self.cmd(node)
        self.tick(node)
        self.assertEqual(len(self.pub.messages), n)

        # reset 清故障，但不自动 arm、不产生 Move
        self.reset(node)
        self.assertFalse(node._state_fault)
        self.assertFalse(node._armed)
        self.assertIsNone(node._arm_last_t)
        self.assertEqual(len(self.pub.messages), n)
        self.tick(node)
        node._claim_tick()
        self.assertEqual(len(self.pub.messages), n)

        # 仍要新的新鲜 arm 心跳；arm 后先 claim，但不会自动 Move
        self.state(node, 100)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertEqual(len(self.pub.messages), n + 1)
        self.assertEqual(self.ids()[-1], API_SWITCH_JOYSTICK)
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': True})
        self.clock.advance(0.05)
        self.tick(node)
        self.assertEqual(self.ids().count(API_MOVE), moves_before,
                         '复位后不自动产生 Move；旧指令也不应残留')
        self.assertEqual(len(self.pub.messages), n + 1)

        # 新指令才允许 Move
        self.cmd(node)
        self.tick(node)
        self.assertGreater(self.ids().count(API_MOVE), moves_before)

    def test_claim_tick_requires_state_gate(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK),
                         [{'data': True}])
        # arm 心跳仍在 1.5s 内，但 state 已超时 1.0s；claim_tick 不得重发夺权
        self.clock.advance(1.01)
        node._claim_tick()
        self.assertFalse(node._armed)
        self.assertTrue(node._state_fault)
        self.assertEqual(self.ids()[-2:],
                         [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK).count(
            {'data': True}), 1, 'state 门未通过不得重发 claim')

    def test_require_agile_state_false_never_latches(self):
        node = self.make_bridge(require_agile_state=False)
        self.health(node)              # 健康门仍默认启用
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertFalse(node._state_fault)
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        # 即使随后收到非 Agile 状态，也不阻止、不锁存
        self.state(node, 1001)
        self.assertFalse(node._state_fault)
        self.assertTrue(node._armed)
        self.clock.advance(0.05)
        self.cmd(node)
        node._tick()
        self.assertEqual(sum(1 for i in self.ids() if i == API_MOVE), 2)


# ---------------------------------------------------------------- 急停/复位
class EstopTests(BridgeTestBase):

    def test_abort_when_disarmed_latches_ignores_heartbeat_until_reset(self):
        node = self.make_bridge()
        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.assertFalse(node._armed)
        self.assertEqual(self.pub.messages, [], 'disarmed 时 abort 只锁存，不发请求')
        self.assertIn('/search/abort', self.logs(node))

        # 锁存期间忽略 arm 心跳且不刷新 _arm_last_t，不 claim/Move
        self.state(node, 100)
        self.arm(node, 'nav')
        self.assertFalse(node._armed)
        self.assertIsNone(node._arm_last_t)
        self.assertEqual(self.pub.messages, [])
        self.cmd(node)
        self.tick(node)
        node._claim_tick()
        self.tick(node)
        self.assertEqual(self.pub.messages, [])

        # reset 清锁存但不自动 arm；仍需新的新鲜心跳
        self.reset(node)
        self.assertFalse(node._estop_latched)
        self.assertFalse(node._armed)
        self.assertIsNone(node._arm_last_t)
        self.assertEqual(self.pub.messages, [])
        self.state(node, 100)
        self.cmd(node)
        self.tick(node)
        self.assertEqual(self.pub.messages, [], 'reset 后未收到新心跳不得 arm/Move')
        self.assertIsNone(node._last_cmd_t)

        self.health(node)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertEqual(self.ids(), [API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK),
                         [{'data': True}])

    def test_abort_while_armed_disarms_once_and_blocks_inputs_until_reset(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.assertFalse(node._armed)
        self.assertEqual(self.ids()[-2:],
                         [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})
        self.assertEqual(self.ids().count(API_STOP_MOVE), 1)
        n = len(self.pub.messages)

        # 重复 abort（已 disarmed）不重复发 StopMove/归还
        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.assertEqual(len(self.pub.messages), n)

        # 锁存期间：arm 心跳/pose/cmd/tick/claim_tick 全部忽略
        self.state(node, 100)
        self.arm(node, 'nav')
        self.cmd(node)
        self.tick(node)
        node._claim_tick()
        node._on_pose(stubs.String(data='stand_down'))
        node._on_pose(stubs.String(data='stand_up'))
        self.assertEqual(len(self.pub.messages), n)
        self.assertIsNone(node._arm_last_t, '锁存期间心跳不得刷新')
        self.assertFalse(node._armed)
        self.assertTrue(node._estop_latched)

        # reset 清锁存：不自动 arm，需新的新鲜心跳，且不自动 Move
        self.reset(node)
        self.assertFalse(node._estop_latched)
        self.assertFalse(node._armed)
        self.assertIsNone(node._arm_last_t)
        self.assertEqual(len(self.pub.messages), n)
        self.state(node, 100)
        self.tick(node)
        node._claim_tick()
        self.assertEqual(len(self.pub.messages), n, 'reset 后不得自动 arm/claim/Move')
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertEqual(len(self.pub.messages), n + 1)
        self.assertEqual(self.ids()[-1], API_SWITCH_JOYSTICK)
        self.clock.advance(0.05)
        self.tick(node)
        self.assertEqual(len(self.pub.messages), n + 1,
                         '新 arm 后没有新指令不得自动 Move')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids()[n + 1:])

    def test_reset_clears_both_estop_and_state_fault(self):
        node = self.make_bridge()
        self.state(node, 1001)
        self.arm(node, 'nav')
        self.assertTrue(node._state_fault)
        self.assertFalse(node._armed)
        self.assertEqual(self.pub.messages, [])

        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.assertTrue(node._state_fault)
        self.reset(node)
        self.assertFalse(node._estop_latched)
        self.assertFalse(node._state_fault)
        self.assertFalse(node._armed)
        self.assertEqual(self.pub.messages, [])

        self.state(node, 100)
        self.health(node)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK),
                         [{'data': True}])

    def test_halt_is_permanent_reset_cannot_rearm(self):
        node = self.make_bridge(max_runtime_sec=1.0)
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        self.clock.advance(1.01)
        self.state(node, 100)
        self.arm(node, 'nav')
        self.cmd(node)
        node._tick()
        self.assertTrue(node._halted)
        self.assertFalse(node._armed)
        n = len(self.pub.messages)

        self.reset(node)
        self.assertTrue(node._halted, '/search/reset 不得清 _halted')
        self.assertFalse(node._armed)
        self.arm(node, 'nav')
        self.cmd(node)
        self.tick(node)
        node._claim_tick()
        node._on_pose(stubs.String(data='stand_down'))
        node._on_pose(stubs.String(data='stand_up'))
        self.assertEqual(len(self.pub.messages), n)
        self.assertFalse(node._armed)


# ---------------------------------------------------------------- 使能/干跑
class EnableAndDryRunTests(BridgeTestBase):

    def test_dry_run_never_publishes_but_prints_dry(self):
        node = self.make_bridge(enable_motion=True, dry_run=True)
        self.arm_ready(node, 'nav')
        self.assertEqual(self.pub.messages, [])
        self.assertIn('[DRY] SwitchJoystick(1027)', self.logs(node))

        self.state(node, 100)
        self.cmd(node)
        self.clock.advance(0.05)
        node._tick()
        self.assertEqual(self.pub.messages, [])
        self.assertIn('[DRY] Move(1008)', self.logs(node))

        self.arm(node, 'stop')
        self.assertEqual(self.pub.messages, [])
        self.assertIn('[DRY] StopMove(1003)', self.logs(node))
        self.assertIn('SwitchJoystick(1027) {"data":false}', self.logs(node))

    def test_enable_motion_false_sends_nothing(self):
        node = self.make_bridge(enable_motion=False, dry_run=False)
        self.state(node, 100)
        self.arm(node, 'nav')
        self.assertEqual(self.pub.messages, [])
        self.state(node, 100)
        self.cmd(node)
        node._tick()
        self.clock.advance(0.05)
        node._tick()

        node._on_pose(stubs.String(data='stand_down'))
        node._on_pose(stubs.String(data='stand_up'))
        self.arm(node, 'stop')
        node._tick()
        self.clock.advance(2.0)
        node._tick()
        node.shutdown()

        self.assertEqual(self.pub.messages, [],
                         'enable_motion=false 不能发任何请求（含 StopMove/claim）')


# ---------------------------------------------------------------- 姿态
class PoseTests(BridgeTestBase):

    def test_pose_requires_armed(self):
        node = self.make_bridge()
        node._on_pose(stubs.String(data='stand_down'))
        node._on_pose(stubs.String(data='stand_up'))
        self.assertEqual(self.pub.messages, [])
        self.assertIn('未授权', self.logs(node))

    def test_stand_down_and_stand_up_when_armed(self):
        node = self.make_bridge()
        self.arm_ready(node, 'servo')
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(self.ids(),
                         [API_SWITCH_JOYSTICK, API_STOP_MOVE, API_STAND_DOWN])
        self.assertEqual(self.payloads(API_STAND_DOWN), [{}])

        node._on_pose(stubs.String(data='  Stand_Up '))
        self.assertEqual(self.ids()[-2:], [API_STOP_MOVE, API_STAND_UP])
        self.assertEqual(self.payloads(API_STAND_UP), [{}])

    def test_stand_down_grace_after_stop_but_stand_up_not(self):
        node = self.make_bridge()
        self.arm_ready(node, 'servo')
        # 模拟 search_manager 顺序：先 stop（心跳撤销）再到 stand_down
        self.arm(node, 'stop')
        n = len(self.pub.messages)
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(self.ids()[n:], [API_STOP_MOVE, API_STAND_DOWN],
                         'stand_down 在解除后 2s 宽限内且 state 门通过应放行')

        # 宽限只给 stand_down；stand_up 仍要求 armed
        n = len(self.pub.messages)
        node._on_pose(stubs.String(data='stand_up'))
        self.assertEqual(len(self.pub.messages), n)

        # 超过 2s 宽限后 stand_down 也忽略
        self.clock.advance(2.01)
        n = len(self.pub.messages)
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(len(self.pub.messages), n)
        self.assertIn('未授权', self.logs(node))

    def test_stand_down_grace_still_requires_state_gate(self):
        node = self.make_bridge()
        self.arm_ready(node, 'servo')
        self.arm(node, 'stop')          # disarm 后进入 2s grace
        # 1.01s：arm 宽限仍有效，但 state 已超时 1.0s
        self.clock.advance(1.01)
        n = len(self.pub.messages)
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(len(self.pub.messages), n,
                         'grace 窗口内也必须通过 state 门')
        self.assertIn('state 门未通过', self.logs(node))

        # 刷新 Agile 状态后（仍在 grace 内）stand_down 才放行
        self.state(node, 100)
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(self.ids()[n:], [API_STOP_MOVE, API_STAND_DOWN])
        self.assertEqual(self.payloads(API_STAND_DOWN), [{}])

    def test_pose_ignored_when_armed_but_state_stale(self):
        node = self.make_bridge()
        self.arm_ready(node, 'servo')
        self.clock.advance(1.01)        # arm 心跳仍新鲜(<=1.5s)，state 超时(>1.0s)
        n = len(self.pub.messages)
        node._on_pose(stubs.String(data='stand_up'))
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(len(self.pub.messages), n)
        self.assertIn('state 门未通过', self.logs(node))

    def test_pose_ignored_when_halted(self):
        node = self.make_bridge()
        node._halt('测试')
        n = len(self.pub.messages)
        node._on_pose(stubs.String(data='stand_down'))
        node._on_pose(stubs.String(data='stand_up'))
        self.assertEqual(len(self.pub.messages), n)
        self.assertIn('已锁死', self.logs(node))


# ---------------------------------------------------------------- 运行时/回归
class RuntimeAndRegressionTests(BridgeTestBase):

    def test_max_runtime_halts_stops_releases_and_locks(self):
        node = self.make_bridge(max_runtime_sec=1.0)
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        self.clock.advance(1.01)
        self.state(node, 100)
        self.arm(node, 'nav')
        self.cmd(node)
        node._tick()
        self.assertTrue(node._halted)
        self.assertFalse(node._armed)
        ids = self.ids()
        self.assertEqual(ids[-2:], [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})
        self.assertIn('已锁死', self.logs(node))

        n = len(self.pub.messages)
        self.clock.advance(5.0)
        self.state(node, 100)
        self.cmd(node)
        node._tick()
        node._claim_tick()
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(len(self.pub.messages), n)

    def test_clamp_soft_start_and_command_timeout_zero(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node, 5.0, 5.0, 5.0)
        for _ in range(30):
            self.clock.advance(0.05)
            self.arm(node, 'nav')      # 续授权心跳
            self.state(node, 100)      # 续状态
            self.health(node)          # 续健康数据（2.0s 超时）
            self.cmd(node, 5.0, 5.0, 5.0)  # 续指令（远大于限幅）
            node._tick()

        moves = self.payloads(API_MOVE)
        self.assertTrue(moves)
        for p in moves:
            self.assertLessEqual(abs(p['x']), 0.30 + 1e-9)
            self.assertLessEqual(abs(p['y']), 0.0 + 1e-9)
            self.assertLessEqual(abs(p['z']), 0.60 + 1e-9)
        self.assertAlmostEqual(moves[-1]['x'], 0.30, delta=0.01)
        self.assertAlmostEqual(moves[-1]['z'], 0.60, delta=0.02)

        # 指令超时（>0.5s 无新 cmd）-> 一次 StopMove，之后不重复
        self.clock.advance(0.60)
        self.arm(node, 'nav')
        self.state(node, 100)
        self.health(node)
        node._tick()
        self.assertEqual(self.ids()[-1], API_STOP_MOVE)
        stops = self.ids().count(API_STOP_MOVE)
        self.assertEqual(stops, 1)
        self.assertEqual(node._out, [0.0, 0.0, 0.0])

        self.clock.advance(0.05)
        self.arm(node, 'nav')
        self.state(node, 100)
        node._tick()
        self.assertEqual(self.ids().count(API_STOP_MOVE), stops)

    def test_zero_command_arm_state_sends_stop_when_previous_move(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.state(node, 100)
        self.cmd(node, 0.2, 0.0, 0.2)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        self.clock.advance(0.05)
        self.arm(node, 'nav')
        self.state(node, 100)
        self.cmd(node, 0.0, 0.0, 0.0)
        node._tick()
        self.assertEqual(self.ids()[-1], API_STOP_MOVE)

    def test_shutdown_when_armed_stops_and_releases(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.state(node, 100)
        self.cmd(node)
        self.tick(node)
        n = len(self.pub.messages)
        node.shutdown()
        tail = self.ids()[n:]
        self.assertEqual(tail,
                         [API_STOP_MOVE, API_STOP_MOVE, API_STOP_MOVE,
                          API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})

    def test_shutdown_keyboard_interrupt_still_releases(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        n = len(self.pub.messages)

        def boom(_seconds):
            raise KeyboardInterrupt

        self.mod.time = SimpleNamespace(
            monotonic=self.clock.monotonic, sleep=boom)
        node.shutdown()
        tail = self.ids()[n:]
        self.assertEqual(tail, [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})

    def test_shutdown_when_disarmed_never_claims(self):
        node = self.make_bridge()
        node.shutdown()
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK), [],
                         '从未 armed/claim 时 shutdown 不应夺权或归还')
        self.assertNotIn(API_MOVE, self.ids())

    def test_launch_defaults_are_safe(self):
        path = (stubs.REPO_ROOT / 'src' / 'go2_bridge' / 'launch'
                / 'bridge.launch.py')
        text = path.read_text(encoding='utf-8')
        for needle in (
                "DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel_mux')",
                "DeclareLaunchArgument('enable_motion', default_value='false')",
                "DeclareLaunchArgument('dry_run', default_value='true')",
                "DeclareLaunchArgument('arm_topic', default_value='/search/mode')",
                "DeclareLaunchArgument('arm_timeout_sec', default_value='1.5')",
                "DeclareLaunchArgument('require_agile_state', default_value='true')",
                "DeclareLaunchArgument('state_topic', default_value='/sportmodestate')",
                "DeclareLaunchArgument('state_timeout_sec', default_value='1.0')",
                "DeclareLaunchArgument('pose_grace_sec', default_value='2.0')",
                "DeclareLaunchArgument('require_health_state', default_value='true')",
                "DeclareLaunchArgument('health_topic', default_value='/lf/lowstate')",
                "DeclareLaunchArgument('health_timeout_sec', default_value='2.0')",
                "DeclareLaunchArgument('battery_min_soc', default_value='20.0')",
                "DeclareLaunchArgument('battery_max_temp_c', default_value='55.0')",
                "DeclareLaunchArgument('motor_max_temp_c', default_value='75.0')",
                "DeclareLaunchArgument('fall_pitch_deg', default_value='45.0')",
                "DeclareLaunchArgument('fall_roll_deg', default_value='45.0')",
                "DeclareLaunchArgument('fall_confirm_sec', default_value='0.5')",
                "DeclareLaunchArgument('idle_release_sec', default_value='1.0')",
                "'cmd_vel_topic': p('cmd_vel_topic', str)",
                "'arm_topic': p('arm_topic', str)",
                "'arm_timeout_sec': p('arm_timeout_sec', float)",
                "'require_agile_state': p('require_agile_state', bool)",
                "'state_topic': p('state_topic', str)",
                "'state_timeout_sec': p('state_timeout_sec', float)",
                "'pose_grace_sec': p('pose_grace_sec', float)",
                "'require_health_state': p('require_health_state', bool)",
                "'health_topic': p('health_topic', str)",
                "'health_timeout_sec': p('health_timeout_sec', float)",
                "'battery_min_soc': p('battery_min_soc', float)",
                "'battery_max_temp_c': p('battery_max_temp_c', float)",
                "'motor_max_temp_c': p('motor_max_temp_c', float)",
                "'fall_pitch_deg': p('fall_pitch_deg', float)",
                "'fall_roll_deg': p('fall_roll_deg', float)",
                "'fall_confirm_sec': p('fall_confirm_sec', float)",
                "'idle_release_sec': p('idle_release_sec', float)",
        ):
            self.assertIn(needle, text)


# ---------------------------------------------------------------- 健康门 H-07
class HealthGateTests(BridgeTestBase):

    def test_health_gate_defaults_and_startup_log(self):
        node = self.make_bridge()
        self.assertTrue(node.require_health_state)
        self.assertEqual(node.health_topic, '/lf/lowstate')
        self.assertEqual(node.health_timeout_sec, 2.0)
        self.assertEqual(node.battery_min_soc, 20.0)
        self.assertEqual(node.battery_max_temp_c, 55.0)
        self.assertEqual(node.motor_max_temp_c, 75.0)
        self.assertEqual(node.fall_pitch_deg, 45.0)
        self.assertEqual(node.fall_roll_deg, 45.0)
        self.assertEqual(node.fall_confirm_sec, 0.5)
        self.assertEqual(node.idle_release_sec, 1.0)
        self.assertIn('健康门', self.logs(node))

    def test_healthy_data_allows_arm_and_move(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.assertTrue(node._armed)
        self.assertFalse(node._health_fault)
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

    def test_low_battery_latches_health_fault_and_disarms(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        n = len(self.pub.messages)
        self.health(node, soc=10)
        self.assertTrue(node._health_fault, '低电量应置健康故障锁存')
        self.assertFalse(node._state_fault, '健康故障不应混入状态故障')
        self.assertFalse(node._armed)
        self.assertEqual(self.ids()[n:], [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})
        self.assertIn('机器人健康不允许运动', self.logs(node))
        n = len(self.pub.messages)

        # 锁存期间忽略 arm 心跳/健康/pose/cmd/claim，且不刷新心跳
        self.state(node, 100)
        self.health(node)               # 电量恢复正常也不自动解除锁存
        self.arm(node, 'nav')
        self.cmd(node)
        self.tick(node)
        node._claim_tick()
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(len(self.pub.messages), n)
        self.assertIsNone(node._arm_last_t)
        self.assertFalse(node._armed)

        # reset 清健康故障但不自动 arm；仍需新的新鲜 arm 心跳
        self.reset(node)
        self.assertFalse(node._health_fault)
        self.assertFalse(node._armed)
        self.assertIsNone(node._arm_last_t)
        self.tick(node)
        node._claim_tick()
        self.assertEqual(len(self.pub.messages), n)
        self.health(node)
        self.state(node, 100)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertEqual(self.ids()[-1], API_SWITCH_JOYSTICK)

    def test_high_battery_or_motor_temperature_latches_health_fault(self):
        cases = (
            ('bms bq_ntc', {'bq': (56, 30), 'mcu': (30, 30)}),
            ('bms mcu_ntc', {'bq': (30, 30), 'mcu': (30, 56)}),
            ('motor temp', {'motor_temps': (40, 76)}),
        )
        for name, kwargs in cases:
            with self.subTest(case=name):
                node = self.make_bridge()
                self.arm_ready(node, 'nav')
                self.health(node, **kwargs)
                self.assertTrue(node._health_fault, name)
                self.assertFalse(node._armed)
                self.assertIn(API_STOP_MOVE, self.ids())
                self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                                 {'data': False})

    def test_fall_requires_confirm_sec_then_latches(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        self.health(node, roll_deg=60.0)     # 刚开始倾倒：0.5s 确认窗口内不判定
        self.assertFalse(node._health_fault)
        self.assertTrue(node._armed)
        self.clock.advance(0.49)
        self.state(node, 100)
        node._tick()
        self.assertFalse(node._health_fault, '未持续满 fall_confirm_sec 不应锁存')
        self.assertTrue(node._armed)

        self.clock.advance(0.02)             # 持续 0.51s >= 0.5s
        node._tick()
        self.assertTrue(node._health_fault)
        self.assertFalse(node._armed)
        self.assertEqual(self.ids()[-2:],
                         [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertIn('疑似倾倒', self.logs(node))

    def test_fall_recovery_resets_confirm_timer(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.health(node, pitch_deg=60.0)
        self.clock.advance(0.30)
        self.health(node, pitch_deg=0.0)     # 姿态恢复，计时清零
        self.clock.advance(0.40)
        self.state(node, 100)
        node._tick()
        self.assertFalse(node._health_fault)
        self.assertTrue(node._armed)

    def test_quaternion_attitude_fallback_detects_fall(self):
        node = self.make_bridge()
        self.state(node, 100)
        # 无 rpy 时用四元数换算：绕 x 轴 60° → roll=60°
        half = math.radians(30.0)
        self.health(node, include_rpy=False,
                    quaternion=[math.cos(half), math.sin(half), 0.0, 0.0])
        self.assertAlmostEqual(node._health_roll_deg, 60.0, places=3)
        self.assertAlmostEqual(node._health_pitch_deg, 0.0, places=3)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.clock.advance(0.51)
        node._tick()
        self.assertTrue(node._health_fault)
        self.assertFalse(node._armed)

    def test_unusable_attitude_fails_safe(self):
        node = self.make_bridge()
        self.state(node, 100)
        self.health(node, include_rpy=False, quaternion=[0.0, 0.0, 0.0, 0.0])
        self.arm(node, 'nav')
        self.assertFalse(node._armed)
        self.assertTrue(node._health_fault)
        self.assertEqual(self.pub.messages, [])
        self.assertIn('无法取得可靠 IMU 姿态', self.logs(node))

    def test_missing_health_never_received_fails_safe(self):
        node = self.make_bridge()
        self.state(node, 100)
        self.arm(node, 'nav')
        self.assertFalse(node._armed, '从未收到健康数据时绝不能 armed')
        self.assertTrue(node._health_fault)
        self.assertFalse(node._state_fault)
        self.assertEqual(self.pub.messages, [], '健康门未通过绝不能 claim/Move')
        self.assertIn('健康门未通过', self.logs(node))
        self.assertIn('/search/reset', self.logs(node))

        # 健康故障锁存期间心跳被忽略且不刷新
        self.health(node)
        self.arm(node, 'nav')
        self.assertFalse(node._armed)
        self.assertIsNone(node._arm_last_t)
        self.assertEqual(self.pub.messages, [])

        # reset 清锁存后仍需新的新鲜 arm 心跳
        self.reset(node)
        self.assertFalse(node._health_fault)
        self.assertFalse(node._armed)
        self.tick(node)
        self.assertEqual(self.pub.messages, [])
        self.state(node, 100)
        self.health(node)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK),
                         [{'data': True}])

    def test_health_timeout_after_arm_disarms_and_latches(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        self.clock.advance(2.01)             # 健康数据 > 2.0s 未更新
        self.state(node, 100)                # state 仍新鲜
        node._tick()
        self.assertTrue(node._health_fault)
        self.assertFalse(node._state_fault)
        self.assertFalse(node._armed)
        self.assertEqual(self.ids()[-2:],
                         [API_STOP_MOVE, API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})
        self.assertIn('健康数据超时', self.logs(node))

        # 复位后不自动 arm/Move，需新的健康数据与新的 arm 心跳
        n = len(self.pub.messages)
        self.reset(node)
        self.health(node)
        self.state(node, 100)
        self.tick(node)
        node._claim_tick()
        self.assertEqual(len(self.pub.messages), n)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertEqual(self.ids()[-1], API_SWITCH_JOYSTICK)

    def test_require_health_state_false_bypasses_gate(self):
        node = self.make_bridge(require_health_state=False)
        self.state(node, 100)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertFalse(node._health_fault)
        self.cmd(node)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        # 关闭健康门时即使收到低电量/高温/倾倒数据也不锁存
        self.health(node, soc=5, motor_temps=(99,), roll_deg=80.0)
        self.assertFalse(node._health_fault)
        self.assertTrue(node._armed)
        self.clock.advance(0.05)
        self.state(node, 100)
        self.cmd(node)
        node._tick()
        self.assertTrue(node._armed)
        self.assertIn('require_health_state=false', self.logs(node))

    def test_ros_array_fields_are_not_truth_tested(self):
        """真实 unitree_go 字段是 numpy 数组：`arr or []` 会抛真值歧义。"""
        class NoBoolArray(list):
            def __bool__(self):
                raise ValueError('truth value of an array is ambiguous')

        node = self.make_bridge()
        self.state(node, 100)
        msg = SimpleNamespace(
            bms_state=SimpleNamespace(
                soc=70, bq_ntc=NoBoolArray([31, 32]),
                mcu_ntc=NoBoolArray([33, 34])),
            motor_state=NoBoolArray(
                [SimpleNamespace(temperature=t) for t in (40, 41)]),
            imu_state=SimpleNamespace(
                rpy=NoBoolArray([0.0, 0.0, 0.0]),
                quaternion=NoBoolArray([1.0, 0.0, 0.0, 0.0])),
        )
        node._on_health(msg)
        self.assertEqual(node._health_problem, '')
        self.assertEqual(node._health_soc, 70.0)
        self.assertEqual(node._health_bat_temp, 34.0)
        self.assertEqual(node._health_motor_temp, 41.0)
        self.arm(node, 'nav')
        self.assertTrue(node._armed)
        self.assertFalse(node._health_fault)

    def test_health_problem_fields_fail_safe(self):
        node = self.make_bridge()
        self.state(node, 100)
        # 缺电机温度字段：按健康数据无效处理，不 arm
        msg = SimpleNamespace(
            bms_state=SimpleNamespace(soc=70, bq_ntc=[30, 30], mcu_ntc=[30, 30]),
            motor_state=[],
            imu_state=SimpleNamespace(
                rpy=[0.0, 0.0, 0.0], quaternion=[1.0, 0.0, 0.0, 0.0]),
        )
        node._on_health(msg)
        self.arm(node, 'nav')
        self.assertFalse(node._armed)
        self.assertTrue(node._health_fault)
        self.assertEqual(self.pub.messages, [])
        self.assertIn('缺少电机温度字段', self.logs(node))

    def test_pose_commands_require_health_gate(self):
        node = self.make_bridge(health_timeout_sec=0.5)
        self.arm_ready(node, 'servo')
        self.clock.advance(0.6)              # arm 心跳仍新鲜、state 新鲜、健康超时
        n = len(self.pub.messages)
        node._on_pose(stubs.String(data='stand_down'))
        node._on_pose(stubs.String(data='stand_up'))
        self.assertEqual(len(self.pub.messages), n,
                         '健康门未通过不得发姿态请求')
        self.assertIn('health 门未通过', self.logs(node))

        self.health(node)
        node._on_pose(stubs.String(data='stand_down'))
        self.assertEqual(self.ids()[n:], [API_STOP_MOVE, API_STAND_DOWN])

    def test_halt_still_wins_over_health_reset(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.health(node, soc=5)
        self.assertTrue(node._health_fault)
        node._halt('测试')
        self.reset(node)
        self.assertFalse(node._health_fault)
        self.assertTrue(node._halted, '/search/reset 不得清 _halted')
        n = len(self.pub.messages)
        self.health(node)
        self.state(node, 100)
        self.arm(node, 'nav')
        self.cmd(node)
        self.tick(node)
        node._claim_tick()
        self.assertFalse(node._armed)
        self.assertEqual(len(self.pub.messages), n,
                         'halted 后健康/状态恢复也不得 arm/claim/Move')


# ---------------------------------------------------------------- 状态心跳（只读遥测）
class StatusHeartbeatTests(BridgeTestBase):

    def status(self, node):
        """发布一次状态心跳并解析 JSON（不经过真实 ROS）。"""
        node._publish_status()
        self.assertTrue(node.status_pub.messages,
                        '状态心跳应发布到 /go2/bridge/status')
        return json.loads(node.status_pub.messages[-1].data)

    def test_status_publisher_topic_timer_and_startup_fields(self):
        node = self.make_bridge()
        self.assertEqual(node.status_pub.topic, '/go2/bridge/status')
        self.assertIs(node.status_pub.msg_type, stubs.String)
        self.assertIn(1.0, [t.period for t in node._timers],
                      '状态心跳应约 1 Hz（定时器周期 1.0s）')
        st = self.status(node)
        # 字段齐全 + 启动默认 disarmed / 尚未收到状态与健康数据
        for key in ('online', 'armed', 'claimed', 'enable_motion', 'dry_run',
                    'state_code', 'state_ok', 'state_fault', 'health_ok',
                    'health_fault', 'estop', 'halted', 'reason'):
            self.assertIn(key, st)
        self.assertIs(st['online'], True)
        self.assertIs(st['enable_motion'], True)
        self.assertIs(st['dry_run'], False)
        self.assertIs(st['armed'], False)
        self.assertIs(st['claimed'], False)
        self.assertIsNone(st['state_code'])
        self.assertIs(st['state_ok'], False)
        self.assertIs(st['health_ok'], False)
        self.assertIs(st['state_fault'], False)
        self.assertIs(st['health_fault'], False)
        self.assertIs(st['estop'], False)
        self.assertIs(st['halted'], False)
        self.assertEqual(st['reason'], 'idle')
        # 只读遥测：发布状态不得触发任何运动/夺权请求
        self.assertEqual(self.pub.messages, [])

    def test_status_armed_snapshot_fields_without_side_effects(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        st = self.status(node)
        self.assertIs(st['armed'], True)
        self.assertIs(st['claimed'], True)
        self.assertEqual(st['state_code'], 100)
        self.assertIs(st['state_ok'], True)
        self.assertIs(st['health_ok'], True)
        self.assertIs(st['state_fault'], False)
        self.assertIs(st['health_fault'], False)
        self.assertEqual(st['reason'], 'armed')
        n = len(self.pub.messages)
        for _ in range(3):
            self.status(node)
        self.assertEqual(len(self.pub.messages), n,
                         '状态心跳不得改变运动请求输出')
        self.assertTrue(node._armed)

    def test_status_idle_with_gates_ok_stays_idle_until_arm(self):
        node = self.make_bridge()
        self.state(node, 100)
        self.health(node)
        st = self.status(node)
        self.assertIs(st['armed'], False)
        self.assertIs(st['state_ok'], True)
        self.assertIs(st['health_ok'], True)
        self.assertEqual(st['reason'], 'idle')
        self.clock.advance(2.0)
        node._tick()
        self.assertEqual(self.status(node)['reason'], 'idle')
        self.assertEqual(self.pub.messages, [],
                         '未授权时状态心跳/门控不得产生 claim 或 Move')

    def test_status_state_fault_fields(self):
        node = self.make_bridge()
        self.state(node, 1001)
        self.arm(node, 'nav')
        st = self.status(node)
        self.assertIs(st['state_fault'], True)
        self.assertIs(st['state_ok'], False)
        self.assertEqual(st['state_code'], 1001)
        self.assertIs(st['armed'], False)
        self.assertEqual(st['reason'], 'state_fault')

        self.reset(node)
        st = self.status(node)
        self.assertIs(st['state_fault'], False)
        self.assertIs(st['armed'], False)
        self.assertEqual(st['reason'], 'idle')

    def test_status_health_fault_fields(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.health(node, soc=10)
        st = self.status(node)
        self.assertIs(st['health_fault'], True)
        self.assertIs(st['health_ok'], False)
        self.assertIs(st['state_fault'], False)
        self.assertIs(st['armed'], False)
        self.assertEqual(st['reason'], 'health_fault')

    def test_status_estop_fields(self):
        node = self.make_bridge()
        self.abort(node)
        st = self.status(node)
        self.assertIs(st['estop'], True)
        self.assertIs(st['armed'], False)
        self.assertEqual(st['reason'], 'estop')
        self.reset(node)
        st = self.status(node)
        self.assertIs(st['estop'], False)
        self.assertEqual(st['reason'], 'idle')

    def test_status_halted_fields(self):
        node = self.make_bridge(max_runtime_sec=1.0)
        self.arm_ready(node, 'nav')
        self.clock.advance(1.01)
        self.state(node, 100)
        self.health(node)
        node._tick()
        self.assertTrue(node._halted)
        st = self.status(node)
        self.assertIs(st['halted'], True)
        self.assertIs(st['armed'], False)
        self.assertEqual(st['reason'], 'halted')
        self.reset(node)
        self.assertTrue(self.status(node)['halted'],
                        '/search/reset 不清 _halted，状态心跳仍应显示 halted')

    def test_status_disabled_and_dry_run_reasons(self):
        node = self.make_bridge(enable_motion=False, dry_run=False)
        st = self.status(node)
        self.assertIs(st['enable_motion'], False)
        self.assertEqual(st['reason'], 'disabled')
        self.assertEqual(self.pub.messages, [])

        node2 = self.make_bridge(enable_motion=True, dry_run=True)
        st2 = self.status(node2)
        self.assertIs(st2['dry_run'], True)
        self.assertEqual(st2['reason'], 'dry_run')
        self.assertEqual(self.pub.messages, [])

        # 已 armed 但 dry_run=true：reason 仍提示 dry_run（不会真发）
        self.arm_ready(node2, 'nav')
        st3 = self.status(node2)
        self.assertIs(st3['armed'], True)
        self.assertEqual(st3['reason'], 'dry_run')
        self.assertEqual(self.pub.messages, [])

    def test_status_publish_error_is_contained(self):
        node = self.make_bridge()

        def boom(_msg):
            raise RuntimeError('publish failed')

        node.status_pub.publish = boom
        node._publish_status()               # 不得抛出异常
        self.assertFalse(node._armed)
        self.clock.advance(1.1)
        node._publish_status()
        self.assertIn('状态心跳失败', self.logs(node))


# ---------------------------------------------------------------- C-08 空闲释放
class IdleReleaseTests(BridgeTestBase):

    def _keep_alive(self, node):
        self.state(node, 100)
        self.health(node)
        self.arm(node, 'nav')

    def test_idle_release_stops_claim_and_new_cmd_reclaims(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.cmd(node, 0.20, 0.0, 0.20)
        self.tick(node)
        self.assertIn(API_MOVE, self.ids())

        # t=0.6：指令超时 -> StopMove，但未到 idle_release_sec(1.0) 仍保持 claim
        self.clock.advance(0.6)
        self._keep_alive(node)
        self.tick(node)
        self.assertTrue(node._armed)
        self.assertTrue(node._claimed)
        self.assertEqual(self.ids()[-1], API_STOP_MOVE)

        # t=1.1：连续 1.1s 无非零新 cmd -> 归还一次并停止周期 1027
        n = len(self.pub.messages)
        self.clock.advance(0.5)
        self._keep_alive(node)
        self.tick(node)
        self.assertTrue(node._armed, '空闲释放只归还控制权、不 disarm')
        self.assertFalse(node._claimed)
        self.assertEqual(self.ids()[n:], [API_SWITCH_JOYSTICK])
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})
        self.assertIn('空闲释放', self.logs(node))

        # 之后周期 claim_tick 不得再发 1027（即使 arm 心跳仍新鲜）
        n = len(self.pub.messages)
        self.clock.advance(3.0)
        self._keep_alive(node)
        node._claim_tick()
        self.assertEqual(len(self.pub.messages), n,
                         '空闲释放后必须停止周期性 1027 重发')
        self.assertFalse(node._claimed)

        # 零指令不会重新 claim，也不会 Move
        self.clock.advance(0.05)
        self._keep_alive(node)
        self.cmd(node, 0.0, 0.0, 0.0)
        self.tick(node)
        self.assertEqual(len(self.pub.messages), n)
        self.assertFalse(node._claimed)

        # 新的非零 cmd -> 先 claim(True) 再允许 Move
        self.clock.advance(0.05)
        self._keep_alive(node)
        self.cmd(node, 0.20, 0.0, 0.20)
        self.tick(node)
        self.assertTrue(node._claimed)
        ids = self.ids()[n:]
        self.assertEqual(ids[0], API_SWITCH_JOYSTICK,
                         '重新夺权必须先于 Move')
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': True})
        self.assertIn(API_MOVE, ids)

    def test_zero_cmds_do_not_keep_claim_alive(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        for _ in range(5):
            self.clock.advance(0.2)
            self._keep_alive(node)
            self.cmd(node, 0.0, 0.0, 0.0)
            self.tick(node)
        self.assertTrue(node._armed)
        self.assertFalse(node._claimed, '零指令不算非零新 cmd')
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK)[-1],
                         {'data': False})
        self.assertNotIn(API_MOVE, self.ids())

    def test_idle_release_disabled_when_zero(self):
        node = self.make_bridge(idle_release_sec=0.0)
        self.arm_ready(node, 'nav')
        self.clock.advance(2.0)
        self._keep_alive(node)
        self.tick(node)
        self.assertTrue(node._armed)
        self.assertTrue(node._claimed)
        self.assertEqual(self.payloads(API_SWITCH_JOYSTICK),
                         [{'data': True}])

    def test_abort_and_health_fault_still_disarm_after_idle_release(self):
        node = self.make_bridge()
        self.arm_ready(node, 'nav')
        self.clock.advance(1.1)
        self._keep_alive(node)
        self.tick(node)                      # 空闲释放
        self.assertFalse(node._claimed)
        self.assertTrue(node._armed)
        n = len(self.pub.messages)
        self.abort(node)
        self.assertTrue(node._estop_latched)
        self.assertFalse(node._armed)
        self.assertEqual(self.ids()[n:], [API_STOP_MOVE],
                         '已归还过控制权则 abort 不再重复归还')

        node2 = self.make_bridge()
        self.arm_ready(node2, 'nav')
        self.clock.advance(1.1)
        self.state(node2, 100)
        self.health(node2)
        self.arm(node2, 'nav')
        node2._tick()                        # 空闲释放
        self.assertFalse(node2._claimed)
        self.assertTrue(node2._armed)
        n = len(self.pub.messages)
        self.health(node2, soc=5)
        self.assertTrue(node2._health_fault)
        self.assertFalse(node2._armed)
        self.assertEqual(self.ids()[n:], [API_STOP_MOVE],
                         '健康故障仍立即 disarm + StopMove（控制权已归还）')


if __name__ == '__main__':
    unittest.main()

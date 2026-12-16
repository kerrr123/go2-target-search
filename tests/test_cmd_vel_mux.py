"""cmd_vel_mux 回归测试（纯本地 stub，不创建 ROS 节点、不发布 DDS 消息）。

覆盖：
- 默认 stop 输出零；stop 模式下即使有源数据也输出零；
- 正确转发被选源（nav/servo/scan），其他源不串台；
- 被选源 0.5s 无数据归零；
- /search/mode 心跳超时（1.0s）强制回 stop；
- 心跳续期；
- 未知 mode 被忽略且不刷新心跳。
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import ros_stubs as stubs  # noqa: E402


class CmdVelMuxTestBase(unittest.TestCase):
    def setUp(self):
        stubs.install()
        stubs.reset_rclpy_ok()
        self.clock = stubs.FakeClock()
        self.addCleanup(stubs.set_param_overrides, {})
        self.mod = stubs.load_script_module(
            'go2_test_cmd_vel_mux', 'scripts/cmd_vel_mux.py')
        self.mod.time = self.clock.time
        self.mux = self.make_mux()

    def make_mux(self, **overrides):
        stubs.set_param_overrides(overrides)
        try:
            mux = self.mod.CmdVelMux()
        finally:
            stubs.set_param_overrides({})
        self.mux = mux
        self.pub = mux.pub
        return mux

    def assert_zero(self, twist):
        self.assertEqual(twist.linear.x, 0.0)
        self.assertEqual(twist.linear.y, 0.0)
        self.assertEqual(twist.linear.z, 0.0)
        self.assertEqual(twist.angular.x, 0.0)
        self.assertEqual(twist.angular.y, 0.0)
        self.assertEqual(twist.angular.z, 0.0)


class CmdVelMuxTests(CmdVelMuxTestBase):
    def test_defaults_and_initial_mode_are_stop(self):
        self.assertEqual(self.pub.messages, [],
                         '构造时不主动发消息，由定时器 tick 输出')
        self.assertEqual(self.mux.mode, 'stop')
        self.assertEqual(self.mux.timeout, 0.5)
        self.assertEqual(self.mux.mode_timeout, 1.0)

    def test_default_stop_publishes_zero(self):
        self.mux._tick()
        self.assertEqual(len(self.pub.messages), 1)
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(self.mux.mode, 'stop')

    def test_stop_mode_ignores_fresh_sources(self):
        mux = self.mux
        mux._on('nav', stubs.make_twist(0.8, 0.0, 0.4))
        mux._on_mode(stubs.String(data='stop'))
        mux._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(mux.mode, 'stop')

    def test_selected_source_is_forwarded_for_each_mode(self):
        cases = {
            'nav': stubs.make_twist(0.30, 0.0, 0.20),
            'servo': stubs.make_twist(0.0, 0.0, 0.55),
            'scan': stubs.make_twist(0.10, 0.0, 0.33),
        }
        for mode, source in cases.items():
            with self.subTest(mode=mode):
                mux = self.make_mux()
                mux._on(mode, source)
                mux._on_mode(stubs.String(data=mode))
                mux._tick()
                out = self.pub.messages[-1]
                self.assertEqual(out.linear.x, source.linear.x)
                self.assertEqual(out.angular.z, source.angular.z)
                self.assertEqual(mux.mode, mode)

    def test_mode_is_trimmed_and_case_insensitive(self):
        mux = self.mux
        source = stubs.make_twist(0.25, 0.0, -0.15)
        mux._on('servo', source)
        mux._on_mode(stubs.String(data='  SeRvO  '))
        self.assertEqual(mux.mode, 'servo')
        mux._tick()
        self.assertEqual(self.pub.messages[-1].angular.z, -0.15)

    def test_only_selected_source_is_forwarded(self):
        mux = self.mux
        nav = stubs.make_twist(0.30, 0.0, 0.10)
        servo = stubs.make_twist(0.0, 0.0, 0.90)
        mux._on('nav', nav)
        mux._on('servo', servo)
        mux._on_mode(stubs.String(data='nav'))
        mux._tick()
        out = self.pub.messages[-1]
        self.assertEqual(out.linear.x, 0.30)
        self.assertEqual(out.angular.z, 0.10)
        self.assertIsNot(out, servo)

    def test_source_stale_after_0_5s_is_zero_but_mode_stays(self):
        mux = self.mux
        source = stubs.make_twist(0.40, 0.0, 0.25)
        mux._on_mode(stubs.String(data='nav'))
        mux._on('nav', source)

        self.clock.advance(0.49)
        mux._tick()
        self.assertEqual(self.pub.messages[-1].linear.x, 0.40)

        self.clock.advance(0.02)   # 源数据已 0.51s 未更新
        mux._tick()
        self.assert_zero(self.pub.messages[-1])
        self.assertEqual(mux.mode, 'nav', '源过期不应改变 mode')

    def test_source_still_fresh_after_0_49s_is_forwarded(self):
        mux = self.mux
        source = stubs.make_twist(0.40, 0.0, 0.25)
        mux._on_mode(stubs.String(data='nav'))
        mux._on('nav', source)
        self.clock.advance(0.49)
        mux._tick()
        out = self.pub.messages[-1]
        self.assertEqual(out.linear.x, 0.40)
        self.assertEqual(out.angular.z, 0.25)

    def test_mode_heartbeat_timeout_forces_stop(self):
        mux = self.mux
        source = stubs.make_twist(0.30, 0.0, 0.20)
        mux._on_mode(stubs.String(data='scan'))
        mux._on('scan', source)
        self.clock.advance(0.9)   # 源数据已过期 0.9s，但心跳 0.9s 仍有效
        mux._tick()
        self.assertEqual(mux.mode, 'scan')
        self.assert_zero(self.pub.messages[-1])

        self.clock.advance(0.2)   # 距 mode 消息 1.1s > 1.0s
        mux._tick()
        self.assertEqual(mux.mode, 'stop')
        self.assert_zero(self.pub.messages[-1])

        # 强制 stop 后，即使旧源仍有新数据也不放行
        mux._on('scan', stubs.make_twist(0.50, 0.0, 0.50))
        mux._tick()
        self.assertEqual(mux.mode, 'stop')
        self.assert_zero(self.pub.messages[-1])

    def test_heartbeat_refresh_keeps_authorization_alive(self):
        mux = self.mux
        mux._on_mode(stubs.String(data='nav'))
        mux._on('nav', stubs.make_twist(0.20, 0.0, 0.0))

        self.clock.advance(0.8)
        mux._on_mode(stubs.String(data='nav'))   # 同 mode 也刷新心跳
        refreshed_at = mux.last_mode_t
        self.assertAlmostEqual(refreshed_at, self.clock.t, places=6)

        self.clock.advance(0.5)   # 距最初 mode 1.3s，但距刷新仅 0.5s
        mux._tick()
        self.assertEqual(mux.mode, 'nav', '刷新后的心跳应仍有效')
        self.assert_zero(self.pub.messages[-1])   # 源数据已过期 1.3s

        fresh = stubs.make_twist(0.35, 0.0, 0.15)
        mux._on('nav', fresh)
        self.clock.advance(0.1)
        mux._tick()
        self.assertEqual(mux.mode, 'nav')
        self.assertEqual(self.pub.messages[-1].linear.x, 0.35)

        self.clock.advance(0.6)   # 距刷新 1.2s > 1.0s
        mux._tick()
        self.assertEqual(mux.mode, 'stop')
        self.assert_zero(self.pub.messages[-1])

    def test_unknown_mode_is_ignored_and_does_not_refresh_heartbeat(self):
        mux = self.mux
        mux._on_mode(stubs.String(data='nav'))
        last_mode_t = mux.last_mode_t
        self.clock.advance(0.6)
        mux._on_mode(stubs.String(data='fly'))
        self.assertEqual(mux.mode, 'nav')
        self.assertEqual(mux.last_mode_t, last_mode_t,
                         '未知 mode 不应刷新心跳时间戳')

        self.clock.advance(0.41)  # 距有效 mode 1.01s
        mux._tick()
        self.assertEqual(mux.mode, 'stop')
        self.assert_zero(self.pub.messages[-1])
        warnings = [msg for level, msg in mux.get_logger().records
                    if level in ('warn', 'warning') and '未知 mode' in msg]
        self.assertTrue(warnings)

    def test_empty_mode_is_ignored(self):
        mux = self.mux
        mux._on_mode(stubs.String(data='   '))
        self.assertEqual(mux.mode, 'stop')


class CmdVelMuxEstopTests(CmdVelMuxTestBase):
    """C-07：/search/abort 锁存 + /search/reset 显式复位；C-04 参数服务关闭。"""

    def test_node_kwargs_and_estop_subscriptions(self):
        mux = self.mux
        self.assertEqual(mux.init_kwargs.get('start_parameter_services'), False)
        self.assertFalse(mux.start_parameter_services)
        self.assertIn('/search/abort', mux._subscriptions)
        self.assertIn('/search/reset', mux._subscriptions)
        self.assertFalse(mux._estop_latched)

    def test_abort_latches_force_stop_and_publishes_zero(self):
        mux = self.mux
        source = stubs.make_twist(0.40, 0.0, 0.30)
        mux._on('nav', source)
        mux._on_mode(stubs.String(data='nav'))
        mux._tick()
        self.assertEqual(self.pub.messages[-1].linear.x, 0.40)

        n = len(self.pub.messages)
        mux._on_abort(stubs.Empty())
        self.assertTrue(mux._estop_latched)
        self.assertEqual(mux.mode, 'stop')
        self.assertEqual(len(self.pub.messages), n + 1, 'abort 立即发零')
        self.assert_zero(self.pub.messages[-1])

        # 锁存期间忽略 nav/scan/servo 心跳与源数据，持续发零
        for mode in ('nav', 'scan', 'servo'):
            mux._on_mode(stubs.String(data=mode))
            mux._on(mode, stubs.make_twist(0.50, 0.0, 0.50))
            self.assertEqual(mux.mode, 'stop')
            mux._tick()
            self.assert_zero(self.pub.messages[-1])
            self.assertEqual(mux.mode, 'stop')
        warns = [m for lvl, m in mux.get_logger().records
                 if lvl in ('warn', 'warning')]
        self.assertTrue(any('急停锁存' in m for m in warns), warns)

    def test_reset_clears_latch_but_stays_stop_until_new_mode_heartbeat(self):
        mux = self.mux
        mux._on_mode(stubs.String(data='servo'))
        mux._on('servo', stubs.make_twist(0.0, 0.0, 0.50))
        mux._on_abort(stubs.Empty())
        self.assertTrue(mux._estop_latched)

        mux._on_reset(stubs.Empty())
        self.assertFalse(mux._estop_latched)
        self.assertEqual(mux.mode, 'stop')
        mux._tick()
        self.assert_zero(self.pub.messages[-1])

        # 新的非 stop 心跳 + 新鲜源才恢复转发
        mux._on_mode(stubs.String(data='nav'))
        mux._on('nav', stubs.make_twist(0.30, 0.0, 0.20))
        mux._tick()
        self.assertEqual(mux.mode, 'nav')
        self.assertAlmostEqual(self.pub.messages[-1].linear.x, 0.30)
        self.assertAlmostEqual(self.pub.messages[-1].angular.z, 0.20)

    def test_reset_without_latch_is_idempotent_and_keeps_stop(self):
        mux = self.mux
        mux._on_reset(stubs.Empty())
        self.assertFalse(mux._estop_latched)
        self.assertEqual(mux.mode, 'stop')
        mux._tick()
        self.assert_zero(self.pub.messages[-1])

    def test_heartbeat_timeout_is_not_estop_latch(self):
        mux = self.mux
        mux._on_mode(stubs.String(data='scan'))
        self.clock.advance(1.1)
        mux._tick()
        self.assertEqual(mux.mode, 'stop')
        self.assertFalse(mux._estop_latched)
        # 未锁存：新的 mode 心跳仍可恢复
        mux._on_mode(stubs.String(data='nav'))
        mux._on('nav', stubs.make_twist(0.20, 0.0, 0.10))
        mux._tick()
        self.assertEqual(mux.mode, 'nav')
        self.assertAlmostEqual(self.pub.messages[-1].linear.x, 0.20)


if __name__ == '__main__':
    unittest.main()

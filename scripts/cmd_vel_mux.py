#!/usr/bin/env python3
"""cmd_vel 仲裁器（WSL / ROS 2 Humble）。

三个源：
  /cmd_vel_nav     nav2 controller_server 的输出（WSL 本地）
  /cmd_vel_servo   go2_servo（Jetson，跨机）
  /cmd_vel_scan    search_manager 的扫视（WSL 本地）

输出：
  /cmd_vel_mux     → go2_bridge（Jetson，跨机）

控制方式：
  /search/mode     std_msgs/String，取 nav | servo | scan | stop
  默认 stop（发零）。选中的源 0.5s 没发数据也发零。

⚠️ 运动授权心跳（2026-12-15）：search_manager 每 0.2s 重发当前 mode；
   若超过 mode_timeout_sec（默认 1.0s）没收到任何 /search/mode，
   视为授权撤销 → 强制回 stop 并持续发零。
   否则 search_manager 崩溃后，mux 会一直停在最后一个档位（nav/scan/servo）。

急停锁存（C-07）：
   /search/abort（Empty）→ 锁存 + 强制 mode=stop + 立即发零；锁存期间忽略任何
   /search/mode（含 nav/scan/servo 心跳）并持续发零。
   /search/reset（Empty）→ 仅清除锁存，仍保持 stop 直到收到新的非 stop 心跳。
   mode 心跳超时回 stop 不会置锁存。

为什么要这个：
  nav2 的最终输出是 /cmd_vel（velocity_smoother remap 到 cmd_vel），
  go2_servo 也发 /cmd_vel，扫视也要发。三个源同时发会打架，
  所以各走各的话题，由本节点按模式选一路。

用法：
  bash ~/go2/run_mux.sh
  ros2 topic pub --once /search/mode std_msgs/msg/String "{data: nav}"
"""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Empty, String

MODES = ('nav', 'servo', 'scan', 'stop')


class CmdVelMux(Node):
    def __init__(self):
        # C-04：安全相关节点关闭 rclpy 参数服务（参数仍来自 launch/CLI）
        super().__init__('cmd_vel_mux', start_parameter_services=False)
        self.timeout = float(self.declare_parameter('timeout_sec', 0.5).value)
        self.mode_timeout = float(
            self.declare_parameter('mode_timeout_sec', 1.0).value)
        # C-07：急停锁存（/search/abort 置位，/search/reset 清除）
        self._estop_latched = False
        self.mode = 'stop'
        self.last_mode_t = time.monotonic()
        self.sources = {}
        self.stamps = {}

        # ⚠️ nav 源订阅 /cmd_vel_nav 而不是 /cmd_vel：
        # /cmd_vel 上还有机器人内部桥接的 _CREATED_BY_BARE_DDS_APP_（ddsrouter），
        # 会和 nav2 混在一起；/cmd_vel_nav 只有 controller_server 一个发布者。
        # （代价：绕过 velocity_smoother，速度未平滑 —— bridge 有软启动兜底）
        self.create_subscription(Twist, '/cmd_vel_nav',
                                 lambda m: self._on('nav', m), 10)
        self.create_subscription(Twist, '/cmd_vel_servo',
                                 lambda m: self._on('servo', m), 10)
        self.create_subscription(Twist, '/cmd_vel_scan',
                                 lambda m: self._on('scan', m), 10)
        self.create_subscription(String, '/search/mode', self._on_mode, 10)
        # C-07：急停锁存/显式复位（与 search_manager 同一协议）
        self.create_subscription(Empty, '/search/abort', self._on_abort, 10)
        self.create_subscription(Empty, '/search/reset', self._on_reset, 10)

        self.pub = self.create_publisher(Twist, '/cmd_vel_mux', 10)
        self.create_timer(0.05, self._tick)
        self.get_logger().info('cmd_vel_mux 启动（mode=stop）')

    def _on(self, name, msg):
        self.sources[name] = msg
        self.stamps[name] = time.monotonic()

    def _on_mode(self, msg):
        if self._estop_latched:
            # 锁存期间忽略一切 /search/mode（包括 nav/scan/servo 心跳）
            m = str(msg.data or '').strip().lower()
            if m != 'stop':
                self.get_logger().warn(
                    '急停锁存中，忽略 mode=%r（需显式 /search/reset）' % m)
            return
        m = msg.data.strip().lower()
        if m in MODES:
            self.last_mode_t = time.monotonic()
            if m != self.mode:
                self.get_logger().info('mode: %s -> %s' % (self.mode, m))
            self.mode = m
        else:
            self.get_logger().warn('未知 mode: %r（忽略）' % msg.data)

    def _publish_zero(self):
        self.pub.publish(Twist())

    def _on_abort(self, msg):
        """急停：锁存并强制 stop，立即发零；锁存直到 /search/reset。"""
        first = not self._estop_latched
        self._estop_latched = True
        if self.mode != 'stop' or first:
            self.get_logger().warn(
                '收到 /search/abort：急停锁存，mode %s -> stop（忽略后续 mode 心跳）'
                % self.mode)
        self.mode = 'stop'
        self._publish_zero()

    def _on_reset(self, msg):
        """急停复位：仅清除锁存，mode 保持 stop，等新的非 stop 心跳。"""
        was = self._estop_latched
        self._estop_latched = False
        self.mode = 'stop'
        self.last_mode_t = time.monotonic()
        if was:
            self.get_logger().info(
                '收到 /search/reset：急停锁存已清除（mode 保持 stop，等待新授权心跳）')
        else:
            self.get_logger().info('收到 /search/reset：急停本就未锁存（幂等，mode 保持 stop）')

    def _tick(self):
        now = time.monotonic()
        if self._estop_latched:
            # 锁存期间持续发零，不转发任何源
            self.mode = 'stop'
            self._publish_zero()
            return
        if self.mode != 'stop' and (now - self.last_mode_t) > self.mode_timeout:
            self.get_logger().warn(
                'mode 授权心跳超时（%.1fs 无 /search/mode）→ 强制 stop'
                % self.mode_timeout)
            self.mode = 'stop'
        out = Twist()
        if self.mode != 'stop':
            msg = self.sources.get(self.mode)
            t = self.stamps.get(self.mode, 0.0)
            if msg is not None and (now - t) < self.timeout:
                out = msg
        self.pub.publish(out)


def main():
    rclpy.init()
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

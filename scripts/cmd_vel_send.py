"""发一段 /cmd_vel，时长到了自动停（配合 go2_bridge 测试）。

用法（Jetson 宿主，需先 source ROS + unitree_ros2）：
    python3 cmd_vel_send.py <vx> <wz> <秒数> [速率Hz]

例：
    python3 cmd_vel_send.py 0.1 0.0 1.0      # 前进 0.1 m/s，共 1 秒
    python3 cmd_vel_send.py 0.0 0.3 1.0      # 原地右转 0.3 rad/s
    python3 cmd_vel_send.py 0.0 0.0 0.5      # 发零（应该不产生任何动作）

设计：发完就退出，不再发任何消息。
      go2_bridge 会在 command_timeout(0.5s) 后自己 StopMove —— 这正是要验证的行为。
"""

import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


def main():
    if len(sys.argv) < 4:
        print(__doc__)
        return 1

    vx = float(sys.argv[1])
    wz = float(sys.argv[2])
    secs = float(sys.argv[3])
    rate = float(sys.argv[4]) if len(sys.argv) > 4 else 20.0

    rclpy.init()
    node = rclpy.create_node('cmd_vel_sender')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)

    msg = Twist()
    msg.linear.x = vx
    msg.linear.y = 0.0
    msg.linear.z = 0.0
    msg.angular.x = 0.0
    msg.angular.y = 0.0
    msg.angular.z = wz

    period = 1.0 / max(rate, 1.0)
    n = 0
    t0 = time.monotonic()
    node.get_logger().info(
        '发 cmd_vel vx=%+.3f wz=%+.3f，持续 %.2f 秒，%.0f Hz'
        % (vx, wz, secs, rate))

    while time.monotonic() - t0 < secs:
        pub.publish(msg)
        n += 1
        time.sleep(period)

    node.get_logger().info(
        '已发 %d 条，停止发布。等 0.5 秒看 bridge 是否自动 StopMove。' % n)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

"""假 Target 发布器：在不动机器人的情况下验证伺服逻辑与符号。

用法：
    python3 fake_target.py [dx_px] [秒数] [--invalid]

    dx_px > 0  目标在画面右侧
    dx_px < 0  目标在画面左侧
    --invalid  发 valid=False（验证"没目标就停"）

例：
    python3 fake_target.py 200 10      # 右侧 200 px，发 10 秒
    python3 fake_target.py -200 10     # 左侧 200 px
    python3 fake_target.py 0 10        # 正中
    python3 fake_target.py 0 10 --invalid

框固定 200x280，画在画面中间偏 dx 的位置。
"""

import sys
import time

import rclpy
from go2_interfaces.msg import Target
from rclpy.node import Node

BOX_W = 200
BOX_H = 280


class Fake(Node):
    def __init__(self, dx, invalid, dist=0.0):
        super().__init__('fake_target')
        self.dx = float(dx)
        self.invalid = invalid
        self.dist = float(dist)
        self.n = 0
        self.pub = self.create_publisher(Target, '/target/state', 10)
        self.create_timer(0.1, self.tick)      # 10 Hz

    def tick(self):
        cx = 320.0 + self.dx
        x1 = cx - BOX_W / 2.0
        x2 = cx + BOX_W / 2.0
        y1 = 100.0
        y2 = y1 + BOX_H

        m = Target()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'camera_color_optical_frame'
        m.img_width = 640
        m.img_height = 480
        m.distance_m = self.dist

        if self.invalid:
            m.valid = False
            m.state = Target.STATE_SEARCH
            m.label = ''
            m.score = 0.0
            m.dx_px = 0.0
            m.dy_px = 0.0
        else:
            m.valid = True
            m.label = 'fake-target'
            m.score = 0.80
            m.x1, m.y1, m.x2, m.y2 = int(x1), int(y1), int(x2), int(y2)
            m.dx_px = float(cx - 320.0)
            m.dy_px = float((y1 + y2) / 2.0 - 240.0)
            m.state = Target.STATE_TRACK

        self.pub.publish(m)
        self.n += 1


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    invalid = '--invalid' in sys.argv

    dx = float(args[0]) if len(args) > 0 else 200.0
    secs = float(args[1]) if len(args) > 1 else 10.0

    # --dist=1.50 给一个假距离，用来验证 servo v2 的接近逻辑
    dist = 0.0
    for a in sys.argv:
        if a.startswith('--dist='):
            dist = float(a.split('=', 1)[1])

    rclpy.init()
    node = Fake(dx, invalid, dist)
    node.get_logger().info(
        '发假 Target: dx=%+.0f px, dist=%.2f m, %s, %.0f 秒'
        % (dx, dist, 'invalid' if invalid else 'valid', secs))

    t0 = time.monotonic()
    while time.monotonic() - t0 < secs and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)

    node.get_logger().info('已发 %d 条' % node.n)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

"""订阅 /target/state 并打印全部关键字段（含测距）。

用法（WSL 或 Jetson，需先 source ROS + install）：
    python3 verify_target.py [秒数]
"""
import sys
import time

import rclpy
from go2_interfaces.msg import Target
from rclpy.node import Node


class Checker(Node):
    def __init__(self):
        super().__init__('target_check')
        self.n = 0
        self.create_subscription(Target, '/target/state', self.cb, 10)

    def cb(self, m):
        self.n += 1
        if self.n <= 6:
            print('valid=%-5s label=%-11r score=%.2f  dx=%+7.1f dy=%+7.1f  '
                  'dist=%.2fm  %dx%d  state=%d'
                  % (m.valid, m.label, m.score, m.dx_px, m.dy_px,
                     m.distance_m, m.img_width, m.img_height, m.state))


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 8.0
    rclpy.init()
    node = Checker()
    t0 = time.time()
    while time.time() - t0 < secs and node.n < 6:
        rclpy.spin_once(node, timeout_sec=0.3)
    print('got %d messages from /target/state' % node.n)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

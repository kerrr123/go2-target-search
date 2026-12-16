"""读 Go2 底盘状态，把 error_code 翻译成状态机名称。

⚠️ 重要：SportModeState.error_code 不是"错误码"，是【状态机代码】。
    100  = Agile（自由状态，可走可转）
    1091 = Strike a Pose（摆姿势，静态，运动指令被忽略）
映射来自 OM1 项目的实测整理。
"""
import time

import rclpy
from rclpy.node import Node
from unitree_go.msg import SportModeState

STATE_CODES = {
    100: 'Agile（自由，可走可转）',
    1001: 'Damping（阻尼）',
    1002: 'Standing Lock（站立锁定）',
    1004: 'Crouch（蹲）',
    1006: '动作中（打招呼/伸展/跳舞/鞠躬等）',
    1007: 'Sit（坐）',
    1008: 'Front Jump（前跳）',
    1009: 'Lunge（前扑）',
    1013: 'Balance Standing（平衡站立）',
    1015: 'Regular Walking（正常行走）',
    1016: 'Regular Running（正常奔跑）',
    1017: 'Regular Endurance',
    1091: 'Strike a Pose（摆姿势，静态！运动指令会被忽略）',
    2006: 'Crouch（蹲）',
    2007: 'Dodge（闪避）',
    2008: 'Bound Run',
    2009: 'Jump Run',
    2010: 'Classic',
    2011: 'Handstand（倒立）',
    2012: 'Front Flip',
    2013: 'Back Flip',
    2014: 'Left Flip',
    2016: 'Cross Step',
    2017: 'Walk Upright',
    2019: 'Towing',
}

GAIT_NAMES = {
    0: 'idle',
    1: 'trot',
    2: 'trot_running',
    3: 'climb_stair',
    4: 'trot_obstacle',
}


class S(Node):
    def __init__(self):
        super().__init__('state_check')
        self.n = 0
        self.create_subscription(SportModeState, '/sportmodestate', self.cb, 10)

    def cb(self, m):
        self.n += 1
        if self.n <= 3:
            code = m.error_code
            print('state_code=%d [%s]'
                  % (code, STATE_CODES.get(code, '未知')))
            print('  mode=%d  gait=%d [%s]  body_height=%.3f'
                  % (m.mode, m.gait_type,
                     GAIT_NAMES.get(m.gait_type, '?'), m.body_height))
            print('  velocity=(%.3f, %.3f, %.3f)  yaw_speed=%.3f  foot_force=%s'
                  % (m.velocity[0], m.velocity[1], m.velocity[2],
                     m.yaw_speed, list(m.foot_force)))


def main():
    rclpy.init()
    node = S()
    t0 = time.time()
    while time.time() - t0 < 8 and node.n < 3:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.n == 0:
        print('没收到 /sportmodestate —— 底盘不可见')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

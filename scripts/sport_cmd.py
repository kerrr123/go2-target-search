"""通用 Go2 sport 指令工具（调试用）。

用法：
    python3 sport_cmd.py <api_id> ['<json参数>'] [--yes] [--hold 秒]

**不带 --yes 只打印，不会真发**（安全默认）。

**带 --hold N**：先发 SwitchJoystick(1027) 夺权 → 发目标指令 → 保持 N 秒，
期间每 1 秒重发夺权（遥控器一碰就会抢回控制权），结束后归还。

⚠️ 为什么需要 --hold
-------------------
实测：不夺权时发 Euler，狗"点一下头"就回水平了。两个原因
  1. 遥控器持权 → SDK 指令只被执行一瞬间
  2. 单次发布后节点立即退出 → DDS participant 消失，夺权状态失效
所以想"保持一个姿态"必须 --hold。

常用：

    1004 StandUp          '{}'
    1002 BalanceStand     '{}'
    1007 Euler            '{"x":0,"y":0.25,"z":0}'    前倾 0.25 rad
    1013 BodyHeight       '{"data":0.22}'             身高降到 0.22 m
    1009 Sit              '{}'                        坐下
    1005 StandDown        '{}'                        趴下
    1010 RiseSit          '{}'                        从坐姿站起
    1027 SwitchJoystick   '{"data":true}'             夺权
    1003 StopMove         '{}'

例：
    python3 sport_cmd.py 1007 '{"x":0,"y":0.25,"z":0}'                    # 看要发什么
    python3 sport_cmd.py 1007 '{"x":0,"y":0.25,"z":0}' --yes --hold 10    # 保持前倾 10 秒
    python3 sport_cmd.py 1004 '{}' --yes --hold 5                         # 站起并保持
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from unitree_api.msg import Request

API_SWITCH_JOYSTICK = 1027

API_NAMES = {
    1001: 'Damp', 1002: 'BalanceStand', 1003: 'StopMove', 1004: 'StandUp',
    1005: 'StandDown', 1006: 'RecoveryStand', 1007: 'Euler', 1008: 'Move',
    1009: 'Sit', 1010: 'RiseSit', 1011: 'SwitchGait', 1012: 'Trigger',
    1013: 'BodyHeight', 1014: 'FootRaiseHeight', 1015: 'SpeedLevel',
    1019: 'ContinuousGait', 1027: 'SwitchJoystick', 1028: 'Pose',
}


def parse_args(argv):
    yes = '--yes' in argv
    hold = 0.0
    rate = 0.0
    rest = []
    i = 1
    while i < len(argv):
        a = argv[i]
        if a == '--hold' and i + 1 < len(argv):
            hold = float(argv[i + 1])
            i += 2
            continue
        if a == '--rate' and i + 1 < len(argv):
            rate = float(argv[i + 1])
            i += 2
            continue
        if not a.startswith('--'):
            rest.append(a)
        i += 1
    return yes, hold, rate, rest


def main():
    yes, hold_sec, rate, args = parse_args(sys.argv)

    if not args:
        print(__doc__)
        return 1

    api_id = int(args[0])
    param = args[1] if len(args) > 1 else '{}'
    try:
        json.loads(param)
    except ValueError as exc:
        print('参数不是合法 JSON: %s  (%s)' % (param, exc))
        return 1

    name = API_NAMES.get(api_id, 'UNKNOWN')
    if not yes:
        print('[DRY] %s(%d)  %s' % (name, api_id, param))
        if hold_sec > 0:
            print('      --hold %.1f s：会先夺权(1027)，期间每秒重发，结束后归还'
                  % hold_sec)
        print('      加 --yes 才会真正发送')
        return 0

    rclpy.init()
    node = rclpy.create_node('sport_cmd')
    pub = node.create_publisher(Request, '/api/sport/request', 10)

    def send(aid, par):
        req = Request()
        req.header.identity.id = 0
        req.header.identity.api_id = aid
        req.parameter = par
        for _ in range(2):
            pub.publish(req)
            time.sleep(0.03)

    # 等 DDS 发现底盘订阅者，否则单发会丢
    for _ in range(40):
        rclpy.spin_once(node, timeout_sec=0.05)

    if hold_sec > 0.0:
        send(API_SWITCH_JOYSTICK, '{"data":true}')
        time.sleep(0.5)
        node.get_logger().info(
            '已夺权(1027)，发送 %s(%d)%s'
            % (name, api_id,
               '，%.0f Hz 重发' % rate if rate > 0 else '（只发一次）'))
        send(api_id, param)
        t0 = time.time()
        last_claim = t0
        last_resend = t0
        period = (1.0 / rate) if rate > 0 else 1e9
        while time.time() - t0 < hold_sec:
            now = time.time()
            rclpy.spin_once(node, timeout_sec=0.02)
            if now - last_resend >= period:
                send(api_id, param)
                last_resend = now
            if now - last_claim >= 1.0:
                send(API_SWITCH_JOYSTICK, '{"data":true}')
                last_claim = now
        send(API_SWITCH_JOYSTICK, '{"data":false}')
        node.get_logger().info('保持 %.1f s 结束，已归还控制权' % hold_sec)
    else:
        send(api_id, param)
        node.get_logger().info(
            '%s(%d) %s 已发送（未夺权，可能只动一下）' % (name, api_id, param))

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

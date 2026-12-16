"""视觉伺服 v1：只转向。

上游：/target/state (go2_interfaces/Target)
下游：/cmd_vel    (geometry_msgs/Twist)   —— 由 go2_bridge 转成 sport API

为什么 v1 只转向
---------------
转向只需要 `dx_px`（水平像素偏差），现在就有；"走近并停在 0.6–0.8 m"
还需要 `distance_m`，那是 v2 的事。先把转向调对了，风险也最小。

⚠️ 符号是这个节点最容易翻车的地方
--------------------------------
    dx_px = 框中心 − 画面中心
      dx > 0 → 目标在画面右侧 → 该【右转】
      dx < 0 → 目标在左侧     → 该【左转】

    ROS 约定：wz > 0 = 左转（逆时针）

    所以 wz = sign * kp * dx_px，sign 默认 -1.0

    符号搞反会形成正反馈：目标在右，狗往左转，越转越偏，最后原地疯转。
    所以 `sign` 做成参数，第一次测试先 dry_run 看符号。

⚠️ 步态预热
-----------
纯 yaw（vx=0）不足以让 Go2 迈步，只会"有转向趋势"。所以授权后先发一小段
vx+vyaw 弧线把步态热起来（前人的 gait_primer.py 就是这个作用）。
`prime_gait` 默认 false；为 true 时也只在授权（/search/mode=servo 心跳新鲜）
后才执行，启动/非授权期间绝不预热。

⚠️ 运动授权
-----------
仅当 `arm_topic`（默认 /search/mode）在 `arm_timeout_sec`（默认 1.5s）内
收到 `servo` 时才允许输出非零速度。收到 stop/nav/scan 或心跳超时立即撤销：
输出置零并把跟踪状态重置回 INIT（重新授权后重新按 INIT/PRIME/SETTLE/TRACK 走）。

⚠️ 急停锁存（C-07）
-------------------
订阅 `/search/abort`（std_msgs/Empty）：立即置 `_estop_latched=True`、撤销授权、
输出归零、状态回 INIT（未授权/启动状态也立即生效）。锁存期间忽略 `servo`
心跳且不刷新 `_arm_last_t`。只能由显式 `/search/reset` 清除；复位后不自动授权，
必须等待新的新鲜 `servo` 心跳。`max_runtime_sec` 触发的 `_halted` 不受 reset 影响。

⚠️ 参数服务
-----------
Foxy rclpy 支持 `Node(start_parameter_services=False)`：不创建参数 set/get 服务，
launch/yaml 的 parameter overrides 仍生效（C-04）。

⚠️ 前进避障门控（H-05）
-----------------------
只约束 vx>0（approach/prime/lost_hold 保持前进都算），不影响转向 wz。
默认 `require_clear_scan=true`：订阅 `obstacle_topic`（默认 `/scan`，
sensor_msgs/LaserScan，实测 Jetson 上可见且有两个发布者：unitree 雷达 bare
DDS 与 pointcloud_to_laserscan_node）。本次需要 vx>0 时，若扫描从未收到/
超过 `obstacle_timeout_sec`（默认 1.0s）/格式无效/前方 ±obstacle_fov_deg/2
扇区内最小有效距离 < `obstacle_stop_distance`（默认 0.55m）→ 强制 vx=0，
转向仍按 dx 计算。NaN/Inf/超出 [range_min, range_max] 的读数在求最小距离时
忽略；但扇区内没有任何有限有效读数（全为 NaN/Inf/超量程）、或 ranges 为空/
残缺导致前方扇区覆盖不到时，按“无有效测距数据”fail-safe 阻止前进。
`require_clear_scan=false` 恢复旧行为。
**Jetson 上若收不到 `/scan` 会直接阻止前进（安全默认）**，可在现场显式关掉。

⚠️ 状态心跳（只读遥测）
-----------------------
约 1 Hz 发布 `/go2/servo/status`（std_msgs/String，JSON），由 `status_payload()`
生成：online / authorized / estop / halted / enable / dry_run /
state（INIT|PRIME|SETTLE|TRACK）/ reason（disabled / halted / estop / dry_run /
authorized / idle）。只读，不改变授权、门控或输出行为。
"""

import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

from go2_interfaces.msg import Target

ST_INIT = 0
ST_PRIME = 1
ST_SETTLE = 2
ST_TRACK = 3

ST_NAMES = {ST_INIT: 'INIT', ST_PRIME: 'PRIME', ST_SETTLE: 'SETTLE', ST_TRACK: 'TRACK'}

ABORT_TOPIC = '/search/abort'   # std_msgs/Empty：急停锁存
RESET_TOPIC = '/search/reset'   # std_msgs/Empty：清急停锁存（不清 _halted）
STATUS_TOPIC = '/go2/servo/status'   # std_msgs/String JSON：只读状态心跳（约 1 Hz）


def as_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


class Servo(Node):

    def __init__(self):
        # C-04：不创建参数 set/get 服务；launch/yaml 的 overrides 仍生效。
        super().__init__('go2_servo', start_parameter_services=False)

        # ---------------- 话题 ----------------
        self.target_topic = str(self.declare_parameter(
            'target_topic', '/target/state').value)
        self.cmd_topic = str(self.declare_parameter(
            'cmd_topic', '/cmd_vel_servo').value)

        # ---------------- 安全闸 ----------------
        self.enable = as_bool(self.declare_parameter('enable', False).value)
        self.dry_run = as_bool(self.declare_parameter('dry_run', True).value)
        self.max_runtime_sec = float(self.declare_parameter('max_runtime_sec', 0.0).value)

        # ---------------- 运动授权（跨机心跳） ----------------
        # 只有最近 arm_timeout_sec 内收到 /search/mode=servo 才允许非零输出；
        # stop/nav/scan 或超时立即撤销。
        self.arm_topic = str(self.declare_parameter('arm_topic', '/search/mode').value)
        self.arm_timeout_sec = float(
            self.declare_parameter('arm_timeout_sec', 1.5).value)

        # ---------------- 控制律 ----------------
        self.kp = float(self.declare_parameter('kp', 0.003).value)          # rad/s per px
        self.sign = float(self.declare_parameter('sign', -1.0).value)       # 见文件头
        self.max_wz = float(self.declare_parameter('max_wz', 0.40).value)
        self.deadband_px = float(self.declare_parameter('deadband_px', 30.0).value)
        self.lowpass_tau = float(self.declare_parameter('lowpass_tau', 0.15).value)
        self.min_wz = float(self.declare_parameter('min_wz', 0.0).value)

        # ---------------- 数据新鲜度 ----------------
        self.target_timeout = float(self.declare_parameter('target_timeout', 1.5).value)
        self.lost_hold_sec = float(self.declare_parameter('lost_hold_sec', 0.30).value)
        self.publish_rate = float(self.declare_parameter('publish_rate', 15.0).value)

        # ---------------- 前进（v2） ----------------
        # 默认关闭：先只转向验证过，再显式打开才前进
        self.enable_approach = as_bool(
            self.declare_parameter('enable_approach', False).value)
        self.kp_v = float(self.declare_parameter('kp_v', 0.40).value)         # m/s per m
        self.max_vx = float(self.declare_parameter('max_vx', 0.25).value)
        # Go2 的 trot 步态有最小速度门限：低于它只会「身体前倾但不迈步」。
        # 所以只要还没进到位窗口，速度就不低于 min_vx。
        self.min_vx = float(self.declare_parameter('min_vx', 0.16).value)
        self.standoff_m = float(self.declare_parameter('standoff_m', 0.70).value)
        self.arrive_band = float(self.declare_parameter('arrive_band', 0.10).value)
        self.min_distance_m = float(
            self.declare_parameter('min_distance_m', 0.55).value)

        # ---------------- 前进避障门控（H-05）----------------
        # 只约束 vx>0；扫描缺失/过期/前方扇区有障碍 → vx=0（转向 wz 不受影响）。
        self.obstacle_topic = str(
            self.declare_parameter('obstacle_topic', '/scan').value)
        self.require_clear_scan = as_bool(
            self.declare_parameter('require_clear_scan', True).value)
        self.obstacle_stop_distance = float(
            self.declare_parameter('obstacle_stop_distance', 0.55).value)
        self.obstacle_fov_deg = float(
            self.declare_parameter('obstacle_fov_deg', 60.0).value)
        self.obstacle_timeout_sec = float(
            self.declare_parameter('obstacle_timeout_sec', 1.0).value)

        # ---------------- 步态预热 ----------------
        # 默认关闭；为 true 时也只在首次授权后才执行，不在启动/非授权时预热。
        self.prime_gait = as_bool(self.declare_parameter('prime_gait', False).value)
        self.prime_vx = float(self.declare_parameter('prime_vx', 0.15).value)
        self.prime_wz = float(self.declare_parameter('prime_wz', 0.30).value)
        self.prime_duration = float(self.declare_parameter('prime_duration', 0.50).value)
        self.prime_settle = float(self.declare_parameter('prime_settle', 2.00).value)

        self.log_every_sec = float(self.declare_parameter('log_every_sec', 1.0).value)

        self._validate()

        self._last_target = None
        self._last_target_t = None
        self._last_valid_t = 0.0
        self._last_cmd = None
        self._last_out = (0.0, 0.0)
        self._wz = 0.0
        self._state = ST_INIT
        self._prime_t0 = 0.0
        self._settle_t0 = 0.0
        self._t0 = time.monotonic()
        self._last_log_t = 0.0
        self._halted = False
        self._authorized = False
        self._estop_latched = False
        self._arm_last_t = None
        self._last_arm_unknown_log_t = 0.0
        self._last_lock_log_t = 0.0
        # 避障门控（H-05）：最近一次 LaserScan 的解析结果
        self._scan_t = None
        self._scan_front_min = None    # 前方扇区最小有效距离；None=全 Inf/NaN（空旷）
        self._scan_problem = ''        # 扫描格式无效/扇区无有效射线等原因
        self._last_obstacle_log_t = 0.0

        self._pub = self.create_publisher(Twist, self.cmd_topic, 10)
        # 只读状态心跳（供 Web 服务状态卡显示；不参与授权/门控/输出路径）
        self.status_pub = self.create_publisher(String, STATUS_TOPIC, 10)
        self.create_subscription(Target, self.target_topic, self._on_target, 10)
        self.create_subscription(String, self.arm_topic, self._on_arm, 10)
        self.create_subscription(Empty, ABORT_TOPIC, self._on_abort, 10)
        self.create_subscription(Empty, RESET_TOPIC, self._on_reset, 10)
        self.create_subscription(
            LaserScan, self.obstacle_topic, self._on_scan, 10)
        self.create_timer(1.0 / self.publish_rate, self._tick)
        # 状态心跳 1 Hz：只读，不改变授权/门控/输出逻辑
        self._last_status_err_log_t = 0.0
        self.create_timer(1.0, self._publish_status)

        self.get_logger().warning(
            'go2_servo 启动：enable=%s dry_run=%s  authorized=false  模式=%s'
            % (self.enable, self.dry_run,
               '转向 + 接近（v2）' if self.enable_approach else '只转向（v1）'))
        self.get_logger().info(
            '运动授权：初始未授权；%s 最近 %.1fs 内收到 servo 才允许非零输出，'
            'stop/nav/scan/超时立即撤销（输出归零、状态回 INIT）'
            % (self.arm_topic, self.arm_timeout_sec))
        self.get_logger().info(
            '订阅 %s -> %s  kp=%.4f sign=%+.1f 死区 %.0f px  限幅 %.2f rad/s'
            % (self.target_topic, self.cmd_topic, self.kp, self.sign,
               self.deadband_px, self.max_wz))
        self.get_logger().info(
            '急停/复位：订阅 %s（急停锁存、撤销授权、输出归零）与 %s'
            '（清锁存后等新的 servo 心跳，不清 _halted）'
            % (ABORT_TOPIC, RESET_TOPIC))
        self.get_logger().info(
            '前进避障门控（仅 vx>0）：require_clear_scan=%s（%s 最近 %.1fs 内，'
            '前方 ±%.1f° 扇区最小有效距离 >= %.2fm 才允许前进；'
            '缺失/过期/障碍 → vx=0，wz 不受影响）'
            % (self.require_clear_scan, self.obstacle_topic,
               self.obstacle_timeout_sec, self.obstacle_fov_deg / 2.0,
               self.obstacle_stop_distance))
        if not self.require_clear_scan:
            self.get_logger().warning(
                'require_clear_scan=false —— 已跳过前进避障门控（仅限现场临时调试，'
                '前进不再检查 %s）' % self.obstacle_topic)
        else:
            self.get_logger().warning(
                '避障门控已启用：若收不到 %s 或扫描过期/前方有障碍，将禁止前进 '
                'vx>0（只允许转向；fail-safe）' % self.obstacle_topic)
        if not self.enable:
            self.get_logger().warning('enable=false —— 本节点不会发布任何 cmd_vel')
        elif self.dry_run:
            self.get_logger().warning('dry_run=true —— 只打印，不真的发')
        if self.prime_gait:
            self.get_logger().warning(
                '步态预热（仅授权后）：vx=%.2f wz=%.2f 持续 %.2fs，settle %.2fs'
                % (self.prime_vx, self.prime_wz, self.prime_duration, self.prime_settle))
        else:
            self.get_logger().info(
                'prime_gait=false —— 授权后直接进入跟踪，不做预热弧线')

    def _validate(self):
        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate 必须 > 0')
        if self.target_timeout <= 0.0:
            raise ValueError('target_timeout 必须 > 0')
        if self.kp < 0.0:
            raise ValueError('kp 不能为负')
        if self.sign not in (-1.0, 1.0):
            raise ValueError('sign 只能是 +1 或 -1')
        if self.arrive_band < 0.0 or self.arrive_band >= self.standoff_m:
            raise ValueError('arrive_band 必须 < standoff_m')
        if self.min_distance_m >= self.standoff_m:
            raise ValueError('min_distance_m 必须 < standoff_m')
        if self.min_vx < 0.0:
            raise ValueError('min_vx 不能为负')
        if self.min_vx > self.max_vx:
            raise ValueError('min_vx 不能大于 max_vx')
        if self.arm_timeout_sec <= 0.0:
            raise ValueError('arm_timeout_sec 必须 > 0')
        if not self.arm_topic:
            raise ValueError('arm_topic 不能为空')
        if not self.obstacle_topic:
            raise ValueError('obstacle_topic 不能为空')
        if self.obstacle_stop_distance <= 0.0:
            raise ValueError('obstacle_stop_distance 必须 > 0')
        if not (0.0 < self.obstacle_fov_deg <= 360.0):
            raise ValueError('obstacle_fov_deg 必须在 (0, 360]')
        if self.obstacle_timeout_sec <= 0.0:
            raise ValueError('obstacle_timeout_sec 必须 > 0')

    # ---------------------------------------------------------------- 输入
    def _on_target(self, msg):
        self._last_target = msg
        self._last_target_t = time.monotonic()

    # ---------------------------------------------------------------- 避障（H-05）
    def _on_scan(self, msg):
        """解析 LaserScan 前方扇区最小有效距离（只读订阅，不发布）。"""
        now = time.monotonic()
        problem = ''
        front_min = None
        try:
            angle_min = float(msg.angle_min)
            angle_inc = float(msg.angle_increment)
            range_min = float(msg.range_min)
            range_max = float(msg.range_max)
            ranges = list(msg.ranges)
            if not all(math.isfinite(v) for v in
                       (angle_min, angle_inc, range_min, range_max)):
                problem = '角度/量程参数非有限值'
            elif angle_inc == 0.0 and len(ranges) > 1:
                problem = 'angle_increment=0'
            elif not ranges:
                problem = 'ranges 为空'
            elif range_max <= range_min:
                problem = 'range_max<=range_min'
            else:
                half = math.radians(self.obstacle_fov_deg) / 2.0
                covered = False
                for i, raw in enumerate(ranges):
                    try:
                        r = float(raw)
                    except (TypeError, ValueError):
                        continue
                    angle = angle_min + i * angle_inc
                    # 归一到 [-pi, pi]，正确处理 angle_min 从 +pi 或 -pi 起步的扫描
                    diff = math.atan2(math.sin(angle), math.cos(angle))
                    if abs(diff) > half + 1e-9:
                        continue
                    covered = True
                    # NaN/Inf/超出 [range_min, range_max] 的读数忽略
                    if not math.isfinite(r):
                        continue
                    if r < range_min or r > range_max:
                        continue
                    if front_min is None or r < front_min:
                        front_min = r
                if not covered:
                    problem = ('前方扇区无有效射线（ranges 残缺或角度范围不含前方）')
                elif front_min is None:
                    # 扇区内无任何有限有效读数（全为 NaN/Inf/超量程）：
                    # 无法确认前方安全，按无数据 fail-safe 阻止前进。
                    problem = '前方扇区无有效距离读数（全为 NaN/Inf/超量程）'
        except (AttributeError, TypeError, ValueError, IndexError) as exc:
            problem = '扫描解析失败: %s' % exc
            front_min = None
        self._scan_t = now
        self._scan_front_min = front_min
        self._scan_problem = problem

    def _forward_clear(self, now):
        """返回 (是否允许前进, 原因)。扫描缺失/过期/无效/有障碍一律拒绝。"""
        if not self.require_clear_scan:
            return True, ''
        if self._scan_t is None:
            return False, '尚未收到 %s' % self.obstacle_topic
        age = now - self._scan_t
        if age > self.obstacle_timeout_sec:
            return False, '%s 扫描超时 %.2fs（> %.2fs）' % (
                self.obstacle_topic, age, self.obstacle_timeout_sec)
        if self._scan_problem:
            return False, self._scan_problem
        if (self._scan_front_min is not None
                and self._scan_front_min < self.obstacle_stop_distance):
            return False, '前方扇区最小有效距离 %.2fm < %.2fm' % (
                self._scan_front_min, self.obstacle_stop_distance)
        return True, ''

    def _limit_forward(self, now, vx, wz):
        """H-05：只约束 vx>0；被挡时 vx=0，wz 原样保持。"""
        if vx <= 0.0:
            return vx, wz
        allowed, why = self._forward_clear(now)
        if allowed:
            return vx, wz
        if (self.log_every_sec > 0.0
                and (now - self._last_obstacle_log_t) >= self.log_every_sec):
            self._last_obstacle_log_t = now
            self.get_logger().warning(
                '禁止前进（vx>0）：%s → 强制 vx=0（转向 wz 保持）' % why)
        return 0.0, wz

    def _locked_warn(self, now, text):
        """锁存期间的心跳忽略日志：按 log_every_sec 节流。"""
        if (self.log_every_sec > 0.0
                and (now - self._last_lock_log_t) >= self.log_every_sec):
            self._last_lock_log_t = now
            self.get_logger().warning(text)

    def _on_arm(self, msg):
        """授权心跳（std_msgs/String）：只有 servo 授权；stop/nav/scan 撤销。

        未知值忽略：不改变授权，也不刷新心跳时间。
        _halted / 急停锁存期间忽略所有授权消息且不刷新心跳、不重新授权。
        """
        now = time.monotonic()
        mode = str(getattr(msg, 'data', '') or '').strip().lower()
        if self._halted:
            self._locked_warn(
                now, '已锁死（需重启节点），忽略授权消息 %r' % mode)
            return
        if self._estop_latched:
            self._locked_warn(
                now, '急停锁存中（需 %s），忽略授权消息且不刷新心跳: %r'
                % (RESET_TOPIC, mode))
            return
        if mode == 'servo':
            self._arm_last_t = now
            if not self._authorized:
                self._authorized = True
                self._reset_tracking()
                self.get_logger().warning(
                    'servo 授权（%s=servo，心跳 %.1fs 超时）'
                    % (self.arm_topic, self.arm_timeout_sec))
            return
        if mode in ('stop', 'nav', 'scan'):
            self._arm_last_t = None
            if self._authorized:
                self._authorized = False
                self._reset_tracking()
                self.get_logger().warning(
                    'servo 授权撤销（mode=%s）—— 输出归零、状态回 INIT' % mode)
            return
        if (self.log_every_sec > 0.0
                and (now - self._last_arm_unknown_log_t) >= self.log_every_sec):
            self._last_arm_unknown_log_t = now
            self.get_logger().warning(
                '忽略未知授权模式: %r（不改变授权/不刷新心跳）'
                % getattr(msg, 'data', None))

    def _reset_tracking(self):
        """撤销/超时后重置跟踪状态（保住输入目标，仅清控制状态）。"""
        self._state = ST_INIT
        self._wz = 0.0
        self._last_cmd = None
        self._last_valid_t = 0.0
        self._prime_t0 = 0.0
        self._settle_t0 = 0.0

    # ---------------------------------------------------------------- 急停/复位
    def _on_abort(self, _msg=None):
        """急停请求（std_msgs/Empty）：立即撤销授权、输出零、状态回 INIT。"""
        self._estop_latched = True
        self._authorized = False
        self._arm_last_t = None
        self._reset_tracking()
        self._last_out = (0.0, 0.0)
        if self.enable and not self._halted:
            self._publish(0.0, 0.0)
        self.get_logger().error(
            '收到急停 %s：已锁存（需 %s 显式复位）—— 授权撤销、输出归零、'
            '状态回 INIT；锁存期间忽略 servo 心跳' % (ABORT_TOPIC, RESET_TOPIC))

    def _on_reset(self, _msg=None):
        """显式复位：清急停锁存；不自动授权、不清 _halted。"""
        was_latched = self._estop_latched
        self._estop_latched = False
        if self._halted:
            self.get_logger().warning(
                '收到 %s：急停锁存已清除，但 _halted 锁死（需重启节点）仍生效，'
                '不授权/不输出' % RESET_TOPIC)
            return
        if was_latched:
            self._authorized = False
            self._arm_last_t = None
            self._reset_tracking()
            self.get_logger().warning(
                '收到 %s：急停锁存已清除 —— 不自动授权，等待新的新鲜 %s=servo 心跳'
                % (RESET_TOPIC, self.arm_topic))
        else:
            self.get_logger().info(
                '收到 %s：当前无急停锁存（不改变授权）' % RESET_TOPIC)

    # ---------------------------------------------------------------- 状态心跳
    def _status_reason(self):
        """当前为何（不）输出：短代码，按安全优先级返回。只读。"""
        if not self.enable:
            return 'disabled'
        if self._halted:
            return 'halted'
        if self._estop_latched:
            return 'estop'
        if self.dry_run:
            return 'dry_run'
        if self._authorized:
            return 'authorized'
        return 'idle'

    def status_payload(self):
        """只读状态快照（/go2/servo/status 的 JSON 内容），不改变任何状态。"""
        return {
            'online': True,
            'authorized': bool(self._authorized),
            'estop': bool(self._estop_latched),
            'halted': bool(self._halted),
            'enable': bool(self.enable),
            'dry_run': bool(self.dry_run),
            'state': ST_NAMES.get(self._state, 'INIT'),
            'reason': self._status_reason(),
        }

    def _publish_status(self):
        """约 1 Hz 发布只读状态心跳；任何异常都不影响授权/输出路径。"""
        try:
            msg = String()
            msg.data = json.dumps(
                self.status_payload(), ensure_ascii=False, separators=(',', ':'))
            self.status_pub.publish(msg)
        except Exception as exc:                     # noqa: BLE001
            now = time.monotonic()
            if (self.log_every_sec > 0.0
                    and (now - self._last_status_err_log_t)
                    >= self.log_every_sec):
                self._last_status_err_log_t = now
                try:
                    self.get_logger().warning(
                        '发布 %s 状态心跳失败: %s' % (STATUS_TOPIC, exc))
                except Exception:                    # noqa: BLE001
                    pass

    # ---------------------------------------------------------------- 输出
    def _publish(self, vx, wz):
        self._last_out = (vx, wz)
        if self.dry_run:
            return                                   # 打印交给 _log，这里不刷屏
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self._pub.publish(msg)

    # ---------------------------------------------------------------- 主循环
    def _tick(self):
        if not self.enable or self._halted:
            return

        now = time.monotonic()
        if self.max_runtime_sec > 0.0 and (now - self._t0) > self.max_runtime_sec:
            self._halted = True
            self._publish(0.0, 0.0)
            self.get_logger().error(
                '到达 max_runtime_sec=%.1fs，已锁死（需重启节点）' % self.max_runtime_sec)
            return

        # ---- 急停锁存：输出零、回 INIT，直到 /search/reset 且新 servo 心跳 ----
        if self._estop_latched:
            self._authorized = False
            self._reset_tracking()
            self._publish(0.0, 0.0)
            self._log(now, '急停锁存中（需 %s 复位后等待新 servo 心跳）'
                      % RESET_TOPIC)
            return

        # ---- 运动授权检查（放在 runtime 检查之后、所有控制逻辑之前）----
        if (self._authorized
                and (self._arm_last_t is None
                     or (now - self._arm_last_t) > self.arm_timeout_sec)):
            self._authorized = False
            self._arm_last_t = None
            self._reset_tracking()
            self.get_logger().warning(
                'servo 授权心跳超时（> %.1fs）—— 输出归零、状态回 INIT'
                % self.arm_timeout_sec)
        if not self._authorized:
            self._reset_tracking()
            self._publish(0.0, 0.0)
            self._log(
                now,
                '未授权（等待 %s=servo 且心跳 <= %.1fs）'
                % (self.arm_topic, self.arm_timeout_sec))
            return

        # ---- 授权后步态预热（仅首次进入跟踪前）----
        if self._state == ST_INIT:
            if self.prime_gait:
                self._state = ST_PRIME
                self._prime_t0 = now
                self.get_logger().warning('开始步态预热')
            else:
                self._state = ST_TRACK

        if self._state == ST_PRIME:
            if (now - self._prime_t0) < self.prime_duration:
                pvx, pwz = self._limit_forward(now, self.prime_vx, self.prime_wz)
                self._publish(pvx, pwz)
                return
            self._publish(0.0, 0.0)
            self._settle_t0 = now
            self._state = ST_SETTLE
            self.get_logger().warning('预热结束，settle %.1fs' % self.prime_settle)
            return

        if self._state == ST_SETTLE:
            if (now - self._settle_t0) < self.prime_settle:
                self._publish(0.0, 0.0)
                return
            self._state = ST_TRACK
            self.get_logger().warning('进入跟踪状态')

        # ---- 跟踪 ----
        if self._last_target is None or self._last_target_t is None:
            self._reset_filter()
            self._publish(0.0, 0.0)
            return

        age = now - self._last_target_t
        msg = self._last_target

        if age > self.target_timeout:
            self._reset_filter()
            self._last_cmd = None
            self._publish(0.0, 0.0)
            self._log(now, '目标数据过期 %.1fs' % age)
            return

        if not msg.valid:
            # valid 会单帧抖动。短暂丢失时保持上次输出，避免动作一顿一顿；
            # 超过 lost_hold_sec 才真的停。
            if (self.lost_hold_sec > 0.0
                    and self._last_cmd is not None
                    and (now - self._last_valid_t) < self.lost_hold_sec):
                hvx, hwz = self._limit_forward(
                    now, self._last_cmd[0], self._last_cmd[1])
                self._publish(hvx, hwz)
                self._log(now, '目标短暂丢失，保持输出')
                return
            self._reset_filter()
            self._last_cmd = None
            self._publish(0.0, 0.0)
            self._log(now, '无有效目标')
            return

        self._last_valid_t = now
        dx = float(msg.dx_px)
        dist = float(msg.distance_m)

        # ---- 距离决策（v2，默认关闭）----
        vx = 0.0
        note = ''
        if self.enable_approach and dist > 0.0:
            if dist < self.min_distance_m:
                # 太近：停下，安全优先（别顶到目标）
                self._reset_filter()
                self._last_cmd = (0.0, 0.0)
                self._publish(0.0, 0.0)
                self._log(now, '⚠ 距离 %.2f m < 最小 %.2f m，停'
                          % (dist, self.min_distance_m))
                return
            err = dist - self.standoff_m
            if abs(err) <= self.arrive_band:
                note = '已到位 %.2f m' % dist
            else:
                vx = max(-self.max_vx, min(self.max_vx, self.kp_v * err))
                # 关键：低于步态门限只会「身体前倾不迈步」，永远到不了目标。
                # 所以没进到位窗口时，速度兜底到 min_vx。
                if self.min_vx > 0.0 and abs(vx) < self.min_vx:
                    vx = math.copysign(self.min_vx, vx)
                note = '趋近 %.2f m' % dist

        # ---- 转向 ----
        if abs(dx) <= self.deadband_px:
            raw = 0.0
        else:
            raw = self.sign * self.kp * dx
            raw = max(-self.max_wz, min(self.max_wz, raw))
            if self.min_wz > 0.0 and abs(raw) < self.min_wz:
                raw = math.copysign(self.min_wz, raw)

        dt = 1.0 / self.publish_rate
        alpha = (dt / (self.lowpass_tau + dt)) if self.lowpass_tau > 0.0 else 1.0
        self._wz += (raw - self._wz) * alpha

        vx, self._wz = self._limit_forward(now, vx, self._wz)
        self._publish(vx, self._wz)
        self._last_cmd = (vx, self._wz)
        self._log(now, 'dx=%+.0f d=%.2f -> vx=%+.2f wz=%+.2f %s'
                  % (dx, dist, vx, self._wz, note))

    def _reset_filter(self):
        self._wz = 0.0

    def _log(self, now, text):
        """统一日志：速率受限，始终带上当前输出，方便看决策依据。"""
        if self.log_every_sec > 0.0 and (now - self._last_log_t) >= self.log_every_sec:
            self._last_log_t = now
            vx, wz = self._last_out
            self.get_logger().info(
                '%s vx=%+.3f wz=%+.3f  %s'
                % ('[DRY]' if self.dry_run else '[OUT]', vx, wz, text))

    def shutdown(self):
        try:
            self._publish(0.0, 0.0)
        except Exception:                            # noqa: BLE001
            pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Servo()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:                         # noqa: BLE001
        if node is not None:
            node.get_logger().error('go2_servo 失败: %s' % exc)
        else:
            print('go2_servo 启动失败: %s' % exc)
        raise SystemExit(1)
    finally:
        if node is not None:
            node.shutdown()
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

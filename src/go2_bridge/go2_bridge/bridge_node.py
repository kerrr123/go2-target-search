"""运动桥：/cmd_vel -> /api/sport/request。

为什么要有这一层
----------------
上游（伺服/遥控/脚本）只说「往前走 0.2 m/s、右转 0.3 rad/s」，
不关心 Go2 的 sport API 长什么样。这个节点负责：

  1. 换算成 unitree_api/Request（Move=1008, StopMove=1003）
  2. **限幅**：绝不让上游把速度推到危险值
  3. **超时归零**：上游挂了 / 网络断了，500 ms 内必须停下
  4. **软启动**：从 0 平滑到目标，避免一上来就窜
  5. **夺权**：物理遥控器持权时底盘会静默丢弃 Move —— 必须发 SwitchJoystick(1027)
  6. **重触发**：底盘会忽略长期不变的 Move，需周期性重发

安全设计（状态机 + 多道闸）
---------------------------
  a. 默认 `enable_motion=false` + `dry_run=true` —— 不加参数启动**绝对不动**
  b. 必须同时给 `enable_motion:=true dry_run:=false` 才会真正下发
  c. 可选 `max_runtime_sec`：到点强制停并锁死，需重启节点才恢复
  d. **运动授权门控**：默认 disarmed。订阅 `arm_topic`（默认 `/search/mode`），
     只有收到 `nav`/`scan`/`servo` 且心跳在 `arm_timeout_sec`（默认 1.5s）内
     才 armed；`stop` 或超时立即 disarmed。disarmed 时绝不发 Move、绝不周期
     递归夺权 SwitchJoystick(1027)，`/cmd_vel_mux` 指令一律忽略（含零）。
     从 armed 变 disarmed 时发一次 StopMove(1003) 并归还控制权
     （SwitchJoystick data:false，一次）。
  e. **机器人状态校验（前置门 + 状态故障锁存）**：默认要求 `/sportmodestate`
     最近 `state_timeout_sec`（默认 1.0s）内上报 `error_code==100`（Agile）。
     未通过时**不 arm、不 claim、不发 Move**，并进入 `_state_fault` 锁存，
     需 `/search/reset` 显式复位；armed 期间状态失效则立即 disarm（StopMove +
     归还一次）并同样进入 `_state_fault`，不会在状态恢复后自动重新 arm/Move。
     `require_agile_state=false` 时该门不启用（保持旧行为）。
  f. **急停锁存（`/search/abort`）**：收到后置 `_estop_latched=True`（即使当前
     disarmed 也锁存），若已 armed 立即 disarm（StopMove + 归还一次）。锁存期间
     忽略 `/search/mode`（不刷新心跳）、`/go2/pose`、`/cmd_vel_mux`，`_tick` 不输出。
     只能由显式 `/search/reset` 清除；复位后不会自动 arm，必须等待新的新鲜 arm
     心跳。`max_runtime_sec` 触发的 `_halted` 是永久锁死，`/search/reset` 不清除。
  g. **参数服务关闭**：Foxy rclpy 支持 `Node(start_parameter_services=False)`，
     不创建 set/get_parameters 服务，launch/yaml 传入的 parameter_overrides 仍生效。
  h. **姿态指令门**：`/go2/pose` 的 `stand_up`/`stand_down` 必须同时满足
     enable_motion、未 halted、未急停、无状态/健康故障、已授权（stand_down 保留
     disarm 后 `pose_grace_sec` 宽限）并通过状态门与健康门，否则只告警忽略。
  i. **健康门（H-07，独立锁存 `_health_fault`）**：默认要求 `health_topic`
     （实测 `/lf/lowstate`，unitree_go/LowState，与 `/lowstate` 同源）在
     `health_timeout_sec`（默认 2.0s）内上报有效健康数据，且满足
     `bms_state.soc >= battery_min_soc`（默认 20%）、BMS NTC 温度
     （`bq_ntc`/`mcu_ntc`，单位 °C）`<= battery_max_temp_c`（默认 55°C）、
     电机温度 `motor_state[].temperature <= motor_max_temp_c`（默认 75°C）、
     IMU 姿态（`imu_state.rpy`，弧度；缺失时用 `quaternion` 换算）未持续倾倒
     （|roll|/|pitch| 超过 `fall_roll_deg`/`fall_pitch_deg`，默认 45°，
     持续 `fall_confirm_sec` 默认 0.5s 才判定）。任一不满足或从未收到/超时/
     字段无效 → 立即 disarm（StopMove + 归还）并置 `_health_fault=True`，
     锁存期间忽略 arm 心跳/pose/cmd/claim，需 `/search/reset` 清除；复位后
     也要新的新鲜 arm 心跳，不自动 arm/Move。`require_health_state=false`
     时跳过健康门（不触发健康故障锁存，会打印告警，仅限现场临时使用）。
     **启动后若收不到健康数据会禁止运动（fail-safe）**。
  j. **空闲释放控制权（C-08）**：armed 且已 claim 时，若连续
     `idle_release_sec`（默认 1.0s）没有非零的新 cmd（/cmd_vel_mux 为零、
     超时或无指令）→ 归还一次 `SwitchJoystick(1027,data:false)` 并停止周期性
     1027 重发（`_claimed=False`）；之后收到新的非零 cmd 且仍 armed/心跳新鲜/
     state+health 通过时，先重新 claim(True) 再允许 Move。stop/心跳超时/abort/
     state 或 health 故障仍立即 disarm（StopMove + 归还），不依赖 idle。

C-08 边界（软件侧只能做到这些）
--------------------------------
  软件可覆盖：正常退出、SIGINT/SIGTERM（经 main 的 finally 走 shutdown）、
  arm 心跳超时、cmd 超时/归零、空闲释放、`/search/abort`、state/health 锁存、
  max_runtime_sec。**SIGKILL、断电、主机崩溃、无线完全失联时机器人对最后
  一条指令的行为未知，必须依赖硬件急停/物理遥控器优先**；这些需真机现场验证。

查过的坑（来自前人 go2_patrol_ws 的实测经验）
-------------------------------------------
  * 遥控器碰一下就抢回控制权 -> 1027 要周期性重发
  * 原地转向有最小速度门限，低于 ~0.5 rad/s 底盘不动 -> min_turn_vyaw
  * 同一条 Move 持续发会被忽略 -> retrigger_interval

状态心跳（只读遥测，不改变任何门控/命令行为）
--------------------------------------------
  约 1 Hz 发布 `/go2/bridge/status`（std_msgs/String，JSON），由 status_payload()
  生成：online / armed / claimed / enable_motion / dry_run / state_code /
  state_ok / state_fault / health_ok / health_fault / estop / halted / reason。
  reason 为简短代码（idle / dry_run / armed / state_fault / health_fault /
  estop / halted / disabled），供 Web 端服务状态卡判断展示；心跳只读遥测，
  不触发任何运动请求，也不影响现有授权/状态/健康/急停门控。
"""

import json
import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Empty, String
from unitree_api.msg import Request
from unitree_go.msg import LowState, SportModeState

API_MOVE = 1008            # SportClient::Move(vx, vy, vyaw)
API_STOP_MOVE = 1003       # SportClient::StopMove()
API_SWITCH_JOYSTICK = 1027  # 遥控器 <-> SDK 控制权切换
API_STAND_UP = 1004        # SportClient::StandUp()
API_STAND_DOWN = 1005      # SportClient::StandDown()  趴下

AGILE_STATE_CODE = 100     # SportModeState.error_code: 100=Agile（可走可转）
ARM_MODES = ('nav', 'scan', 'servo')
DISARM_MODE = 'stop'
ABORT_TOPIC = '/search/abort'   # std_msgs/Empty：急停锁存
RESET_TOPIC = '/search/reset'   # std_msgs/Empty：清急停/状态故障锁存（不清 _halted）
STATUS_TOPIC = '/go2/bridge/status'   # std_msgs/String JSON：只读状态心跳（约 1 Hz）


def as_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on', 'y')


class Bridge(Node):

    def __init__(self):
        # C-04：不创建 set/get_parameters 参数服务；launch/yaml 的 parameter
        # overrides 仍在 declare_parameter 时生效（Foxy rclpy 支持该参数）。
        super().__init__('go2_bridge', start_parameter_services=False)

        # ---------------- 话题 ----------------
        self.cmd_topic = str(self.declare_parameter(
            'cmd_vel_topic', '/cmd_vel_mux').value)
        self.request_topic = str(self.declare_parameter(
            'sport_request_topic', '/api/sport/request').value)

        # ---------------- 安全闸 ----------------
        self.enable_motion = as_bool(self.declare_parameter('enable_motion', False).value)
        self.dry_run = as_bool(self.declare_parameter('dry_run', True).value)
        self.max_runtime_sec = float(self.declare_parameter('max_runtime_sec', 0.0).value)

        # ---------------- 限幅 ----------------
        self.max_vx = float(self.declare_parameter('max_vx', 0.30).value)
        self.max_vy = float(self.declare_parameter('max_vy', 0.0).value)   # 默认禁横移
        self.max_vyaw = float(self.declare_parameter('max_vyaw', 0.60).value)
        self.deadband = float(self.declare_parameter('deadband', 0.02).value)
        self.min_turn_vyaw = float(self.declare_parameter('min_turn_vyaw', 0.0).value)

        # ---------------- 时序 ----------------
        self.publish_rate = float(self.declare_parameter('publish_rate', 20.0).value)
        self.command_timeout = float(self.declare_parameter('command_timeout', 0.50).value)
        self.soft_start_sec = float(self.declare_parameter('soft_start_sec', 0.30).value)
        self.retrigger_interval = float(self.declare_parameter('retrigger_interval', 0.50).value)
        self.log_every_sec = float(self.declare_parameter('log_every_sec', 1.0).value)

        # ---------------- 夺权 ----------------
        self.claim_joystick = as_bool(self.declare_parameter('claim_joystick', True).value)
        self.claim_retry_sec = float(self.declare_parameter('claim_retry_sec', 3.0).value)
        # C-08：armed 且已夺权时，连续这么久没有非零新 cmd 就归还控制权。
        # <=0 表示禁用空闲释放（仅调试用；生产保持 1.0）。
        self.idle_release_sec = float(
            self.declare_parameter('idle_release_sec', 1.0).value)

        # ---------------- 运动授权（跨机心跳） ----------------
        # WSL 的 search_manager 每 0.2s 发布 /search/mode；只有 nav/scan/servo
        # 且心跳新鲜才 armed。stop/超时立即解除。
        self.arm_topic = str(self.declare_parameter('arm_topic', '/search/mode').value)
        self.arm_timeout_sec = float(
            self.declare_parameter('arm_timeout_sec', 1.5).value)

        # ---------------- 机器人状态校验 ----------------
        self.require_agile_state = as_bool(
            self.declare_parameter('require_agile_state', True).value)
        self.state_topic = str(
            self.declare_parameter('state_topic', '/sportmodestate').value)
        self.state_timeout_sec = float(
            self.declare_parameter('state_timeout_sec', 1.0).value)
        # search_manager 在 TRACKING 里发 stand_down 后立刻 _finish() 发 stop；
        # 两个话题到达顺序可能反过来，所以 stand_down 在解除后短窗口内仍放行。
        self.pose_grace_sec = float(
            self.declare_parameter('pose_grace_sec', 2.0).value)

        # ---------------- 健康门（H-07）----------------
        # 实测 Jetson 上 /lf/lowstate 与 /lowstate 均为 unitree_go/LowState
        # （2 个发布者）。字段语义已核对：bms_state.soc=电量百分比（uint8），
        # bms_state.bq_ntc[2]/mcu_ntc[2]=电池 NTC 温度（int8, °C），
        # motor_state[20].temperature=电机温度（int8, °C），
        # imu_state.rpy[3]=姿态（float32, 弧度），imu_state.quaternion[4]。
        # 默认取 /lf/lowstate（低频率状态，订阅者最多）；收不到即禁止运动。
        self.require_health_state = as_bool(
            self.declare_parameter('require_health_state', True).value)
        self.health_topic = str(
            self.declare_parameter('health_topic', '/lf/lowstate').value)
        self.health_timeout_sec = float(
            self.declare_parameter('health_timeout_sec', 2.0).value)
        self.battery_min_soc = float(
            self.declare_parameter('battery_min_soc', 20.0).value)
        self.battery_max_temp_c = float(
            self.declare_parameter('battery_max_temp_c', 55.0).value)
        self.motor_max_temp_c = float(
            self.declare_parameter('motor_max_temp_c', 75.0).value)
        self.fall_pitch_deg = float(
            self.declare_parameter('fall_pitch_deg', 45.0).value)
        self.fall_roll_deg = float(
            self.declare_parameter('fall_roll_deg', 45.0).value)
        self.fall_confirm_sec = float(
            self.declare_parameter('fall_confirm_sec', 0.5).value)

        self._validate()

        # 当前输出（软启动后的实际值）与目标
        self._out = [0.0, 0.0, 0.0]
        self._target = (0.0, 0.0, 0.0)
        self._last_cmd_t = None
        self._stop_sent = True
        self._last_sent = None
        self._last_sent_t = 0.0
        self._halted = False
        self._t0 = time.monotonic()
        self._last_log_t = 0.0
        self._stop_count = 0
        self._last_lock_log_t = 0.0
        self._last_active_cmd_t = None   # 最近一次非零新 cmd 的时间（C-08）
        self._last_idle_log_t = 0.0

        # 授权/状态机内部状态：初始 disarmed（启动不夺权）
        self._estop_latched = False    # /search/abort 锁存，仅 /search/reset 清除
        self._state_fault = False      # 状态门失败锁存，仅 /search/reset 清除
        self._health_fault = False     # 健康门失败锁存，仅 /search/reset 清除
        self._armed = False
        self._arm_last_t = None
        self._last_disarm_t = None
        self._claimed = False
        self._claim_timer = None
        self._last_arm_unknown_log_t = 0.0
        self._state_code = None
        self._state_t = None
        self._last_state_log_t = 0.0
        # 健康数据（H-07）：最近一次解析结果
        self._health_t = None
        self._health_soc = None
        self._health_bat_temp = None
        self._health_motor_temp = None
        self._health_roll_deg = None
        self._health_pitch_deg = None
        self._health_problem = ''      # 字段无效/姿态不可用等原因
        self._fall_since = None        # 倾倒开始时间（持续 fall_confirm_sec 才判定）
        self._last_health_log_t = 0.0

        self._pub = self.create_publisher(Request, self.request_topic, 10)
        # 只读状态心跳（供 Web 服务状态卡显示；不参与任何门控/命令路径）
        self.status_pub = self.create_publisher(String, STATUS_TOPIC, 10)
        self.create_subscription(Twist, self.cmd_topic, self._on_cmd, 10)
        self.create_subscription(String, '/go2/pose', self._on_pose, 10)
        self.create_subscription(String, self.arm_topic, self._on_arm, 10)
        self.create_subscription(Empty, ABORT_TOPIC, self._on_abort, 10)
        self.create_subscription(Empty, RESET_TOPIC, self._on_reset, 10)
        self.create_subscription(
            SportModeState, self.state_topic, self._on_state, 10)
        self.create_subscription(
            LowState, self.health_topic, self._on_health, 10)
        self.create_timer(1.0 / self.publish_rate, self._tick)
        # 状态心跳 1 Hz：只读，不改变 _tick 的授权/门控逻辑
        self._last_status_err_log_t = 0.0
        self.create_timer(1.0, self._publish_status)

        self.get_logger().warning(
            'go2_bridge 启动：enable_motion=%s dry_run=%s  armed=false'
            % (self.enable_motion, self.dry_run))
        self.get_logger().info(
            '运动授权：初始 disarmed；%s 收到 %s 且 %.1fs 内续期才 armed，'
            '%s/超时立即 disarmed（发 StopMove + 归还控制权）'
            % (self.arm_topic, '/'.join(ARM_MODES), self.arm_timeout_sec,
               DISARM_MODE))
        self.get_logger().info(
            '状态校验：require_agile_state=%s（%s 最近 %.1fs 内 error_code==%d '
            '才允许 arm/Move；未通过进入状态故障锁存，需 %s 复位）'
            % (self.require_agile_state, self.state_topic,
               self.state_timeout_sec, AGILE_STATE_CODE, RESET_TOPIC))
        self.get_logger().info(
            '急停/复位：订阅 %s（急停锁存并立即 disarm）与 %s（清急停/状态/健康故障锁存，'
            '不自动 arm、不清 _halted）' % (ABORT_TOPIC, RESET_TOPIC))
        self.get_logger().info(
            '健康门：require_health_state=%s（%s 最近 %.1fs 内有效数据；'
            'SOC>=%.1f%%；BMS 温度<=%.1f°C；电机温度<=%.1f°C；'
            '倾倒 |roll|>=%.1f°/|pitch|>=%.1f° 持续 %.2fs；'
            '不满足/缺失/超时 → 立即 disarm 并锁存 _health_fault，需 %s 复位）'
            % (self.require_health_state, self.health_topic,
               self.health_timeout_sec, self.battery_min_soc,
               self.battery_max_temp_c, self.motor_max_temp_c,
               self.fall_roll_deg, self.fall_pitch_deg,
               self.fall_confirm_sec, RESET_TOPIC))
        if not self.require_health_state:
            self.get_logger().warning(
                'require_health_state=false —— 已跳过健康门（SOC/温度/倾倒/数据新鲜度'
                '均不检查，仅限现场临时调试；运动安全不受保护）')
        else:
            self.get_logger().warning(
                '健康门已启用：启动后若收不到 %s 的有效健康数据，将禁止 arm/Move'
                '（fail-safe）' % self.health_topic)
        self.get_logger().info(
            '空闲释放（C-08）：idle_release_sec=%.1fs（armed 且已夺权时连续无非零 cmd '
            '→ 归还一次 SwitchJoystick(1027,data:false) 并停止周期重发；'
            '新非零 cmd 到达再 claim）' % self.idle_release_sec)
        self.get_logger().info(
            '订阅 %s -> %s  限幅 vx<=%.2f vy<=%.2f wz<=%.2f  超时 %.0f ms'
            % (self.cmd_topic, self.request_topic, self.max_vx, self.max_vy,
               self.max_vyaw, self.command_timeout * 1000.0))

        if not self.enable_motion:
            self.get_logger().warning(
                'enable_motion=false —— 本节点不会下发任何运动指令')
        elif self.dry_run:
            self.get_logger().warning(
                'dry_run=true —— 只打印将要下发的指令，不会真的发出去')

    # ---------------------------------------------------------------- 校验
    def _validate(self):
        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate 必须 > 0')
        if self.command_timeout <= 0.0:
            raise ValueError('command_timeout 必须 > 0')
        if self.max_vx < 0.0 or self.max_vy < 0.0 or self.max_vyaw < 0.0:
            raise ValueError('限幅不能为负')
        if self.min_turn_vyaw > self.max_vyaw:
            raise ValueError('min_turn_vyaw 不能大于 max_vyaw')
        if self.arm_timeout_sec <= 0.0:
            raise ValueError('arm_timeout_sec 必须 > 0')
        if self.state_timeout_sec <= 0.0:
            raise ValueError('state_timeout_sec 必须 > 0')
        if self.pose_grace_sec < 0.0:
            raise ValueError('pose_grace_sec 不能为负')
        if self.idle_release_sec < 0.0:
            raise ValueError('idle_release_sec 不能为负')
        if self.health_timeout_sec <= 0.0:
            raise ValueError('health_timeout_sec 必须 > 0')
        if self.fall_confirm_sec < 0.0:
            raise ValueError('fall_confirm_sec 不能为负')
        if (self.battery_min_soc < 0.0 or self.battery_min_soc > 100.0):
            raise ValueError('battery_min_soc 必须在 0..100')
        if (self.battery_max_temp_c <= 0.0 or self.motor_max_temp_c <= 0.0):
            raise ValueError('温度上限必须 > 0')
        if self.fall_pitch_deg <= 0.0 or self.fall_roll_deg <= 0.0:
            raise ValueError('倾倒姿态阈值必须 > 0')
        if not self.arm_topic or not self.state_topic:
            raise ValueError('arm_topic / state_topic 不能为空')
        if not self.health_topic:
            raise ValueError('health_topic 不能为空')

    # ---------------------------------------------------------------- 授权
    def _locked_warn(self, now, text):
        """锁存期间的心跳/指令忽略日志：按 log_every_sec 节流，避免 5Hz 刷屏。"""
        if (self.log_every_sec > 0.0
                and (now - self._last_lock_log_t) >= self.log_every_sec):
            self._last_lock_log_t = now
            self.get_logger().warning(text)

    def _on_arm(self, msg):
        """运动授权心跳（std_msgs/String）：nav/scan/servo=授权，stop=解除。

        未知值完全忽略：不改变 armed，也不刷新心跳时间。
        _halted / 急停锁存 / 状态故障锁存 / 健康故障锁存期间一律忽略且不
        刷新 _arm_last_t。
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
        if self._state_fault:
            self._locked_warn(
                now, '状态故障锁存中（需 %s），忽略授权消息且不刷新心跳: %r'
                % (RESET_TOPIC, mode))
            return
        if self._health_fault:
            self._locked_warn(
                now, '健康故障锁存中（需 %s），忽略授权消息且不刷新心跳: %r'
                % (RESET_TOPIC, mode))
            return
        if mode in ARM_MODES:
            if self._armed:
                # 续期心跳时也先过 state+health 门：已失效则立即 disarm + 对应锁存。
                allowed, kind, why = self._motion_allowed(now)
                if not allowed:
                    self._latch_motion_fault(kind, why, now)
                    return
            self._arm_last_t = now
            if not self._armed:
                self._enter_armed(now)
            return
        if mode == DISARM_MODE:
            self._arm_last_t = None
            if self._armed:
                self._disarm('收到 %s' % DISARM_MODE, now)
            return
        if (self.log_every_sec > 0.0
                and (now - self._last_arm_unknown_log_t) >= self.log_every_sec):
            self._last_arm_unknown_log_t = now
            self.get_logger().warning(
                '忽略未知授权模式: %r（不改变 armed/不刷新心跳）'
                % getattr(msg, 'data', None))

    def _latch_motion_fault(self, kind, why, now):
        """按门类别设置锁存并立即 disarm（state -> _state_fault；health -> _health_fault）。"""
        if kind == 'health':
            self._health_fault = True
            reason = '机器人健康不允许运动: %s' % why
        else:
            self._state_fault = True
            reason = '机器人状态不允许运动: %s' % why
        self._disarm(reason, now)

    def _enter_armed(self, now):
        """先通过 state 门、再通过 health 门才 arm/claim；未通过进入对应故障锁存。"""
        if (self._halted or self._estop_latched
                or self._state_fault or self._health_fault):
            self._arm_last_t = None
            return
        allowed, why = self._state_allows_motion(now)
        if not allowed:
            # 关键：未通过 state 门时绝不 armed、绝不 claim、绝不发 Move。
            self._armed = False
            self._arm_last_t = None
            self._state_fault = True
            self._reset_motion_state()
            self.get_logger().error(
                'state_code 非 Agile/缺失或状态超时（%s）→ 状态故障锁存：'
                '不 arm、不 claim、不发 Move；需 %s 复位'
                % (why, RESET_TOPIC))
            return
        allowed, why = self._health_allows(now)
        if not allowed:
            # 健康门与 state 门同级：不 arm、不 claim、不发 Move，独立锁存。
            self._armed = False
            self._arm_last_t = None
            self._health_fault = True
            self._reset_motion_state()
            self.get_logger().error(
                '健康门未通过（%s）→ 健康故障锁存：不 arm、不 claim、不发 Move；'
                '需 %s 复位' % (why, RESET_TOPIC))
            return
        self._armed = True
        self._reset_motion_state()
        self._last_active_cmd_t = now   # C-08：空闲计时从 arm 时刻起算
        if self.enable_motion and self.claim_joystick:
            self._claim(True)
            self._claimed = True
            if self.claim_retry_sec > 0.0:
                self._ensure_claim_timer()
        self.get_logger().warning(
            'armed（%s 授权心跳新鲜，%s 状态门与 %s 健康门通过）—— 允许运动；'
            '先夺权再允许 Move'
            % (self.arm_topic, self.state_topic, self.health_topic))

    # ---------------------------------------------------------------- 急停/复位
    def _on_abort(self, _msg=None):
        """急停请求（std_msgs/Empty）：锁存到显式 /search/reset。

        即使当前 disarmed 也锁存；若已 armed 立即 disarm（一次 StopMove +
        一次归还）。不改变 _halted。
        """
        now = time.monotonic()
        was_armed = self._armed
        self._estop_latched = True
        self._arm_last_t = None
        if was_armed:
            self._disarm('急停 %s' % ABORT_TOPIC, now)
        else:
            self._reset_motion_state()
        self.get_logger().error(
            '收到急停 %s：已锁存（需 %s 显式复位）；armed=%s'
            % (ABORT_TOPIC, RESET_TOPIC, was_armed))

    def _on_reset(self, _msg=None):
        """显式复位：清急停/状态/健康故障锁存；不自动 arm、不清 _halted。"""
        now = time.monotonic()
        was_locked = (self._estop_latched or self._state_fault
                      or self._health_fault)
        self._estop_latched = False
        self._state_fault = False
        self._health_fault = False
        if self._halted:
            self._arm_last_t = None
            self.get_logger().warning(
                '收到 %s：急停/状态/健康故障锁存已清除，但 _halted 锁死'
                '（需重启节点）仍生效，不 arm/不发 Move' % RESET_TOPIC)
            return
        if was_locked:
            if self._armed:
                self._disarm('急停/状态/健康故障复位', now)
            self._arm_last_t = None
            self._reset_motion_state()
            self.get_logger().warning(
                '收到 %s：急停/状态/健康故障锁存已清除 —— 不自动 arm，'
                '等待新的新鲜 %s 心跳（不自动产生 Move）'
                % (RESET_TOPIC, self.arm_topic))
        else:
            self.get_logger().info(
                '收到 %s：当前无急停/状态/健康故障锁存（不改变 armed）'
                % RESET_TOPIC)

    def _ensure_claim_timer(self):
        if self._claim_timer is None:
            self._claim_timer = self.create_timer(
                self.claim_retry_sec, self._claim_tick)
            self.get_logger().warning(
                'SwitchJoystick(1027) 持权中，每 %.1fs 重发（遥控器一碰就会抢回）'
                % self.claim_retry_sec)

    def _check_arm_timeout(self, now):
        if not self._armed:
            return
        if (self._arm_last_t is None
                or (now - self._arm_last_t) > self.arm_timeout_sec):
            self._disarm(
                '授权心跳超时（> %.2fs）' % self.arm_timeout_sec, now)

    def _disarm(self, reason, now):
        """armed -> disarmed：一次 StopMove + 一次归还，之后不再 claim。"""
        self._armed = False
        self._arm_last_t = None
        self._last_disarm_t = now
        if self.enable_motion:
            self._stop('授权解除：%s' % reason)
            if self._claimed:
                self._claim(False)
                self._claimed = False
        else:
            self._claimed = False
        self._reset_motion_state()
        self.get_logger().warning(
            'disarmed（%s）—— 停车并归还控制权，等待 %s 重新授权'
            % (reason, self.arm_topic))

    def _reset_motion_state(self):
        self._out = [0.0, 0.0, 0.0]
        self._target = (0.0, 0.0, 0.0)
        self._last_cmd_t = None
        self._last_sent = None
        self._last_sent_t = 0.0
        self._stop_sent = True
        self._last_active_cmd_t = None

    # ---------------------------------------------------------------- 姿态
    def _pose_authorized(self, now, command):
        """姿态指令授权：普通情况要求 armed 且心跳新鲜。

        例外（安全且不破坏 search_manager 顺序）：stand_down 在 armed->disarmed
        后的 pose_grace_sec 窗口内仍放行（search_manager 在 TRACKING 里发
        stand_down 后立刻 _finish() 发 stop，两个话题到达顺序不确定）。
        stand_up 不做该例外。
        """
        armed_fresh = (
            self._armed and self._arm_last_t is not None
            and (now - self._arm_last_t) <= self.arm_timeout_sec)
        if armed_fresh:
            return True
        if (command == 'stand_down' and self.pose_grace_sec > 0.0
                and self._last_disarm_t is not None
                and (now - self._last_disarm_t) <= self.pose_grace_sec):
            return True
        return False

    def _on_pose(self, msg):
        """姿态指令（String）：stand_down=1005 / stand_up=1004。

        必须同时满足 enable_motion、未 halted、未急停锁存、无状态/健康故障、
        已授权（stand_down 保留 disarm 后 pose_grace_sec 宽限）且通过 state 门
        与 health 门（包括 grace 窗口内也要过两道门），否则只告警忽略、不发
        姿态请求。
        """
        if not self.enable_motion or self._halted:
            self.get_logger().warning('收到姿态指令但未使能/已锁死，忽略')
            return
        if self._estop_latched or self._state_fault or self._health_fault:
            self.get_logger().warning(
                '收到姿态指令但急停/状态/健康故障锁存中（需 %s），忽略: %r'
                % (RESET_TOPIC, getattr(msg, 'data', None)))
            return
        p = str(getattr(msg, 'data', '') or '').strip().lower()
        now = time.monotonic()
        if p not in ('stand_up', 'stand_down'):
            self.get_logger().warning('未知姿态指令: %r' % getattr(msg, 'data', None))
            return
        if not self._pose_authorized(now, p):
            self.get_logger().warning(
                '收到姿态指令但未授权（需 armed 且心跳新鲜；'
                'stand_down 另有解除后 %.1fs 宽限），忽略: %r'
                % (self.pose_grace_sec, getattr(msg, 'data', None)))
            return
        allowed, why = self._state_allows_motion(now)
        if not allowed:
            self.get_logger().warning(
                '收到姿态指令但 state 门未通过（%s），忽略: %r'
                % (why, getattr(msg, 'data', None)))
            return
        allowed, why = self._health_allows(now)
        if not allowed:
            self.get_logger().warning(
                '收到姿态指令但 health 门未通过（%s），忽略: %r'
                % (why, getattr(msg, 'data', None)))
            return
        if p == 'stand_down':
            self._stop('趴下前置')
            if self.dry_run:
                self.get_logger().info('[DRY] StandDown(1005)')
                return
            self._pub.publish(self._request(API_STAND_DOWN, '{}'))
            self.get_logger().warning('StandDown(1005) sent')
        elif p == 'stand_up':
            self._stop('起立前置')
            if self.dry_run:
                self.get_logger().info('[DRY] StandUp(1004)')
                return
            self._pub.publish(self._request(API_STAND_UP, '{}'))
            self.get_logger().warning('StandUp(1004) sent')
        else:
            self.get_logger().warning('未知姿态指令: %r' % msg.data)

    # ---------------------------------------------------------------- 状态
    def _on_state(self, msg):
        """机器人状态：记录 error_code 与时间戳（用于 Agile 校验）。"""
        now = time.monotonic()
        try:
            code = int(msg.error_code)
        except (AttributeError, TypeError, ValueError):
            self.get_logger().error('收到无法解析的 SportModeState，忽略')
            return
        if code != self._state_code:
            self.get_logger().info(
                '机器人状态 state_code=%d（%s）'
                % (code, 'Agile' if code == AGILE_STATE_CODE else '非 Agile'))
        self._state_code = code
        self._state_t = now
        # armed 期间收到非 Agile 状态：立即 disarm 并锁存状态故障。
        if (self._armed and self.require_agile_state
                and code != AGILE_STATE_CODE):
            self._state_fault = True
            self._disarm(
                '机器人状态不允许运动: state_code=%d != %d（需 Agile）'
                % (code, AGILE_STATE_CODE), now)

    def _state_allows_motion(self, now):
        """返回 (是否允许 Move, 原因)。状态缺失/过期/非 100 一律拒绝。"""
        if not self.require_agile_state:
            return True, ''
        if self._state_t is None:
            return False, '尚未收到 %s' % self.state_topic
        age = now - self._state_t
        if age > self.state_timeout_sec:
            return False, '%s 状态超时 %.2fs（> %.2fs）' % (
                self.state_topic, age, self.state_timeout_sec)
        if self._state_code != AGILE_STATE_CODE:
            return False, 'state_code=%s != %d（需 Agile）' % (
                self._state_code, AGILE_STATE_CODE)
        return True, ''

    def _state_warn(self, now, reason):
        if (self.log_every_sec > 0.0
                and (now - self._last_state_log_t) >= self.log_every_sec):
            self._last_state_log_t = now
            self.get_logger().warning('禁止 Move：%s' % reason)

    # ---------------------------------------------------------------- 健康（H-07）
    @staticmethod
    def _imu_rpy_deg(imu):
        """从 imu_state 取 (roll_deg, pitch_deg)。

        优先 `imu_state.rpy`（实测单位弧度），不可用时用 `imu_state.quaternion`
        （x,y,z,w 顺序的 unitree_go 四元数，w=quaternion[0]）换算 roll/pitch。
        两者都无法给出有限值 → (None, None) → 健康门按无数据 fail-safe 拒绝。
        """
        if imu is None:
            return None, None
        rpy = getattr(imu, 'rpy', None)
        if rpy is not None:
            try:
                if len(rpy) >= 2:
                    roll = float(rpy[0])
                    pitch = float(rpy[1])
                    if math.isfinite(roll) and math.isfinite(pitch):
                        return math.degrees(roll), math.degrees(pitch)
            except (TypeError, ValueError):
                pass
        quat = getattr(imu, 'quaternion', None)
        if quat is not None:
            try:
                if len(quat) >= 4:
                    w, x, y, z = (float(quat[i]) for i in range(4))
                    if all(math.isfinite(v) for v in (w, x, y, z)):
                        norm = math.sqrt(w * w + x * x + y * y + z * z)
                        if norm > 1e-6:
                            w, x, y, z = w / norm, x / norm, y / norm, z / norm
                            roll = math.atan2(
                                2.0 * (w * x + y * z),
                                1.0 - 2.0 * (x * x + y * y))
                            pitch = math.asin(max(-1.0, min(
                                1.0, 2.0 * (w * y - z * x))))
                            return math.degrees(roll), math.degrees(pitch)
            except (TypeError, ValueError):
                pass
        return None, None

    def _on_health(self, msg):
        """LowState 健康数据：解析 SOC/温度/姿态并即时评估健康门。"""
        now = time.monotonic()
        first = self._health_t is None
        problem = ''
        soc = None
        btemp = None
        mtemp = None
        roll_deg = None
        pitch_deg = None
        try:
            bms = getattr(msg, 'bms_state', None)
            if bms is None:
                problem = '缺少 bms_state'
            else:
                soc = float(bms.soc)
                # 注意：真实 unitree_go 消息字段是 numpy 数组，不能写 `arr or []`
                # （多元素数组求真值会抛 ValueError -> 健康数据被误判无效）。
                bq_raw = getattr(bms, 'bq_ntc', None)
                mcu_raw = getattr(bms, 'mcu_ntc', None)
                bq = list(bq_raw) if bq_raw is not None else []
                mcu = list(mcu_raw) if mcu_raw is not None else []
                temps = [float(v) for v in bq] + [float(v) for v in mcu]
                if temps:
                    btemp = max(temps)
                else:
                    problem = problem or '缺少 BMS 温度字段'
            motors = getattr(msg, 'motor_state', None)
            if motors is None:
                problem = problem or '缺少 motor_state'
                mtemp = None
            else:
                motors = list(motors)
                mtemps = [float(m.temperature) for m in motors
                          if hasattr(m, 'temperature')]
                if mtemps:
                    mtemp = max(mtemps)
                else:
                    problem = problem or '缺少电机温度字段'
            roll_deg, pitch_deg = self._imu_rpy_deg(
                getattr(msg, 'imu_state', None))
            if roll_deg is None or pitch_deg is None:
                problem = problem or '无法取得可靠 IMU 姿态'
            for value in (soc, btemp, mtemp):
                if value is not None and not math.isfinite(value):
                    problem = problem or '健康数值非有限值'
        except (AttributeError, TypeError, ValueError, IndexError) as exc:
            problem = '健康字段解析失败: %s' % exc
            soc = btemp = mtemp = None
            roll_deg = pitch_deg = None
        self._health_t = now
        self._health_soc = soc
        self._health_bat_temp = btemp
        self._health_motor_temp = mtemp
        self._health_roll_deg = roll_deg
        self._health_pitch_deg = pitch_deg
        self._health_problem = problem
        # 倾倒确认：只有姿态超阈值才启动计时，恢复（回阈值内）立即清除。
        tilted = (
            roll_deg is not None and pitch_deg is not None
            and (abs(roll_deg) >= self.fall_roll_deg
                 or abs(pitch_deg) >= self.fall_pitch_deg))
        if tilted:
            if self._fall_since is None:
                self._fall_since = now
        else:
            self._fall_since = None
        if first and not problem:
            self.get_logger().info(
                '健康数据已收到（%s）：soc=%.0f%% BMS温度=%.0f°C 电机最高=%.0f°C '
                'roll=%.1f° pitch=%.1f°'
                % (self.health_topic, soc, btemp, mtemp, roll_deg, pitch_deg))
        elif problem and (self.log_every_sec > 0.0
                          and (now - self._last_health_log_t)
                          >= self.log_every_sec):
            self._last_health_log_t = now
            self.get_logger().warning('健康数据无效（%s）' % problem)
        if not self.require_health_state:
            return
        # armed 期间健康不满足：立即 disarm 并锁存健康故障（不等待 tick）。
        if self._armed:
            allowed, why = self._health_allows(now)
            if not allowed:
                self._health_fault = True
                self._disarm('机器人健康不允许运动: %s' % why, now)

    def _health_allows(self, now):
        """返回 (是否允许运动, 原因)。数据缺失/超时/字段无效/超阈值一律拒绝。"""
        if not self.require_health_state:
            return True, ''
        if self._health_t is None:
            return False, '尚未收到 %s' % self.health_topic
        age = now - self._health_t
        if age > self.health_timeout_sec:
            return False, '%s 健康数据超时 %.2fs（> %.2fs）' % (
                self.health_topic, age, self.health_timeout_sec)
        if self._health_problem:
            return False, self._health_problem
        if (self._health_soc is None
                or self._health_soc < self.battery_min_soc):
            return False, '电量 %s%% < %.1f%%' % (
                self._health_soc, self.battery_min_soc)
        if (self._health_bat_temp is None
                or self._health_bat_temp > self.battery_max_temp_c):
            return False, '电池温度 %s°C > %.1f°C' % (
                self._health_bat_temp, self.battery_max_temp_c)
        if (self._health_motor_temp is None
                or self._health_motor_temp > self.motor_max_temp_c):
            return False, '电机温度 %s°C > %.1f°C' % (
                self._health_motor_temp, self.motor_max_temp_c)
        if self._health_roll_deg is None or self._health_pitch_deg is None:
            return False, '无法取得可靠 IMU 姿态'
        tilted = (
            abs(self._health_roll_deg) >= self.fall_roll_deg
            or abs(self._health_pitch_deg) >= self.fall_pitch_deg)
        if tilted and self._fall_since is not None:
            held = now - self._fall_since
            if held >= self.fall_confirm_sec:
                return False, (
                    '疑似倾倒 roll=%.1f° pitch=%.1f° 持续 %.2fs'
                    '（阈值 %.1f°/%.1f°）'
                    % (self._health_roll_deg, self._health_pitch_deg, held,
                       self.fall_roll_deg, self.fall_pitch_deg))
        return True, ''

    def _motion_allowed(self, now):
        """state 门 + health 门统一组合：返回 (allowed, kind, why)。"""
        allowed, why = self._state_allows_motion(now)
        if not allowed:
            return False, 'state', why
        allowed, why = self._health_allows(now)
        if not allowed:
            return False, 'health', why
        return True, '', ''

    # ---------------------------------------------------------------- 状态心跳
    def _status_reason(self):
        """当前为何（不）能动：短代码，按安全优先级返回。只读。"""
        if not self.enable_motion:
            return 'disabled'
        if self._halted:
            return 'halted'
        if self._estop_latched:
            return 'estop'
        if self._state_fault:
            return 'state_fault'
        if self._health_fault:
            return 'health_fault'
        if self.dry_run:
            return 'dry_run'
        if self._armed:
            return 'armed'
        return 'idle'

    def status_payload(self, now=None):
        """只读状态快照（/go2/bridge/status 的 JSON 内容）。

        只读取当前内部状态与门控判定，不修改 armed/锁存/缓存，也不下发任何请求。
        state_ok / health_ok 为「此刻门控是否通过」（与门控开关 require_* 一致）；
        state_fault / health_fault / estop / halted 为锁存标志。
        """
        if now is None:
            now = time.monotonic()
        state_ok, _ = self._state_allows_motion(now)
        health_ok, _ = self._health_allows(now)
        code = self._state_code
        if isinstance(code, bool) or not isinstance(code, int):
            try:
                code = int(code) if code is not None else None
            except (TypeError, ValueError):
                code = None
        return {
            'online': True,
            'armed': bool(self._armed),
            'claimed': bool(self._claimed),
            'enable_motion': bool(self.enable_motion),
            'dry_run': bool(self.dry_run),
            'state_code': code,
            'state_ok': bool(state_ok),
            'state_fault': bool(self._state_fault),
            'health_ok': bool(health_ok),
            'health_fault': bool(self._health_fault),
            'estop': bool(self._estop_latched),
            'halted': bool(self._halted),
            'reason': self._status_reason(),
        }

    def _publish_status(self):
        """约 1 Hz 发布只读状态心跳；任何异常都不影响门控/运动路径。"""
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

    # ---------------------------------------------------------------- 输入
    def _on_cmd(self, msg):
        # 未授权/未使能/锁死/急停/状态/健康故障时忽略全部指令（包括零），不缓存：
        # 避免重新授权后把上次残留指令当新指令发出去。
        if (not self._armed or self._halted or not self.enable_motion
                or self._estop_latched or self._state_fault
                or self._health_fault):
            return
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(v) for v in values):
            self.get_logger().error('收到 NaN/Inf，当作停止处理')
            values = (0.0, 0.0, 0.0)

        vx = self._clamp_deadband(float(values[0]), self.max_vx)
        vy = self._clamp_deadband(float(values[1]), self.max_vy)
        wz = self._clamp_deadband(float(values[2]), self.max_vyaw)

        # 原地转向：低于门限底盘不动，抬到门限（读前人实测经验）
        if self.min_turn_vyaw > 0.0 and vx == 0.0 and vy == 0.0 and wz != 0.0:
            if abs(wz) < self.min_turn_vyaw:
                wz = math.copysign(self.min_turn_vyaw, wz)

        now = time.monotonic()
        self._target = (vx, vy, wz)
        self._last_cmd_t = now
        # C-08：只有非零新 cmd 才刷新空闲释放计时；零指令不算“活动”。
        if (vx, vy, wz) != (0.0, 0.0, 0.0):
            self._last_active_cmd_t = now

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, value))

    def _clamp_deadband(self, value, limit):
        value = self._clamp(value, limit)
        return 0.0 if abs(value) < self.deadband else value

    # ---------------------------------------------------------------- 主循环
    def _tick(self):
        now = time.monotonic()

        if not self.enable_motion:
            # 未使能时仍维护授权状态（不发任何请求），方便日志/诊断
            self._check_arm_timeout(now)
            return
        if self._halted:
            return
        if self._estop_latched or self._state_fault or self._health_fault:
            # 锁存期间不输出（不 Move、不 claim、不补 StopMove）
            return

        if self.max_runtime_sec > 0.0 and (now - self._t0) > self.max_runtime_sec:
            self._halt('到达 max_runtime_sec=%.1fs 上限' % self.max_runtime_sec)
            return

        # armed 期间 state/health 失效：立即 disarm 并锁存对应故障，恢复后不会
        # 自动重新 arm/Move，必须 /search/reset + 新的 arm 心跳。
        if self._armed:
            allowed, kind, why = self._motion_allowed(now)
            if not allowed:
                self._latch_motion_fault(kind, why, now)
                return

        self._check_arm_timeout(now)
        if not self._armed:
            return

        # C-08 空闲释放：armed 且已夺权，连续 idle_release_sec 没有非零新 cmd
        # （/cmd_vel_mux 为零/超时/无指令）→ 归还一次控制权并停周期 1027 重发。
        if (self._claimed and self.claim_joystick
                and self.idle_release_sec > 0.0
                and self._last_active_cmd_t is not None
                and (now - self._last_active_cmd_t) >= self.idle_release_sec):
            self._claim(False)
            self._claimed = False
            if not self._stop_sent:
                self._stop('空闲释放')
            self._reset_motion_state()
            if (self.log_every_sec > 0.0
                    and (now - self._last_idle_log_t) >= self.log_every_sec):
                self._last_idle_log_t = now
                self.get_logger().warning(
                    '空闲释放：连续 %.1fs 无非零 cmd → 已归还 SwitchJoystick(1027,'
                    'data:false)，停止周期重发（仍 armed；新的非零 cmd 到达且 '
                    'state+health 通过时重新 claim 再 Move）'
                    % self.idle_release_sec)
            return

        fresh = (self._last_cmd_t is not None
                 and (now - self._last_cmd_t) <= self.command_timeout)
        target = self._target if fresh else (0.0, 0.0, 0.0)

        if not fresh or target == (0.0, 0.0, 0.0):
            if not self._stop_sent:
                self._stop('指令超时或为零')
                self._stop_sent = True
                self._last_sent = None
                self._out = [0.0, 0.0, 0.0]
            return

        # C-08 重新夺权：空闲释放后收到新的非零 cmd（仍 armed、心跳新鲜、
        # state+health 已在上方通过）→ 先 claim(True) 再允许 Move。
        if not self._claimed and self.claim_joystick:
            self._claim(True)
            self._claimed = True
            self.get_logger().warning(
                '空闲后重新夺权（SwitchJoystick(1027,data:true)）—— 允许新的 Move')

        # 软启动：一阶趋近，时间常数 soft_start_sec
        dt = 1.0 / self.publish_rate
        if self.soft_start_sec > 0.0:
            alpha = min(1.0, dt / self.soft_start_sec)
        else:
            alpha = 1.0
        for i in range(3):
            self._out[i] += (target[i] - self._out[i]) * alpha

        cmd = (round(self._out[0], 3), round(self._out[1], 3), round(self._out[2], 3))

        # 底盘会忽略长期不变的 Move，所以周期性重发
        changed = cmd != self._last_sent
        overdue = (now - self._last_sent_t) >= self.retrigger_interval
        if changed or overdue:
            self._move(*cmd)
            self._last_sent = cmd
            self._last_sent_t = now
            self._stop_sent = False

        if self.log_every_sec > 0.0 and (now - self._last_log_t) >= self.log_every_sec:
            self._last_log_t = now
            self.get_logger().info(
                'cmd vx=%+.3f vy=%+.3f wz=%+.3f' % cmd)

    def _halt(self, reason):
        if self._halted:
            return
        self._halted = True
        self._stop('硬停止：%s' % reason)
        if self.enable_motion and self._claimed:
            self._claim(False)
            self._claimed = False
        self._armed = False
        self._arm_last_t = None
        self._reset_motion_state()
        self.get_logger().error('已锁死，需重启节点：%s' % reason)

    # ---------------------------------------------------------------- 下发
    def _request(self, api_id, parameter):
        req = Request()
        req.header.identity.id = 0
        req.header.identity.api_id = api_id
        req.parameter = parameter
        return req

    def _move(self, vx, vy, wz):
        if not self.enable_motion:
            return
        payload = json.dumps({'x': vx, 'y': vy, 'z': wz}, separators=(',', ':'))
        if self.dry_run:
            self.get_logger().info('[DRY] Move(1008) %s' % payload)
            return
        self._pub.publish(self._request(API_MOVE, payload))

    def _stop(self, reason=''):
        if not self.enable_motion:
            return
        self._stop_count += 1
        if self.dry_run:
            self.get_logger().warning('[DRY] StopMove(1003)  (%s)' % reason)
            return
        self._pub.publish(self._request(API_STOP_MOVE, '{}'))
        self.get_logger().warning('StopMove(1003) sent  (%s)' % reason)

    def _claim(self, take):
        if not self.enable_motion:
            return
        payload = json.dumps({'data': bool(take)}, separators=(',', ':'))
        if self.dry_run:
            self.get_logger().warning('[DRY] SwitchJoystick(1027) %s' % payload)
            return
        self._pub.publish(self._request(API_SWITCH_JOYSTICK, payload))
        self.get_logger().warning(
            'SwitchJoystick(1027) data=%s 已发送（%s）'
            % (str(bool(take)).lower(), '夺权' if take else '归还'))

    def _claim_tick(self):
        now = time.monotonic()
        if (self._halted or self._estop_latched or self._state_fault
                or self._health_fault):
            return
        self._check_arm_timeout(now)
        if not self._armed:
            return
        if not self.enable_motion or not self.claim_joystick:
            return
        # C-08：空闲释放后（_claimed=False）必须停止周期性 1027 重发，
        # 等新的非零 cmd 在 _tick 里重新 claim(True)。
        if not self._claimed:
            return
        # 只有 armed 且心跳新鲜、state+health 门通过才重发夺权；否则按失效处理。
        allowed, kind, why = self._motion_allowed(now)
        if not allowed:
            self._latch_motion_fault(kind, why, now)
            return
        try:
            self._claim(True)
        except Exception as exc:                     # noqa: BLE001
            self.get_logger().error('SwitchJoystick 重发失败: %s' % exc)

    # ---------------------------------------------------------------- 收尾
    def shutdown(self):
        try:
            if self.enable_motion:
                for _ in range(3):
                    self._stop('节点退出')
                    try:
                        time.sleep(0.03)
                    except KeyboardInterrupt:
                        # 退出时再收到 Ctrl+C 也要继续走完归还控制权
                        break
                if self._claimed and self.claim_joystick:
                    self._claim(False)
                    self._claimed = False
            self._armed = False
            self._arm_last_t = None
        except Exception:                            # noqa: BLE001
            pass


def main(args=None):
    rclpy.init(args=args)
    node = None

    def _interrupt(_signum, _frame):
        # SIGINT/SIGTERM 统一转成 KeyboardInterrupt，确保走 finally -> shutdown()
        # 尽力 StopMove + 归还控制权（SIGKILL/断电无法覆盖，见文件头 C-08 边界）。
        raise KeyboardInterrupt

    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                signal.signal(sig, _interrupt)
            except (ValueError, OSError, AttributeError):
                pass
        node = Bridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:                         # noqa: BLE001
        if node is not None:
            node.get_logger().error('go2_bridge 失败: %s' % exc)
        else:
            print('go2_bridge 启动失败: %s' % exc)
        raise SystemExit(1)
    finally:
        if node is not None:
            # 收尾期间忽略再次到来的 SIGINT/SIGTERM，保证 3 次 StopMove 与归还
            # 控制权不被第二次信号打断（SIGKILL 无法捕获，见文件头边界）。
            for sig in (signal.SIGINT, signal.SIGTERM):
                try:
                    signal.signal(sig, signal.SIG_IGN)
                except (ValueError, OSError, AttributeError):
                    pass
            try:
                node.shutdown()
            except KeyboardInterrupt:
                pass
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

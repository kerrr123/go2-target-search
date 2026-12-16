#!/usr/bin/env python3
"""search_manager：语音触发 → 巡航（自动拆分扫视点）→ 扫视 → 追目标。

状态机（全异步，动作全走 ActionClient 回调，不用 BasicNavigator）：

    IDLE --trigger--> PLANNING（每段 ComputePathToPose → 按弧长采样）
                     --全部段算完--> NAV(i) --到达--> SCAN(i)
                     NAV 途中 valid --> TRACKING
                     SCAN 某方向 valid --> TRACKING
                     SCAN 转完一圈没找到 --> NAV(i+1) … 走完 --> 停
                     TRACKING 进窗口持续 2s --> 趴下 --> 停

⚠️ 为什么不用 BasicNavigator.getPath/goToPose：
   BasicNavigator 的方法是阻塞的，内部调 rclpy.spin_until_future_complete
   （用全局 executor）；而本节点主线程在 rclpy.spin(self)，
   两者抢同一个 executor → "generator already executing"。
   所以这里直接用 ActionClient.send_goal_async + 回调。

为什么扫视要单独发 /cmd_vel_scan：
   nav2 最终输出是 /cmd_vel_nav，servo 发 /cmd_vel_servo —— 由 mux 按模式选一路。
   扫视时 mode=scan。

为什么扫视前要步态预热：
   纯转向不激发 Go2 的 trot 步态（踩过这个坑），要先发一下 vx+vyaw 的弧线。
坐标系（2026-12 修复）：
    /amcl_pose（AMCL，map 系）是任务内唯一的当前位姿来源与规划起点；
    /utlidar/robot_pose（uslam 系）只用于 INIT_WAIT 发 /initialpose 的 bootstrap
    初始猜测 —— 两者可能差 1–2 m，但 AMCL 会靠激光匹配收敛，规划起点不使用它。
    运维也可用 initial_pose_xy_yaw="x,y,yaw"（m/rad，map 系）替代 robot_pose
    作为 bootstrap（默认空=不启用）。

任务级总超时与进度：
    task_timeout_sec（默认 1800 s，0=禁用）从任务开始计时（waypoint 从 INIT_WAIT 起，
    in_view 从 _start_search 起），任何非 IDLE 状态超时都 _finish() 回 IDLE/stop；
    /search/progress 发布 JSON 进度（≥1 Hz 节流，状态变化立即发），字段见
    _progress_payload。

搜索方式（/search/options，std_msgs/String，JSON）：
    {"mode": "waypoint"|"in_view", "scan_in_place": true|false, "rev": int (可选)}，
    默认 waypoint/false（原有完整搜索行为）。只在 IDLE 且 _busy==False 时接受并
    更新，任务进行中拒绝（丢弃并 warn），非法 JSON/未知 mode/非 bool/非法 rev
    忽略并 warn；不改急停锁存、不触发任务。接受时记录 web 下发的 rev（须严格大于
    已接受版本；无 rev 时内部自增），并在 /search/progress.options_rev 回显最近
    一次成功接受的版本；拒绝/丢弃不更新 rev/选项。in_view（视野内逼近，不导航）：
      有新鲜目标 → TRACKING（mode=servo）；
      无目标且 scan_in_place=true → SCAN（严格原地扫视：仅 wz 转向，无任何非零
        linear.x / 无前移；prime 阶段不做 waypoint 的弧线预热），一圈无目标 →
        _finish(result='no_target')（不走 nav）；扫视中发现目标 → TRACKING；
      无目标且 scan_in_place=false → 先进入 WAIT_TARGET 等待
        in_view_no_target_grace_sec（默认 1.5s；0=立即 _finish(no_target) 旧行为）：
        等待期间保持 mode=stop、不发任何非零运动/导航/initialpose，任务视为 busy
        （state=WAIT_TARGET 非 IDLE，_on_trigger/_on_options 与 web 均拒绝）；
        宽限内出现新鲜目标 → _start_track()（mode=servo）；超时 → _finish(result=
        'no_target')；等待期间 abort/急停/任务总超时仍立即安全收尾；
      TRACKING 丢目标（valid=false 或过期）→ 先进入丢失宽限 track_lost_grace_sec
        （默认 1.5s；0=立即 _finish(target_lost) 旧行为）：宽限内保持 TRACKING 与
        mode=servo 心跳（servo 自己按 lost_hold_sec/target_timeout 输出零）；目标恢复
        → 清计时继续跟踪；宽限超时 → _finish(result='target_lost')；到位判定仅在
        目标新鲜时累计；tracking 120s 从进入 TRACKING 起算，宽限不延长它；
      到位 stand_down → done；
    不调用任何 Nav2 action，也不需要航点 / AMCL / robot_pose / initialpose。
    实机风险：in_view 去掉前向预热弧线后，Go2 纯转向可能不激发 trot 步态（待真机
    实测）；为严格保证「原地」不保留 vx。waypoint 模式到航点后的 SCAN 仍保留原有
    0.5s 预热弧线（0.15,0.30）不变。
    触发守卫（IDLE + 词表非空 + 非急停锁存）、abort 锁存、目标新鲜度（H-04）、
    tracking 120s、任务总超时、scan/追踪阶段 mux 心跳等安全门控全部保持不变。

安全闭合（C-07 / C-04 / H-03 / H-04 / H-14）：
    /search/abort → 锁存急停 + _finish() + /search/estop=true；锁存期间拒绝
    /search/trigger（含等待词表路径），只保持 IDLE/stop；/search/reset 仅清锁存
    （不触发任务）；/search/estop 变化立即发布并每 0.5 s 重发。
    本任务只认发 initialpose 之后新到达的 AMCL 位姿（amcl_pose_max_age 新鲜度），
    目标按 target_timeout_sec 新鲜度判断；goal 被接受时若已离开 NAV/PLANNING
    或急停锁存立即 cancel（H-14）；query_file 仅允许 ~/go2 与临时目录，
    并由 start_parameter_services=False 关闭 rclpy 参数服务。
"""

import importlib.util
import json
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String

from go2_interfaces.msg import Target

# 共享词表持久化模块：部署时需与 search_manager.py 放在同一目录
try:
    import query_state
except ImportError:
    query_state = None
    # 兼容从其它 cwd 启动（scripts/ 不在 sys.path）：按本文件同目录加载
    try:
        _qs_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), 'query_state.py')
        if os.path.isfile(_qs_path):
            _spec = importlib.util.spec_from_file_location(
                'query_state', _qs_path)
            _mod = importlib.util.module_from_spec(_spec)
            _spec.loader.exec_module(_mod)
            sys.modules.setdefault('query_state', _mod)
            query_state = _mod
    except Exception:                            # noqa: BLE001
        query_state = None


class SearchManager(Node):
    def __init__(self):
        # C-04：安全相关节点关闭 rclpy 参数服务（参数仍来自 launch/CLI）
        super().__init__('search_manager', start_parameter_services=False)

        # ---- 参数 ----
        self.scan_interval_m = float(
            self.declare_parameter('scan_interval_m', 1.5).value)
        self.scan_wz = float(self.declare_parameter('scan_wz', 1.0).value)
        # 实测（2026-12-15）：发 wz=0.4 实际只转 0.13 rad/s（约 1/3）
        self.scan_turn_scale = float(
            self.declare_parameter('scan_turn_scale', 0.33).value)
        self.scan_pause = float(self.declare_parameter('scan_pause', 1.0).value)
        self.scan_sectors = int(self.declare_parameter('scan_sectors', 8).value)
        self.standoff_m = float(self.declare_parameter('standoff_m', 0.60).value)
        self.arrive_band = float(self.declare_parameter('arrive_band', 0.10).value)
        # 运动授权心跳：mux 端超时后自动回 stop
        self.mode_hb_period = float(
            self.declare_parameter('mode_hb_period', 0.2).value)
        self.plan_timeout = float(
            self.declare_parameter('plan_timeout', 10.0).value)
        self.nav_ready_timeout = float(
            self.declare_parameter('nav_ready_timeout', 20.0).value)
        # ---- 坐标系 / 定位参数 ----
        # /amcl_pose：AMCL 在 map 系发布的定位位姿，规划起点与任务内位姿只用它。
        self.amcl_pose_topic = str(self.declare_parameter(
            'amcl_pose_topic', '/amcl_pose').value or '/amcl_pose')
        # /utlidar/robot_pose：uslam 系，仅作 INIT_WAIT 发 /initialpose 的 bootstrap
        # 初始猜测（AMCL 需要 initialpose 才激活）。已知与 map 系差 1–2 m，
        # AMCL 激光匹配后会收敛；绝不用于规划起点。
        self.bootstrap_pose_topic = str(self.declare_parameter(
            'bootstrap_pose_topic', '/utlidar/robot_pose').value
            or '/utlidar/robot_pose')
        # 发 initialpose 后等本次任务新 /amcl_pose 的最长秒数（<=0：不设等待超时）
        self.amcl_pose_timeout = max(0.0, float(
            self.declare_parameter('amcl_pose_timeout', 5.0).value))
        # H-03：使用 AMCL 位姿前的新鲜度上限（秒）；<=0 禁用新鲜度检查
        self.amcl_pose_max_age = float(
            self.declare_parameter('amcl_pose_max_age', 10.0).value)
        # H-04：目标 /target/state 的新鲜度上限（秒）；<=0 禁用超时检查
        self.target_timeout_sec = float(
            self.declare_parameter('target_timeout_sec', 1.5).value)
        # TRACKING 丢失宽限（秒）：_target_fresh() 为 False 后仍保持 TRACKING 的
        # 时长；期间继续发 mode=servo 心跳，等待目标恢复；0=立即结束（旧行为）
        self.track_lost_grace_sec = max(0.0, float(
            self.declare_parameter('track_lost_grace_sec', 1.5).value))
        # in_view 无目标且未开启原地扫视时的初始等待宽限（秒）：等待新目标，
        # 期间保持 IDLE 语义的 stop（state=WAIT_TARGET，无任何运动）；0=立即结束
        self.in_view_no_target_grace_sec = max(0.0, float(
            self.declare_parameter('in_view_no_target_grace_sec', 1.5).value))
        # 运维可选：已知的 map 系初始位姿 "x,y,yaw"（m/rad），非空时替代
        # robot_pose 作为 /initialpose 的 bootstrap（默认空=不启用）。
        raw_initial = self.declare_parameter('initial_pose_xy_yaw', '').value
        self.initial_pose_xy_yaw = self._parse_initial_pose_xy_yaw(raw_initial)
        if raw_initial not in (None, '', [], ()):
            if self.initial_pose_xy_yaw is None:
                self.get_logger().warn(
                    'initial_pose_xy_yaw=%r 无效（需要 "x,y,yaw"，单位 m/rad）→ 忽略，'
                    '继续用 %s 作为 bootstrap' % (raw_initial,
                                               self.bootstrap_pose_topic))
            else:
                self.get_logger().info(
                    'initial_pose_xy_yaw 已启用：用已知 map 系初始位姿 '
                    '(%.2f, %.2f, yaw=%.2f) 作为 /initialpose bootstrap'
                    % self.initial_pose_xy_yaw)
        # 任务级总超时：从进入 INIT_WAIT 起计时；0 表示禁用
        self.task_timeout_sec = max(0.0, float(
            self.declare_parameter('task_timeout_sec', 1800.0).value))
        # 任务进度话题（std_msgs/String，JSON）
        self.progress_topic = str(self.declare_parameter(
            'progress_topic', '/search/progress').value or '/search/progress')
        # ⚠️ /target_query 只注入词表，不再触发搜索；
        #    触发只走 /search/trigger（且要求词表非空）。
        # 航点持久化：收到 /waypoint 就追加到文件，重启后自动加载
        self.waypoints_file = os.path.expanduser(str(
            self.declare_parameter('waypoints_file', '~/go2/waypoints.txt').value))
        # 词表持久化：与 go2_detector 共享同一文件，收到 /target_query 就原子写入，
        # 启动时读回（只恢复词表，绝不触发任务）。任一方重启后两边自动对齐。
        q_default = (query_state.DEFAULT_QUERY_FILE
                     if query_state is not None else '~/go2/target_query.txt')
        raw_query_file = self.declare_parameter('query_file', q_default).value
        if query_state is not None:
            # C-04：query_file 必须位于允许目录内，否则 warn 并回退默认
            self.query_file = query_state.resolve_query_file(
                raw_query_file, log=self.get_logger().warn)
        else:
            self.query_file = os.path.expanduser(str(raw_query_file))

        # ---- 状态 ----
        self.waypoints = []       # PoseStamped 列表
        self.scan_points = []     # (x, y)
        self.target_valid = False
        self._target_t = 0.0        # 最近一次 /target/state 到达的单调时间
        self.target_dist = 0.0
        self.target_label = ''
        # 仅用于 INIT_WAIT 发 /initialpose 的 bootstrap（uslam 系，非 map 系）
        self.robot_pose = None
        # AMCL 的 map 系位姿：任务内当前位姿 / 规划起点只用它
        self.amcl_pose = None
        self.amcl_pose_t = 0.0
        self._amcl_seq = 0                # 每次收到 /amcl_pose 递增
        self._amcl_seq_at_init = 0        # 发 initialpose 时的序号快照
        self._initial_pose_at = 0.0
        # C-07 急停锁存：仅 /search/abort 置位，仅 /search/reset 清除
        self._estop_latched = False
        self._estop_pub_t = 0.0
        self.mode = 'stop'
        self.state = 'IDLE'
        self.query = ''           # 当前目标词表（/target_query）
        self.triggered = False
        self._pending_trigger = False
        self._pending_trigger_t0 = 0.0
        self._busy = False
        # 搜索方式（/search/options）：只在 IDLE 且非忙时接受；任务内用快照
        self.search_mode = 'waypoint'       # 'waypoint' | 'in_view'
        self.scan_in_place = False
        self._task_search_mode = 'waypoint'
        self._task_scan_in_place = False
        self._options_rev = 0               # 最近一次成功接受的 options 版本（回显用）
        self._last_result = ''              # '' / no_target / target_lost / done / ...
        self._hb_t = 0.0
        self._plan_t0 = 0.0
        self._t_init = 0.0
        self._init_pose_sent = False
        self._amcl_ready = False

        # ---- 任务级进度 / 超时 ----
        self._task_id = 0
        self._task_t0 = 0.0                 # 单调时钟；0 表示当前无计时中的任务
        self._task_started_at = None        # epoch 秒
        self._task_elapsed_last = 0.0       # 结束后保留的最后用时
        self._task_waypoints_total = 0
        self._task_scan_points_total = 0
        self._task_nav_idx = 0              # 0-based 当前扫视点下标
        self._progress_last_t = 0.0
        self._progress_last_state = None

        self._plan_queue = []     # [(start, goal), ...]
        self._plan_seg = None     # 正在规划的一段 (start, goal)
        self._plan_retry_at = 0.0
        self._nav_idx = 0
        self._nav_handle = None
        self._nav_gen = 0         # H-14：每次发/取消 nav goal 递增，丢弃迟到回调
        self._plan_handle = None
        self._plan_gen = 0        # H-14：每次发/取消 path goal 递增
        self._nav_done = False
        self._nav_goal = None     # 当前导航目标 (x, y)
        self._nav_deadline = 0.0  # 导航 goal 被拒的重试截止
        self._nav_retry_at = 0.0
        self._scan_dir = 0
        self._scan_phase = ''
        self._scan_t0 = 0.0
        self._track_t0 = 0.0
        self._arrived_since = None
        # TRACKING 丢失宽限：首次 _target_fresh()==False 的时刻（None=目标新鲜/未丢失）
        self._track_lost_since = None
        # in_view 无目标初始等待：进入 WAIT_TARGET 的时刻（0.0=不在等待）
        self._wait_target_t0 = 0.0

        # ---- 发布 ----
        self.mode_pub = self.create_publisher(String, '/search/mode', 10)
        self.state_pub = self.create_publisher(String, '/search/state', 10)
        self.scan_pub = self.create_publisher(Twist, '/cmd_vel_scan', 10)
        self.pose_pub = self.create_publisher(String, '/go2/pose', 10)
        # 任务进度（JSON），与 /search/state 等分开的 publisher，不影响既有计数
        self.progress_pub = self.create_publisher(
            String, self.progress_topic, 10)
        self.init_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        # C-07：急停锁存状态（变化立即发 + 周期重发，供 web/其它节点观察）
        self.estop_pub = self.create_publisher(Bool, '/search/estop', 10)

        # ---- 订阅 ----
        self.create_subscription(Target, '/target/state', self._on_target, 10)
        self.create_subscription(PoseStamped, '/waypoint', self._on_waypoint, 10)
        self.create_subscription(String, '/waypoints_cmd',
                                 self._on_waypoints_cmd, 10)
        self.create_subscription(Empty, '/search/trigger', self._on_trigger, 10)
        # 急停/中止：直接结束任务回 IDLE（mux 的 stop 只是执行挡位，
        # 不能只发 /search/mode=stop —— 否则会被本节点的授权心跳覆盖）
        self.create_subscription(Empty, '/search/abort', self._on_abort, 10)
        # C-07：仅操作者显式复位才清除急停锁存（不触发任务）
        self.create_subscription(Empty, '/search/reset', self._on_reset, 10)
        # 仅 bootstrap（uslam 系，只用于 /initialpose 初始猜测）
        self.create_subscription(PoseStamped, self.bootstrap_pose_topic,
                                 self._on_robot_pose, 10)
        # AMCL 定位（map 系）：任务内位姿 / 规划起点
        self.create_subscription(
            PoseWithCovarianceStamped, self.amcl_pose_topic,
            self._on_amcl_pose, 10)
        self.create_subscription(String, '/target_query', self._on_query, 10)
        # 搜索方式选项（String JSON）：只在 IDLE 且非忙时接受，不改安全门控
        self.create_subscription(String, '/search/options', self._on_options, 10)

        # 启动恢复词表（放在订阅建好之后：建好之后到达的新消息会覆盖恢复值）
        self._restore_query()

        # ---- action（异步）----
        self.path_client = ActionClient(self, ComputePathToPose,
                                        'compute_path_to_pose')
        self.nav_client = ActionClient(self, NavigateToPose,
                                       'navigate_to_pose')

        self.create_timer(0.1, self._tick)
        self._load_waypoints()
        # 启动即显式发布 stop/IDLE 与 estop=false，覆盖任何陈旧状态
        self._set_mode('stop', force=True)
        self._set_state('IDLE', force=True)
        self._publish_estop(force=True)
        self.get_logger().info(
            'search_manager 启动（IDLE/stop；词表=%r 来自 %s；注入走 /target_query，触发走 /search/trigger）'
            % (self.query, self.query_file))
        self.get_logger().info(
            '坐标系：规划/任务位姿=%s（map 系）；bootstrap=%s（仅用于 /initialpose 初始猜测，'
            '与 map 可差 1–2 m）；总超时=%.0fs（0=禁用）；进度=%s'
            % (self.amcl_pose_topic, self.bootstrap_pose_topic,
               self.task_timeout_sec, self.progress_topic))

    # ------------------------------------------------------------------ 回调
    def _on_target(self, msg):
        self.target_valid = bool(msg.valid)
        self._target_t = time.monotonic()
        self.target_dist = msg.distance_m
        self.target_label = str(getattr(msg, 'label', '') or '')

    def _on_waypoint(self, msg):
        self.waypoints.append(msg)
        p = msg.pose.position
        self.get_logger().info(
            '航点 #%d: (%.2f, %.2f)' % (len(self.waypoints), p.x, p.y))
        self._save_waypoints()

    def _save_waypoints(self):
        try:
            with open(self.waypoints_file, 'w') as f:
                for w in self.waypoints:
                    p = w.pose.position
                    f.write('%.3f %.3f\n' % (p.x, p.y))
        except Exception as exc:                 # noqa: BLE001
            self.get_logger().warn('保存航点失败: %s' % exc)

    def _load_waypoints(self):
        if not os.path.exists(self.waypoints_file):
            return
        try:
            with open(self.waypoints_file) as f:
                for line in f:
                    parts = line.split()
                    if len(parts) >= 2:
                        self.waypoints.append(
                            self._to_pose(float(parts[0]), float(parts[1])))
            self.get_logger().info(
                '从 %s 加载了 %d 个航点'
                % (self.waypoints_file, len(self.waypoints)))
        except Exception as exc:                 # noqa: BLE001
            self.get_logger().warn('加载航点失败: %s' % exc)

    def _on_robot_pose(self, msg):
        """bootstrap 位姿（uslam 系）：只供 INIT_WAIT 发 /initialpose 用。"""
        self.robot_pose = msg

    def _on_amcl_pose(self, msg):
        """AMCL 位姿（map 系）：任务内当前位姿 / 规划起点。"""
        first = self.amcl_pose is None
        self.amcl_pose = msg
        self.amcl_pose_t = time.monotonic()
        self._amcl_seq += 1
        if first:
            p = msg.pose.pose.position
            self.get_logger().info(
                '收到 %s（map 系 AMCL 位姿，后续规划起点用它）：x=%.2f y=%.2f'
                % (self.amcl_pose_topic, p.x, p.y))

    def _on_waypoints_cmd(self, msg):
        """航点命令（String）：add x y / delete idx / clear。"""
        text = msg.data.strip()
        try:
            if text == 'clear':
                self.waypoints = []
                self._save_waypoints()
                self.get_logger().info('航点已清除')
            elif text.startswith('delete '):
                idx = int(text.split()[1])
                if 0 <= idx < len(self.waypoints):
                    self.waypoints.pop(idx)
                    self._save_waypoints()
                    self.get_logger().info('删除航点 #%d' % (idx + 1))
                else:
                    self.get_logger().warn('删除失败：索引 %d 越界' % idx)
            elif text.startswith('add '):
                parts = text.split()
                x = float(parts[1])
                y = float(parts[2])
                self.waypoints.append(self._to_pose(x, y))
                self._save_waypoints()
                self.get_logger().info(
                    '添加航点 #%d (%.2f, %.2f)'
                    % (len(self.waypoints), x, y))
            else:
                self.get_logger().warn('未知航点命令: %r' % text)
        except Exception as exc:                 # noqa: BLE001
            self.get_logger().error('航点命令失败: %s' % exc)

    def _on_trigger(self, msg):
        """任务触发（/search/trigger，Empty）。

        守卫：急停锁存期间一律拒绝（含等待词表路径）；只有 IDLE 且词表非空才接受。
        词表与触发是两个话题，可能乱序到达 —— 若触发先到而词表为空，短暂等待
        （0.5s）词表到达。
        """
        if self._estop_latched:
            self.get_logger().warn(
                '收到 /search/trigger 但急停锁存中 → 拒绝（需显式 /search/reset）')
            return
        if self._busy or self.state != 'IDLE':
            self.get_logger().warn(
                '收到 /search/trigger 但任务不在 IDLE（state=%s），忽略'
                % self.state)
            return
        if self.query:
            self.triggered = True
            self.get_logger().info('收到 /search/trigger，词表=%r，接受触发' % self.query)
        else:
            self._pending_trigger = True
            self._pending_trigger_t0 = time.monotonic()
            self.get_logger().warn('收到 /search/trigger，等待词表到达（最多 0.5s）')

    def _restore_query(self):
        """启动时从共享文件恢复词表；只恢复，不触发任务。

        文件不存在/损坏/无权限 → query 保持空（load 会记日志），仍可被后续
        /target_query 注入。恢复值不置 triggered，也不进入等待触发状态。
        """
        if query_state is None:
            self.get_logger().error(
                '找不到 query_state.py（应与 search_manager.py 同目录）：'
                '词表不做持久化，重启后不会自动对齐')
            return
        text = query_state.load(self.query_file, log=self.get_logger().warn)
        self.query = text
        if text:
            self.get_logger().info(
                '从 %s 恢复目标词表 %r（只恢复，不触发任务）'
                % (self.query_file, text))

    def _on_query(self, msg):
        """目标词表（/target_query）：更新词表并持久化，绝不触发任务。

        空字符串 = 清除词表（detector 停止检测），同样不触发；
        空串也会原子写入共享文件（即持久化清除），重启后不会“复活”旧词表。
        """
        text = msg.data.strip()
        self.query = text
        if query_state is not None:
            query_state.save(self.query_file, text,
                             log=self.get_logger().warn)
        if text:
            self.get_logger().info('收到目标词表 %r（只注入，不触发）' % text)
        else:
            self.get_logger().info('收到空词表：清除词表（不触发搜索）')

    def _on_options(self, msg):
        """搜索方式选项（/search/options，String JSON）。

        协议：{"mode": "waypoint"|"in_view", "scan_in_place": true|false,
               "rev": int（可选）}；
        可只给其中一个字段（省略字段保持当前值），两个都省略视为非法。
        只在 IDLE 且 _busy==False 时接受并更新；任务进行中（非 IDLE/忙）一律
        拒绝（丢弃并 warn，不排队到下次）。非法 JSON / 非对象 / 未知 mode /
        非 bool / 非法 rev → 忽略并 warn。接受时回显 rev（无 rev 时内部自增）
        到 /search/progress.options_rev；拒绝/丢弃不更新 rev 与选项。不触发任务、
        不改变状态与急停锁存。
        """
        raw = getattr(msg, 'data', None)
        if not isinstance(raw, str):
            self.get_logger().warn('/search/options 忽略：消息不是字符串')
            return
        try:
            data = json.loads(raw)
        except (TypeError, ValueError) as exc:
            self.get_logger().warn(
                '/search/options 忽略：非法 JSON（%s）' % exc)
            return
        if not isinstance(data, dict):
            self.get_logger().warn('/search/options 忽略：需要 JSON 对象')
            return
        has_mode = 'mode' in data
        has_scan = 'scan_in_place' in data
        if not has_mode and not has_scan:
            self.get_logger().warn(
                '/search/options 忽略：至少需要 mode 或 scan_in_place')
            return
        if has_mode:
            mode = data.get('mode')
            if not isinstance(mode, str) or mode not in ('waypoint', 'in_view'):
                self.get_logger().warn(
                    '/search/options 忽略：未知 mode=%r（只允许 waypoint/in_view）'
                    % (mode,))
                return
        if has_scan:
            scan = data.get('scan_in_place')
            if not isinstance(scan, bool):
                self.get_logger().warn(
                    '/search/options 忽略：scan_in_place 必须是 true/false（收到 %r）'
                    % (scan,))
                return
        has_rev = 'rev' in data
        if has_rev:
            rev = data.get('rev')
            if isinstance(rev, bool) or not isinstance(rev, int) or rev < 0:
                self.get_logger().warn(
                    '/search/options 忽略：rev 必须是非负整数（收到 %r）' % (rev,))
                return
        # 校验通过后再判断是否允许修改（任务进行中拒绝且丢弃；不更新 rev/选项）
        if self._busy or self.state != 'IDLE':
            self.get_logger().warn(
                '/search/options 拒绝：任务进行中（state=%s）不能修改搜索方式，'
                '请求已丢弃' % self.state)
            return
        if has_rev and rev <= self._options_rev:
            # 旧版本/重复的请求：不得覆盖已接受的新版本（要求严格递增）
            self.get_logger().warn(
                '/search/options 忽略：rev=%d 不大于已接受的 rev=%d（旧/重复请求丢弃）'
                % (rev, self._options_rev))
            return
        next_rev = rev if has_rev else (self._options_rev + 1)
        if has_mode:
            self.search_mode = mode
        if has_scan:
            self.scan_in_place = scan
        self._options_rev = next_rev
        self.get_logger().info(
            '搜索方式已更新：mode=%s scan_in_place=%s rev=%d（仅影响下一次任务）'
            % (self.search_mode, self.scan_in_place, self._options_rev))
        # IDLE 进度里应立即反映下一次任务将使用的模式与已接受版本
        self._publish_progress(force=True)

    def _on_abort(self, msg):
        """急停：锁存到显式 /search/reset；任何状态下立即结束任务回 IDLE/stop。"""
        first = not self._estop_latched
        self._estop_latched = True
        if first:
            self.get_logger().warn(
                '收到 /search/abort：急停锁存（state=%s）→ 立即停止回 IDLE'
                % self.state)
        else:
            self.get_logger().warn(
                '收到 /search/abort：急停已锁存（state=%s）→ 再次停止回 IDLE'
                % self.state)
        self._finish(result='estop')
        self._publish_estop(force=True)

    def _on_reset(self, msg):
        """急停复位：仅清除锁存，不自动开始任务（仍需显式 /search/trigger）。"""
        was = self._estop_latched
        self._estop_latched = False
        if was:
            self.get_logger().info('收到 /search/reset：急停锁存已清除（不触发任务）')
        else:
            self.get_logger().info('收到 /search/reset：急停本就未锁存（幂等）')
        self._publish_estop(force=True)

    def _publish_estop(self, force=False):
        """发布 /search/estop（Bool）：变化立即发；周期重发（≤1s）。"""
        now = time.monotonic()
        if not force and (now - self._estop_pub_t) < 0.5:
            return
        msg = Bool()
        msg.data = bool(self._estop_latched)
        self.estop_pub.publish(msg)
        self._estop_pub_t = now

    # ------------------------------------------------------------- 工具
    @staticmethod
    def _parse_initial_pose_xy_yaw(value):
        """解析 "x,y,yaw"（m/rad）→ (x, y, yaw)；空/无效返回 None。"""
        if value is None:
            return None
        if isinstance(value, str):
            text = value.strip()
            if not text:
                return None
            parts = text.replace(',', ' ').split()
        elif isinstance(value, (list, tuple)):
            parts = list(value)
        else:
            return None
        if len(parts) != 3:
            return None
        try:
            x, y, yaw = float(parts[0]), float(parts[1]), float(parts[2])
        except (TypeError, ValueError):
            return None
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return None
        return (x, y, yaw)

    def _set_state(self, s, force=False):
        """状态变化时发布 /search/state（前端显示用）。

        状态变化同时立即发布一条 /search/progress（不受 1Hz 节流限制）。
        """
        if s == self.state and not force:
            return
        self.state = s
        msg = String()
        msg.data = s
        self.state_pub.publish(msg)
        self._publish_progress(force=True)

    def _set_mode(self, m, force=False):
        """发布运动档位。force=True 时即使没变化也发布（启动/结束/心跳）。"""
        if m == self.mode and not force:
            return
        self.mode = m
        msg = String()
        msg.data = m
        self.mode_pub.publish(msg)

    def _scan_cmd(self, vx, wz):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.scan_pub.publish(t)

    def _bootstrap_pose(self):
        """返回发 /initialpose 用的 bootstrap 位姿及其来源说明。

        优先运维显式配置的 initial_pose_xy_yaw（已知 map 系位姿）；
        否则用 /utlidar/robot_pose（uslam 系，可能差 1–2 m，仅作初始猜测）。
        绝不把该位姿用作规划起点。
        """
        if self.initial_pose_xy_yaw is not None:
            x, y, yaw = self.initial_pose_xy_yaw
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x = float(x)
            p.pose.position.y = float(y)
            p.pose.orientation.z = math.sin(yaw / 2.0)
            p.pose.orientation.w = math.cos(yaw / 2.0)
            return p, 'initial_pose_xy_yaw'
        if self.robot_pose is not None:
            return self.robot_pose, self.bootstrap_pose_topic
        return None, None

    def _set_initial_pose(self):
        boot, source = self._bootstrap_pose()
        if boot is None:
            self.get_logger().warn(
                '没收到 %s 且未配置 initial_pose_xy_yaw，跳过 initialpose'
                % self.bootstrap_pose_topic)
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose = boot.pose
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        for _ in range(3):
            self.init_pub.publish(msg)
            time.sleep(0.05)
        self.get_logger().info(
            '已发 /initialpose（bootstrap 来源=%s；仅作 AMCL 初始猜测，'
            '规划起点仍用 %s 的 map 系位姿）'
            % (source, self.amcl_pose_topic))

    def _to_pose(self, x, y):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.w = 1.0
        return p

    def _sample_path(self, path, interval):
        if path is None or not getattr(path, 'poses', None):
            return []
        pts = []
        acc = 0.0
        last = path.poses[0].pose.position
        for p in path.poses[1:]:
            q = p.pose.position
            acc += math.hypot(q.x - last.x, q.y - last.y)
            last = q
            if acc >= interval:
                pts.append((q.x, q.y))
                acc = 0.0
        if path.poses[-1]:
            q = path.poses[-1].pose.position
            pts.append((q.x, q.y))
        return pts

    def _pose_cmd(self, p):
        msg = String()
        msg.data = p
        self.pose_pub.publish(msg)

    # ------------------------------------------------------------- 新鲜度
    def _amcl_fresh(self, now=None):
        """H-03：AMCL 位姿存在且 age <= amcl_pose_max_age（<=0 禁用新鲜度检查）。"""
        if self.amcl_pose is None:
            return False
        if self.amcl_pose_max_age <= 0.0:
            return True
        if now is None:
            now = time.monotonic()
        return (now - self.amcl_pose_t) <= self.amcl_pose_max_age

    def _new_amcl_available(self):
        """H-03：发 initialpose 之后（序号快照之后）是否收到本次任务的新 AMCL。"""
        return (self.amcl_pose is not None
                and self._amcl_seq > self._amcl_seq_at_init)

    def _target_fresh(self, now=None):
        """H-04：target_valid 且 /target/state age <= target_timeout_sec。"""
        if not self.target_valid:
            return False
        if self.target_timeout_sec <= 0.0:
            return True
        if now is None:
            now = time.monotonic()
        return (now - self._target_t) <= self.target_timeout_sec

    # ------------------------------------------------------------- 规划
    def _build_plan_queue(self):
        """构建规划队列；AMCL 缺失/过期时拒绝用旧位姿规划并返回 False。"""
        now = time.monotonic()
        if not self._amcl_fresh(now):
            age = (now - self.amcl_pose_t) if self.amcl_pose is not None else None
            self.get_logger().error(
                'AMCL 位姿过期/缺失（age=%s，max_age=%.2fs）→ 取消任务，不用旧位姿规划'
                % ('—' if age is None else '%.2fs' % age,
                   self.amcl_pose_max_age))
            self._plan_queue = []
            return False
        q = []
        cur = None
        # 规划起点必须用 AMCL 的 map 系位姿（不是 /utlidar/robot_pose）
        p = self.amcl_pose.pose.pose.position
        cur = self._to_pose(p.x, p.y)
        for wp in self.waypoints:
            q.append((cur, wp))
            cur = wp
        self._plan_queue = q
        return True

    def _plan_next(self):
        self._plan_t0 = time.monotonic()
        self._plan_retry_at = 0.0
        if not self._plan_queue:
            if not self.scan_points:
                self.get_logger().warn('没有扫视点（没标航点？）→ 取消任务')
                self._finish(result='failed')
                return
            self.get_logger().info('拆分出 %d 个扫视点' % len(self.scan_points))
            self._start_nav(0)
            return
        self._plan_seg = self._plan_queue.pop(0)
        self._send_path()

    def _plan_retry(self, reason):
        """规划服务未就绪/被拒：在 plan_timeout 内每 1s 重试，超时取消。"""
        now = time.monotonic()
        left = (self._plan_t0 + self.plan_timeout) - now
        if self._plan_seg is not None and left > 0.0:
            self._plan_retry_at = now + 1.0
            self.get_logger().warn(
                '%s → 1s 后重试（剩余 %.0fs）' % (reason, left))
        else:
            self.get_logger().error('%s，重试超时 → 取消任务' % reason)
            self._finish(result='timeout')

    def _send_path(self):
        if self.state != 'PLANNING' or self._plan_seg is None:
            return
        if not self.path_client.wait_for_server(timeout_sec=0.2):
            self._plan_retry('compute_path 服务未就绪')
            return
        start, goal = self._plan_seg
        req = ComputePathToPose.Goal()
        req.start = start
        req.goal = goal
        req.use_start = True
        self._plan_gen += 1
        gen = self._plan_gen
        future = self.path_client.send_goal_async(req)
        future.add_done_callback(
            lambda fut, g=gen: self._on_path_accepted(fut, g))

    @staticmethod
    def _cancel_handle(handle):
        """尽力取消一个已接受的 action goal；异常不影响状态机。"""
        if handle is None:
            return
        cancel = getattr(handle, 'cancel_goal_async', None)
        if cancel is None:
            return
        try:
            cancel()
        except Exception:                        # noqa: BLE001
            pass

    def _on_path_accepted(self, future, gen=None):
        try:
            handle = future.result()
        except Exception as exc:                 # noqa: BLE001
            if (self.state != 'PLANNING' or self._estop_latched
                    or (gen is not None and gen != self._plan_gen)):
                return
            self._plan_retry('compute_path 发送失败: %s' % exc)
            return
        stale = (self.state != 'PLANNING' or self._estop_latched
                 or (gen is not None and gen != self._plan_gen))
        if handle is None or not handle.accepted:
            if stale:
                return
            self._plan_retry('compute_path 被拒绝')
            return
        if stale:
            # H-14：goal 迟到被接受但已离开 PLANNING/已急停 → 立即 cancel
            self._cancel_handle(handle)
            self.get_logger().warn(
                'path goal 在离开 PLANNING/急停后才被接受 → 立即 cancel')
            return
        self._plan_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda fut, g=gen: self._on_path_result(fut, g))

    def _on_path_result(self, future, gen=None):
        if (self.state != 'PLANNING' or self._estop_latched
                or (gen is not None and gen != self._plan_gen)):
            return
        try:
            path = future.result().result.path
            self.scan_points.extend(
                self._sample_path(path, self.scan_interval_m))
            self._task_scan_points_total = len(self.scan_points)
        except Exception as exc:                 # noqa: BLE001
            self._plan_retry('getPath 失败: %s' % exc)
            return
        self._plan_handle = None
        self._plan_seg = None
        self._plan_next()

    # ------------------------------------------------------------- 导航
    def _start_nav(self, idx):
        if idx >= len(self.scan_points):
            self.get_logger().info('所有扫视点走完，没找到目标')
            self._finish(result='no_target')
            return
        self._nav_idx = idx
        self._task_nav_idx = idx        # 0-based，进度上报用
        x, y = self.scan_points[idx]
        self.get_logger().info(
            '→ 扫视点 %d/%d (%.2f, %.2f)' % (
                idx + 1, len(self.scan_points), x, y))
        self._nav_goal = (x, y)
        self._nav_done = False
        self._nav_handle = None
        self._nav_retry_at = 0.0
        # goal 被拒（Nav2 生命周期尚未激活完）时有界重试
        self._nav_deadline = time.monotonic() + self.nav_ready_timeout
        self._set_mode('nav')
        self._set_state('NAV')
        self._send_nav_goal()

    def _nav_retry(self, reason):
        now = time.monotonic()
        left = self._nav_deadline - now
        if self._nav_goal is not None and left > 0.0:
            self._nav_retry_at = now + 1.0
            self.get_logger().warn(
                '%s → 1s 后重试（剩余 %.0fs）' % (reason, left))
        else:
            self.get_logger().error('%s，重试超时 → 取消任务' % reason)
            self._finish(result='timeout')

    def _send_nav_goal(self):
        if self.state != 'NAV' or self._nav_goal is None:
            return
        if not self.nav_client.wait_for_server(timeout_sec=0.2):
            self._nav_retry('navigate_to_pose 服务未就绪')
            return
        x, y = self._nav_goal
        goal = NavigateToPose.Goal()
        goal.pose = self._to_pose(x, y)
        self._nav_gen += 1
        gen = self._nav_gen
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(
            lambda fut, g=gen: self._on_nav_accepted(fut, g))

    def _on_nav_accepted(self, future, gen=None):
        try:
            handle = future.result()
        except Exception as exc:                 # noqa: BLE001
            if (self.state != 'NAV' or self._estop_latched
                    or (gen is not None and gen != self._nav_gen)):
                return
            self._nav_retry('nav goal 发送失败: %s' % exc)
            return
        stale = (self.state != 'NAV' or self._estop_latched
                 or (gen is not None and gen != self._nav_gen))
        if handle is None or not handle.accepted:
            if stale:
                return
            self._nav_retry('nav goal 被拒绝')
            return
        if stale:
            # H-14：nav goal 迟到被接受，但任务已结束/离开 NAV/急停锁存 → 立即 cancel
            self._cancel_handle(handle)
            if self._nav_handle is handle:
                self._nav_handle = None
            self.get_logger().warn(
                'nav goal 在离开 NAV/急停后才被接受 → 立即 cancel（不进入结果等待）')
            return
        self._nav_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda fut, g=gen: self._on_nav_result(fut, g))

    def _on_nav_result(self, future, gen=None):
        # 已切到 TRACKING 或已结束后，迟到的结果不能影响新任务
        if (self.state != 'NAV' or self._estop_latched
                or (gen is not None and gen != self._nav_gen)):
            return
        try:
            status = future.result().status
        except Exception as exc:                 # noqa: BLE001
            self.get_logger().error('nav 结果异常: %s → 取消任务' % exc)
            self._finish(result='failed')
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._nav_done = True
        else:
            self.get_logger().error('导航失败（status=%s）→ 取消任务' % status)
            self._finish(result='failed')

    def _cancel_nav(self):
        if self._nav_handle is not None:
            self._cancel_handle(self._nav_handle)
            self._nav_handle = None
        self._nav_gen += 1
        self._nav_done = False

    def _cancel_plan(self):
        if self._plan_handle is not None:
            self._cancel_handle(self._plan_handle)
            self._plan_handle = None
        self._plan_gen += 1

    # ------------------------------------------------------------- 扫视
    def _scan_start(self):
        if self._task_search_mode == 'in_view':
            self.get_logger().info(
                '原地扫视 360°（仅原地转向，无前移；%d 个方向）' % self.scan_sectors)
        else:
            self.get_logger().info('扫视 360°（%d 个方向）' % self.scan_sectors)
        self._set_mode('scan')
        self._scan_phase = 'prime'
        self._scan_dir = 0
        self._scan_t0 = time.monotonic()
        self._set_state('SCAN')

    def _scan_tick(self):
        # 扫视任意阶段发现目标都立即切追踪，不再等本方向转完
        if self._target_fresh():
            self._scan_cmd(0.0, 0.0)
            self.get_logger().info('扫视中发现目标')
            self._start_track()
            return
        dt = time.monotonic() - self._scan_t0

        if self._scan_phase == 'prime':
            if self._task_search_mode == 'in_view':
                # in_view 严格原地：prime 仅零速启动，绝不发任何非零 linear.x
                # （实机风险：Go2 纯转向可能不激发 trot 步态，待真机实测；
                #  为不破坏「原地」语义，这里不保留 waypoint 的前向弧线预热）
                self._scan_cmd(0.0, 0.0)
            else:
                self._scan_cmd(0.15, 0.30)     # waypoint：步态预热弧线（不变）
            if dt >= 0.5:
                self._scan_cmd(0.0, 0.0)
                self._scan_phase = 'wait'
                self._scan_t0 = time.monotonic()
            return

        if self._scan_phase == 'wait':
            if dt >= 0.5:
                self._scan_phase = 'turn'
                self._scan_t0 = time.monotonic()
            return

        if self._scan_phase == 'turn':
            self._scan_cmd(0.0, self.scan_wz)
            turn_time = (2.0 * math.pi / self.scan_sectors) / max(
                self.scan_wz * self.scan_turn_scale, 0.01)
            if dt >= turn_time:
                self._scan_cmd(0.0, 0.0)
                self._scan_phase = 'pause'
                self._scan_t0 = time.monotonic()
            return

        if self._scan_phase == 'pause':
            if dt >= self.scan_pause:
                self._scan_dir += 1
                if self._scan_dir >= self.scan_sectors:
                    if self._task_search_mode == 'in_view':
                        # 视野内逼近：一圈没有目标就结束，不转 nav/下一航点
                        self.get_logger().info(
                            '原地扫视一圈未发现目标 → 结束（result=no_target）')
                        self._finish(result='no_target')
                    else:
                        self._start_nav(self._nav_idx + 1)
                else:
                    self._scan_phase = 'turn'
                    self._scan_t0 = time.monotonic()
            return

    # ------------------------------------------------------------- 追踪
    def _start_track(self):
        self.get_logger().info('发现目标，交给 go2_servo（mode=servo）')
        self._scan_cmd(0.0, 0.0)
        self._set_mode('servo')
        self._track_t0 = time.monotonic()
        self._arrived_since = None
        self._track_lost_since = None
        self._wait_target_t0 = 0.0
        self._set_state('TRACKING')

    def _track_tick(self):
        now = time.monotonic()
        # tracking 120s 上限从进入 TRACKING 起算，丢失宽限不延长它
        if self._track_t0 > 0.0 and now - self._track_t0 > 120.0:
            self.get_logger().warn('跟踪超时（120s）')
            self._finish(result='timeout')
            return
        if not self._target_fresh(now):
            if self.track_lost_grace_sec <= 0.0:
                # 宽限禁用：保持旧行为，立即安全结束
                self.get_logger().info('目标消失（valid=false 或已过期），结束追踪')
                self._finish(result='target_lost')
                return
            if self._track_lost_since is None:
                self._track_lost_since = now
                self.get_logger().info(
                    '目标暂时丢失（valid=false 或已过期），宽限 %.1fs 内保持追踪等待恢复'
                    % self.track_lost_grace_sec)
            elif now - self._track_lost_since >= self.track_lost_grace_sec:
                self.get_logger().info(
                    '目标丢失超过宽限（%.1fs 无新鲜目标），结束追踪（result=target_lost）'
                    % self.track_lost_grace_sec)
                self._finish(result='target_lost')
                return
            # 宽限内：保持 TRACKING 与 mode=servo 心跳（本节点 _tick 继续发心跳，
            # servo 自己按 lost_hold_sec/target_timeout 输出零）；不重扫、不导航。
            # 到位判定仅在目标新鲜时累计，丢失期间清掉已累计的到位计时。
            self._arrived_since = None
            return
        if self._track_lost_since is not None:
            self.get_logger().info(
                '目标恢复，继续跟踪（本次丢失 %.2fs）'
                % (now - self._track_lost_since))
            self._track_lost_since = None
        if abs(self.target_dist - self.standoff_m) <= self.arrive_band:
            if self._arrived_since is None:
                self._arrived_since = now
            elif now - self._arrived_since > 2.0:
                self.get_logger().info(
                    '到位 %.2f m -> 趴下（/go2/pose stand_down）'
                    % self.target_dist)
                self._pose_cmd('stand_down')
                self._finish(result='done')
        else:
            self._arrived_since = None

    # ------------------------------------------------------------- 结束
    def _finish(self, result=None):
        """回到安全的 IDLE/stop，并清掉所有执行残留。

        result: 可选最终结果字符串（no_target/target_lost/done/timeout/estop/
        failed 等）；为 None 时保持已有结果（新任务开始时已清空）。
        """
        if result is not None:
            self._last_result = str(result)
        # 先定格任务用时（终态进度仍要上报 started_at / elapsed_sec）
        now = time.monotonic()
        if self._task_t0 > 0.0:
            self._task_elapsed_last = max(0.0, now - self._task_t0)
            self._task_t0 = 0.0
        self._task_scan_points_total = max(
            self._task_scan_points_total, len(self.scan_points))
        was_idle = self.state == 'IDLE'
        self._cancel_nav()
        self._cancel_plan()
        self._scan_cmd(0.0, 0.0)
        self._set_mode('stop', force=True)
        self._busy = False
        self.triggered = False
        self._pending_trigger = False
        self._plan_queue = []
        self._plan_seg = None
        self._plan_retry_at = 0.0
        self.scan_points = []
        self._nav_idx = 0
        self._nav_done = False
        self._nav_goal = None
        self._nav_retry_at = 0.0
        self._scan_phase = ''
        self._arrived_since = None
        self._track_t0 = 0.0
        self._track_lost_since = None
        self._wait_target_t0 = 0.0
        self._init_pose_sent = False
        self._amcl_ready = False
        # H-03：任务结束清 AMCL 位姿，下一个任务必须等本次新位姿
        self.amcl_pose = None
        self.amcl_pose_t = 0.0
        self._initial_pose_at = 0.0
        self._amcl_seq_at_init = self._amcl_seq
        # H-04：任务结束重置目标有效性
        self.target_valid = False
        self._target_t = 0.0
        self._set_state('IDLE')
        if was_idle:
            # 已是 IDLE 时 _set_state 不会发 state/progress，这里仍补发终态
            self._publish_progress(force=True)

    def _start_search(self):
        self._busy = True
        self.triggered = False
        self._pending_trigger = False
        # 新任务：task_id 递增，任务级计时从这里开始（waypoint 先等 INIT_WAIT，
        # in_view 直接从当前视野目标/原地扫视开始，但不延迟计时）
        self._task_id += 1
        self._task_t0 = time.monotonic()
        self._task_started_at = float(time.time())
        self._task_elapsed_last = 0.0
        # 快照本次任务的搜索方式（任务进行中 /search/options 被拒绝，快照稳定）
        self._task_search_mode = self.search_mode
        self._task_scan_in_place = bool(self.scan_in_place)
        self._last_result = ''             # 新任务清空上一次结果
        self._task_scan_points_total = 0
        self._task_nav_idx = 0
        # 清掉上一次任务的所有执行状态
        self.scan_points = []
        self._plan_queue = []
        self._plan_seg = None
        self._plan_retry_at = 0.0
        self._nav_idx = 0
        self._nav_handle = None
        self._nav_done = False
        self._nav_goal = None
        self._nav_retry_at = 0.0
        self._scan_phase = ''
        self._arrived_since = None
        self._track_t0 = 0.0
        self._track_lost_since = None
        self._wait_target_t0 = 0.0
        self._init_pose_sent = False
        self._amcl_ready = False
        # H-03：跨任务不沿用旧 AMCL 位姿；失效旧的异步 action 回调
        self._nav_gen += 1
        self._plan_gen += 1
        self._plan_handle = None
        self.amcl_pose = None
        self.amcl_pose_t = 0.0
        self._initial_pose_at = 0.0
        self._amcl_seq_at_init = self._amcl_seq
        self._t_init = time.monotonic()
        self._set_mode('stop', force=True)
        if self._task_search_mode == 'in_view':
            # 视野内逼近（不导航）：不需要航点/AMCL/robot_pose/initialpose，
            # 也从不清空当前视野目标（新鲜度仍由 _target_fresh 按 H-04 判断）
            self._task_waypoints_total = 0
            self.get_logger().info(
                '开始搜索（视野内逼近，不导航）：原地扫视=%s'
                % ('开' if self._task_scan_in_place else '关'))
            self._in_view_start()
            return
        # waypoint 模式：保持原有完整流程与 H-04 跨任务不沿用旧目标
        self._task_waypoints_total = len(self.waypoints)
        self.target_valid = False
        self._target_t = 0.0
        self.get_logger().info(
            '开始搜索：%d 个航点，间隔 %.2f m' % (
                len(self.waypoints), self.scan_interval_m))
        self._set_state('INIT_WAIT')

    def _in_view_start(self):
        """视野内逼近入口（in_view）：有目标→追踪；否则按选项扫视或等待/结束。"""
        if self._target_fresh():
            self._start_track()
            return
        if self._task_scan_in_place:
            self._scan_start()
            return
        if self.in_view_no_target_grace_sec <= 0.0:
            # 宽限禁用：保持旧行为，立即结束（无任何运动）
            self.get_logger().info(
                '视野内无新鲜目标且未开启原地扫视 → 结束（result=no_target）')
            self._finish(result='no_target')
            return
        # 初始无目标宽限：进入 WAIT_TARGET 等待新目标（不运动/不导航/不发
        # initialpose；mode 保持 stop）。state 非 IDLE 且 _busy=True，触发/选项
        # 与 web 的 busy 判断（state != IDLE）一致地拒绝，急停立即打断。
        self._wait_target_t0 = time.monotonic()
        self._track_lost_since = None
        self._set_state('WAIT_TARGET')
        self.get_logger().info(
            '视野内暂无新鲜目标且未开启原地扫视 → 等待目标 %.1fs（WAIT_TARGET，'
            'mode=stop，不运动/不导航/不发 initialpose）'
            % self.in_view_no_target_grace_sec)

    # ------------------------------------------------------------- 进度 / 主循环
    def _progress_payload(self):
        now = time.monotonic()
        if self._task_t0 > 0.0:
            elapsed = max(0.0, now - self._task_t0)
        else:
            elapsed = max(0.0, self._task_elapsed_last)
        return {
            'state': self.state,
            'task_id': int(self._task_id),
            'started_at': (None if self._task_started_at is None
                           else float(self._task_started_at)),
            'elapsed_sec': round(elapsed, 3),
            'waypoints_total': int(self._task_waypoints_total),
            'scan_points_total': int(self._task_scan_points_total),
            'nav_idx': int(self._task_nav_idx),   # 0-based 当前扫视点下标
            'target_valid': bool(self.target_valid),
            'target_label': str(self.target_label or ''),
            'timeout_sec': float(self.task_timeout_sec),
            # C-07：急停锁存状态（与 /search/estop 一致；便于 web 展示）
            'estop': bool(self._estop_latched),
            # 搜索方式：任务中显示本次快照；IDLE 显示下一次任务将使用的选项
            'search_mode': (self.search_mode if self.state == 'IDLE'
                            else self._task_search_mode),
            'scan_in_place': (bool(self.scan_in_place)
                              if self.state == 'IDLE'
                              else bool(self._task_scan_in_place)),
            # 最近/本次结果：新任务开始清空；_finish 后保留直到下一次任务开始
            'result': str(self._last_result or ''),
            # 最近一次成功接受的 /search/options 版本（默认 0；拒绝/丢弃不更新）
            'options_rev': int(self._options_rev),
        }

    def _publish_progress(self, force=False):
        """发布 /search/progress（std_msgs/String，JSON）。

        节流：距上次发布至少 1s；force=True 或 state 变化时立即发。
        只发布进度，不改变任务状态/计时，也不触碰其它话题。
        """
        now = time.monotonic()
        changed = self.state != self._progress_last_state
        if not force and not changed and (now - self._progress_last_t) < 1.0:
            return
        msg = String()
        msg.data = json.dumps(self._progress_payload(),
                              ensure_ascii=False, separators=(',', ':'))
        self.progress_pub.publish(msg)
        self._progress_last_t = now
        self._progress_last_state = self.state

    def _tick(self):
        try:
            self._tick_step()
        finally:
            # 周期进度：即使状态未变也按 >=1Hz 刷新 elapsed_sec / 当前点
            self._publish_progress()

    def _tick_step(self):
        now = time.monotonic()
        # C-07：锁存期间强制 IDLE/stop，清掉 pending/triggered，拒绝任何触发路径
        if self._estop_latched:
            if self.state != 'IDLE' or self._busy:
                self._finish()
            self.triggered = False
            self._pending_trigger = False
            if self.mode != 'stop':
                self._set_mode('stop', force=True)
        # 运动授权心跳：mux 端超时会自动回 stop
        if now - self._hb_t >= self.mode_hb_period:
            self._hb_t = now
            self._set_mode(self.mode, force=True)
        # C-07：急停锁存状态周期重发（≤1s）
        self._publish_estop()
        if self._estop_latched:
            return

        # 任务级总超时：任务开始起计时（waypoint 在 INIT_WAIT，in_view 在
        # TRACKING/SCAN），任何非 IDLE 状态超时都安全收尾
        if (self.state != 'IDLE' and self.task_timeout_sec > 0.0
                and self._task_t0 > 0.0
                and (now - self._task_t0) > self.task_timeout_sec):
            self.get_logger().error(
                '任务总超时（%.0fs，state=%s）→ 取消任务'
                % (self.task_timeout_sec, self.state))
            self._finish(result='timeout')
            return

        if self.state == 'IDLE':
            if self._pending_trigger:
                if self.query:
                    self._pending_trigger = False
                    self.triggered = True
                elif now - self._pending_trigger_t0 > 0.5:
                    self._pending_trigger = False
                    self.get_logger().warn('触发等待词表超时（词表为空），忽略')
            if self.triggered and not self._busy:
                self.triggered = False
                if self.query:
                    self._start_search()
                else:
                    self.get_logger().warn('词表为空，拒绝开始任务')
            return

        if self.state == 'PLANNING':
            if self._plan_retry_at and now >= self._plan_retry_at:
                self._plan_retry_at = 0.0
                self._send_path()
                return
            if self.plan_timeout > 0.0 and (now - self._plan_t0) > self.plan_timeout:
                self.get_logger().error('规划超时（%.0fs）→ 取消任务' % self.plan_timeout)
                self._finish(result='timeout')
            return

        if self.state == 'INIT_WAIT':
            if not self._init_pose_sent:
                # 阶段 1：等 bootstrap 位姿（robot_pose 或运维配置的已知 map 位姿）
                if (self.initial_pose_xy_yaw is None
                        and self.robot_pose is None):
                    if now - self._t_init > 5.0:
                        self.get_logger().error(
                            '5s 内没收到 bootstrap 位姿（%s，且未配置 '
                            'initial_pose_xy_yaw）→ 取消任务'
                            % self.bootstrap_pose_topic)
                        self._finish(result='timeout')
                    return
                # H-03：快照序号必须在发 initialpose 之前；只认之后新到的 AMCL
                self._initial_pose_at = time.monotonic()
                self._amcl_seq_at_init = self._amcl_seq
                self._set_initial_pose()
                self._init_pose_sent = True
                self._amcl_ready = False
                self._t_init = now          # 从发 initialpose 起计时
                if self._new_amcl_available():
                    # 发 initialpose 期间已同步收到新位姿（重放/测试）
                    self._amcl_ready = True
                    self._t_init = now
                return
            if not self._amcl_ready:
                if self._new_amcl_available():
                    # 本次任务的新 AMCL 位姿已出现：从此刻再等 1.5s（map→odom）
                    self._amcl_ready = True
                    self._t_init = now
                    return
                if (self.amcl_pose_timeout > 0.0
                        and (now - self._t_init) > self.amcl_pose_timeout):
                    self.get_logger().error(
                        '等待 %s 新位姿超时（amcl_pose_timeout=%.1fs）→ 取消任务'
                        % (self.amcl_pose_topic, self.amcl_pose_timeout))
                    self._finish(result='timeout')
                return
            if now - self._t_init >= 1.5:
                # 阶段 3：1.5s 等 map→odom，用本次任务的新 AMCL 位姿构建规划起点
                if not self._amcl_fresh(now):
                    age = ((now - self.amcl_pose_t)
                           if self.amcl_pose is not None else None)
                    self.get_logger().error(
                        'AMCL 位姿过期/缺失（%s，age=%s，max_age=%.2fs）→ 取消任务'
                        % (self.amcl_pose_topic,
                           '—' if age is None else '%.2fs' % age,
                           self.amcl_pose_max_age))
                    self._finish(result='failed')
                    return
                if not self.waypoints:
                    self.get_logger().warn('没有航点 → 取消任务')
                    self._finish(result='failed')
                    return
                self.scan_points = []
                if not self._build_plan_queue():
                    self._finish(result='failed')
                    return
                self._plan_t0 = now
                self._set_state('PLANNING')
                self._plan_next()
            return

        if self.state == 'NAV':
            if self._nav_retry_at and now >= self._nav_retry_at:
                self._nav_retry_at = 0.0
                self._send_nav_goal()
                return
            if self._nav_done:
                self._nav_done = False
                self._scan_start()
            elif self._target_fresh(now):
                self.get_logger().info('途中发现目标，取消导航')
                self._cancel_nav()
                self._start_track()
            return

        if self.state == 'SCAN':
            self._scan_tick()
            return

        if self.state == 'WAIT_TARGET':
            # in_view 初始无目标宽限：只等待，不发任何运动/导航/initialpose
            if self._target_fresh(now):
                self.get_logger().info('视野内等待期间发现目标')
                self._start_track()
                return
            if (self._wait_target_t0 > 0.0
                    and (now - self._wait_target_t0)
                    >= self.in_view_no_target_grace_sec):
                self.get_logger().info(
                    '视野内等待目标超时（%.1fs 无新鲜目标）→ 结束（result=no_target）'
                    % self.in_view_no_target_grace_sec)
                self._finish(result='no_target')
            return

        if self.state == 'TRACKING':
            self._track_tick()
            return

    def _log_status(self):
        pass


def main():
    rclpy.init()
    sm = SearchManager()
    try:
        rclpy.spin(sm)
    except KeyboardInterrupt:
        pass
    finally:
        sm._set_mode('stop', force=True)
        sm.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

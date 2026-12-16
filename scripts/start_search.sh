#!/bin/bash
# 一键启动搜索闭环（WSL）—— launch 化版本（go2_bringup）
#
# 用法：
#   bash ~/go2/start_search.sh
#   # 然后发语音：
#   bash ~/go2/voice.sh /mnt/d/project/ros/go2/.tmp/box.wav
#
# 分层（一台机器一个 launch，WSL/Humble 与 Jetson/Foxy 不混）：
#   WSL 侧    -> ros2 launch go2_bringup wsl_stack.launch.py
#                （go2_detector include + Nav2 include + cmd_vel_mux + search_manager + web）
#   Jetson 侧 -> bash ~/go2_docker/run_jetson_stack.sh ...
#                -> ros2 launch go2_bringup jetson_stack.launch.py
#                （d435i 相机 / go2_bridge include / go2_servo include，按步骤只开对应服务）
#
# ⚠️ 顺序原则：先起服务 → 轮询等就绪（WSL 接口/进程/检测模型）→ 只读检查 → 最后才启动
#    Jetson bridge/servo 执行端。就绪检查失败时绝不启动执行端，避免执行端晚到导致任务
#    中途开始运动。（jetson_stack.launch.py 自身默认已改为 enable_motion=false dry_run=true；
#    本脚本 ⑤⑥ 仍显式传 enable_motion:=true dry_run:=false，保持真正使能行为。）
#
# 做这些：
#   ① 清理旧进程（WSL 的 wsl_stack/search/mux/web/detector/nav2 + Jetson 的 bridge/servo/jetson_stack + 旧推流容器 dbgstream）
#   ② Jetson：相机（jetson_stack 只开 camera，参数同 run_cam_compressed.sh，日志 /tmp/cam_comp.log）
#   ③ Jetson：调试推流（1314，只推 MJPEG，不参与运动；网页看画面用 /stream）
#   ④ WSL：全栈 launch（wsl_stack.launch.py：检测 + Nav2 + mux + search_manager + web；
#        原 ⑦ mux+search_manager、⑧ web 已并入此 launch）
#        日志：/tmp/bringup.log（launch 总控）+ /tmp/det.log /tmp/nav2.log /tmp/mux.log /tmp/search.log /tmp/web.log
#        随即轮询就绪（最多 90s，每 1s）：
#          - http://127.0.0.1:8000/api/status 返回 200、JSON 可解析且 mode=stop/state=IDLE
#          - 进程存在：cmd_vel_mux.py、search_manager.py、web/server.py、detector_node、
#            Nav2（controller_server/planner_server/bt_navigator/lifecycle_manager/amcl/map_server）
#          - /tmp/det.log 出现本轮新的 "backend ready" 行（检测模型就绪）
#          注意：只要求 Nav2 进程已启动，不等待 Nav2 全部 active——其激活依赖首次
#          initialpose/AMCL，可能在触发任务前一直处于 activating。
#   ⑤ Jetson：bridge（jetson_stack 只开 bridge，cmd_vel_topic=/cmd_vel_mux，日志 /tmp/bridge.log）
#        显式 enable_motion:=true dry_run:=false；轮询确认 bridge_node 进程出现（失败非零退出）
#   ⑥ Jetson：servo（jetson_stack 只开 servo，cmd_topic=/cmd_vel_servo，prime_gait=false，日志 /tmp/servo.log）
#        显式 dry_run:=false；轮询确认 servo_node 进程出现（失败非零退出并停执行端）
#   ⑨ 就绪确认（④ 已用轮询替代固定 sleep 40，仅留 2s 余量）+ 只读检查调试推流 1314 /status
#   ⑩ 清空词表（/target_query 空串；只清词表，不触发搜索）
#
# 关键步骤（WSL 栈启动/就绪超时/bridge/servo 启动）失败会打印 [FAIL] 和日志尾部并以
# 非零退出；清理步骤对不存在的进程/容器仍保持容错。
#
# initialpose 在触发搜索时由 search_manager 用 /utlidar/robot_pose 自动发；
# 航点从 ~/go2/waypoints.txt 自动加载。
#
# ⚠️ ⑤⑥ 仍然带 enable_motion:=true dry_run:=false（与之前一致，会真正使能执行端），
#    启动前确认机器人周围安全、mux 默认 stop。新 bridge 另有 /search/mode 合法授权
#    心跳 + Agile state_code==100 门控（不满足不会 Move）；search_manager 在 IDLE/stop
#    时也会持续发 /search/mode=stop 心跳，所以未触发任务时执行端不会运动。

JETSON_HOST="${JETSON_HOST:-unitree@192.168.123.18}"
JETSON_PASS="${JETSON_PASS:-}"
if [ -z "$JETSON_PASS" ]; then
  echo "请先设置环境变量 JETSON_PASS（Jetson 的 SSH 密码）" >&2
  exit 2
fi
J="$JETSON_HOST"
D="/home/unitree/go2_docker"
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR"
H="$HOME/go2"

# 就绪等待参数（替代原固定 sleep 40；sleep 只作为轮询间隔/小余量）
WSL_READY_TIMEOUT=90      # WSL 全栈就绪最长等待秒数
WSL_POLL_INTERVAL=1       # WSL 就绪轮询间隔（秒）
JETSON_READY_TIMEOUT=30   # bridge/servo 进程出现最长等待秒数

ok()   { echo "[OK] $*"; }
warn() { echo "[WARN] $*"; }
fail() { echo "[FAIL] $*" >&2; }

# ------------------------------------------------------------------ Jetson 辅助
_jetson_has_proc() {
  # bridge_node / servo_node 是 setuptools console_scripts（Python 入口脚本），
  # 按完整安装路径 pgrep -f 匹配（比 pgrep -x 精确，也不依赖解释器/comm 名称）。
  # 模式首字符用 [x] 方括号：远端 bash -c 的命令行里是字面量 [x]...，
  # 不会被自己的 pgrep 匹配到（避免误报已启动）。
  SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "pgrep -f '$1' >/dev/null 2>&1" 2>/dev/null
}

_wait_jetson_proc() {
  local pattern="$1" timeout="$2" t0 now
  t0=$(date +%s)
  while :; do
    _jetson_has_proc "$pattern" && return 0
    now=$(date +%s)
    [ $((now - t0)) -ge "$timeout" ] && return 1
    sleep 1
  done
}

_dump_jetson_diag() {
  local log="$1"
  echo "--- Jetson ${log} 尾部 ---" >&2
  SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "tail -40 '$log' 2>&1" 2>&1 | sed 's/^/  /' >&2
  echo "--- Jetson 相关进程 ---" >&2
  SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "pgrep -af '[r]un_jetson_stack.sh|[b]ridge_node|[s]ervo_node' 2>/dev/null || true" 2>&1 | sed 's/^/  /' >&2
}

_stop_jetson_exec() {
  # 失败时的兜底：避免只起了执行端半边（例如 bridge 已起但 servo 启动失败）
  SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "bash $D/stop_bridge.sh >/dev/null 2>&1; bash $D/stop_servo.sh >/dev/null 2>&1; for p in \$(pgrep -f '[g]o2_bringup jetson_stack.launch.py'); do kill \$p 2>/dev/null; done; pkill -f '[r]un_jetson_stack.sh' 2>/dev/null; true" >/dev/null 2>&1
}

# ------------------------------------------------------------------ WSL 就绪辅助
_has_local_proc() { pgrep -f "$1" >/dev/null 2>&1; }

_wsl_missing_procs() {
  local m=""
  _has_local_proc 'cmd_vel_mux.py' || m="$m cmd_vel_mux.py"
  _has_local_proc 'search_manager.py' || m="$m search_manager.py"
  _has_local_proc 'web/server.py' || m="$m web/server.py"
  _has_local_proc 'lib/go2_detector/detector_node' || m="$m detector_node"
  _has_local_proc 'nav2_controller/controller_server' || m="$m controller_server"
  _has_local_proc 'nav2_planner/planner_server' || m="$m planner_server"
  _has_local_proc 'nav2_bt_navigator/bt_navigator' || m="$m bt_navigator"
  _has_local_proc 'nav2_lifecycle_manager/lifecycle_manager' || m="$m lifecycle_manager"
  _has_local_proc 'nav2_amcl/amcl' || m="$m amcl"
  _has_local_proc 'nav2_map_server/map_server' || m="$m map_server"
  printf '%s' "$m"
}

_api_status_ready() {
  # 0 = /api/status HTTP 200 且 JSON 可解析且 mode=stop、state=IDLE（query 为空也允许）
  local resp code body
  resp=$(curl -s -m 3 -w '\n%{http_code}' http://127.0.0.1:8000/api/status 2>/dev/null) || return 1
  code=${resp##*$'\n'}
  body=${resp%$'\n'*}
  [ "$code" = "200" ] || return 1
  printf '%s' "$body" | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin)
except Exception:
    sys.exit(1)
sys.exit(0 if d.get("mode") == "stop" and d.get("state") == "IDLE" else 1)
' 2>/dev/null
}

_detector_ready_fresh() {
  # 不能把上一轮残留的 "backend ready" 当成本轮就绪：
  # 启动前记录旧行 DET_READY_OLD，要求本轮出现内容不同的新 ready 行
  # （log_router 启动时会清空 /tmp/det.log，新行带新时间戳）。
  local line
  line=$(grep -m1 -F 'backend ready' /tmp/det.log 2>/dev/null)
  [ -n "$line" ] && [ "$line" != "$DET_READY_OLD" ]
}

_dump_wsl_diag() {
  echo "--- /tmp/bringup.log 尾部（30 行）---" >&2
  tail -30 /tmp/bringup.log 2>/dev/null >&2
  echo "--- /tmp/search.log 尾部（20 行）---" >&2
  tail -20 /tmp/search.log 2>/dev/null >&2
  echo "--- /tmp/det.log 尾部（20 行）---" >&2
  tail -20 /tmp/det.log 2>/dev/null >&2
  echo "--- /tmp/nav2.log 尾部（15 行）---" >&2
  tail -15 /tmp/nav2.log 2>/dev/null >&2
  echo "--- /tmp/web.log 尾部（10 行）---" >&2
  tail -10 /tmp/web.log 2>/dev/null >&2
  echo "--- 相关进程 ---" >&2
  pgrep -af 'wsl_stack.launch.py|cmd_vel_mux.py|search_manager.py|web/server.py|detector_node|nav2_controller/controller_server|nav2_bt_navigator/bt_navigator' 2>/dev/null | head -20 >&2 || true
  echo "--- /api/status 原始响应（前 500 字节）---" >&2
  curl -s -m 3 http://127.0.0.1:8000/api/status 2>/dev/null | head -c 500 >&2
  echo >&2
}

_fail_wsl() {
  local reason="$1" missing="$2" elapsed="$3"
  fail "WSL 栈未就绪（等待 ${elapsed}s）：${reason}"
  [ -n "$missing" ] && echo "  未满足项：${missing}" >&2
  _dump_wsl_diag
  fail "不启动 Jetson bridge/servo（先就绪后执行端）；排查后可重试 bash ~/go2/start_search.sh"
  exit 1
}

_api_status_summary() {
  # 只读打印 /api/status 摘要（末尾状态用；失败不改变退出码）
  local resp code body
  resp=$(curl -s -m 3 -w '\n%{http_code}' http://127.0.0.1:8000/api/status 2>/dev/null) || { echo "  （/api/status 不可读）"; return 1; }
  code=${resp##*$'\n'}
  body=${resp%$'\n'*}
  if [ "$code" != "200" ]; then
    echo "  （/api/status HTTP $code）"
    return 1
  fi
  printf '%s' "$body" | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin)
except Exception:
    print("  （/api/status JSON 解析失败）")
    sys.exit(1)
sj = d.get("search_job") or {}
print("  mode=%s state=%s query=%r pose_source=%s search_job=%s" % (
    d.get("mode"), d.get("state"), d.get("query", ""),
    d.get("pose_source", "?"), sj.get("state", "?")))
' 2>/dev/null || return 1
}

# ================================================================== 步骤 ①
echo "===== ① 清理旧进程 ====="
# 旧 wsl_stack 总 launch：它是 setsid nohup 后台起的，bash 非交互后台会把 SIGINT 设为忽略，
# 所以 kill -INT 对 launch 无效；用 SIGTERM 结束 launch（launch 的 SIGTERM 不代收子进程），
# 再按进程名/可执行文件兜底清理所有 WSL 服务进程，保证可重复执行不遗留进程。
for p in $(pgrep -f "go2_bringup wsl_stack.launch.py"); do kill $p 2>/dev/null; done
sleep 2
pkill -9 -f "go2_bringup wsl_stack.launch.py" 2>/dev/null
pkill -9 -f "go2/search_manager.py" 2>/dev/null
pkill -9 -f "cmd_vel_mux.py" 2>/dev/null
for p in $(pgrep -f "web/server.py"); do kill -9 $p 2>/dev/null; done
for p in $(pgrep -f "go2_nav2.launch.py"); do kill $p 2>/dev/null; done
# 检测节点：旧 wsl_start_all/wsl_detector 起的、以及 wsl_stack include 起来的都清掉
for p in $(pgrep -f "go2_detector detector.launch.py"); do kill $p 2>/dev/null; done
pkill -9 -f "go2_detector detector.launch.py" 2>/dev/null
pkill -9 -f "go2_detector/lib/go2_detector/detector_node" 2>/dev/null
pkill -9 -f "wsl_start_all.sh" 2>/dev/null
pkill -9 -f "wsl_detector.sh" 2>/dev/null
sleep 2
for p in $(pgrep -f "nav2_amcl/amcl|nav2_controller/controller_server|nav2_behaviors/behavior_server|nav2_bt_navigator/bt_navigator|nav2_velocity_smoother/velocity_smoother|nav2_planner/planner_server|nav2_map_server/map_server|nav2_lifecycle_manager/lifecycle_manager|nav2_smoother/smoother_server|nav2_waypoint_follower/waypoint_follower"); do
  kill $p 2>/dev/null
done
# Nav2 的 go2_nav2.launch.py 还会 include 驱动/融合/感知节点（robot_state_publisher、
# go2_driver、ekf、go2_perception 等）；总 launch 被 SIGTERM 结束后它们可能变孤儿，这里一并清掉。
for p in $(pgrep -f "robot_state_publisher/robot_state_publisher|robot_localization/ekf_node|go2slam/install/go2_driver/|go2slam/install/go2_perception/|go2_twist_bridge"); do
  kill -9 $p 2>/dev/null
done
sleep 2
# 顺带清掉旧的调试推流容器（若在跑）；③ 会用 jetson_stream.sh 重新起。
# 容器里的 stream_node 杀不到（独立 PID namespace），docker rm -f 才是真正清理。
# 也要清掉旧的 jetson_stack launch（防重复执行残留；方括号避免 pkill -f 匹配到 ssh 命令自身的命令行）。
# 同样地，后台起的 launch 忽略 SIGINT，先 kill（SIGTERM）再兜底 -9；bridge/servo 节点由 stop_*.sh 停。
# 清理步骤保持容错：进程/容器/甚至 Jetson 暂时不可达都不让脚本中断（后续步骤会再检查）。
if ! SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "bash $D/stop_bridge.sh; bash $D/stop_servo.sh; pkill -f '[r]un_jetson_stack.sh' 2>/dev/null; for p in \$(pgrep -f '[g]o2_bringup jetson_stack.launch.py'); do kill \$p 2>/dev/null; done; sleep 1; pkill -9 -f '[g]o2_bringup jetson_stack.launch.py' 2>/dev/null; docker rm -f dbgstream >/dev/null 2>&1 || true" >/dev/null 2>&1; then
  warn "Jetson 旧进程清理命令未成功（可能暂不可达；后续步骤会再次检查）"
fi
ok "清理完毕"

# ================================================================== 步骤 ②
echo "===== ② Jetson 相机（jetson_stack.launch.py 只开相机；参数同 run_cam_compressed.sh）====="
# 旧流程 wsl_start_all.sh：先 pkill -x d435i_node / sleep 1，再起相机并等 8s 看 ready；
# 现在相机由 jetson_stack（经 ~/go2_docker/run_jetson_stack.sh）拉起；WSL 检测节点挪到 ④ 的 wsl_stack。
CAM_READY_LINE=$(SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "pkill -x d435i_node 2>/dev/null; sleep 1; setsid nohup bash $D/run_jetson_stack.sh enable_bridge:=false enable_servo:=false > /tmp/cam_comp.log 2>&1 < /dev/null & sleep 8; grep -E 'ready' /tmp/cam_comp.log | tail -1")
CAM_RC=$?
if [ "$CAM_RC" -ne 0 ]; then
  fail "Jetson 相机启动失败（ssh rc=${CAM_RC}；检查 192.168.123.18 可达性与 sshpass；日志 /tmp/cam_comp.log）"
  exit 1
fi
if [ -n "$CAM_READY_LINE" ]; then
  ok "Jetson 相机已就绪：${CAM_READY_LINE}（日志 /tmp/cam_comp.log）"
else
  warn "8s 内未在 /tmp/cam_comp.log 看到 ready（继续启动；检测可能暂时收不到图像；可 ssh 查看 /tmp/cam_comp.log）"
fi

# ================================================================== 步骤 ③
echo "===== ③ Jetson 调试推流（1314，只推 MJPEG，不发运动指令）====="
# 依赖 ② 起的相机（/d435i/color/image_raw）。jetson_stream.sh 自己会：
#   清旧容器 -> 后台起 dbgstream 容器 -> 最多等 60s 让 /status 返回 200 -> 打印诊断。
# 这里用 setsid nohup 在远端后台调它，不等它结束（它内部的健康等待与 ④ 的就绪轮询重叠），
# 所以不会拖慢启动流程；远端脚本日志 /tmp/stream_health.log，容器日志 /tmp/stream_dbg.log。
# 失败不影响后面的运动链路启动，⑨ 会再查一次 /status 把结果打出来。
if SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "setsid nohup bash $D/jetson_stream.sh > /tmp/stream_health.log 2>&1 < /dev/null &"; then
  ok "已发起调试推流（远端脚本日志 /tmp/stream_health.log，容器日志 /tmp/stream_dbg.log）"
else
  warn "调试推流启动命令失败（不影响运动链路；可 ssh 看 /tmp/stream_health.log 与 /tmp/stream_dbg.log）"
fi

# ================================================================== 步骤 ④
echo "===== ④ WSL 全栈 launch（wsl_stack.launch.py：检测 + Nav2 + 原⑦ mux/search_manager + 原⑧ web）====="
# 环境与原 ④ Nav2 一致，再加 source ~/go2/install（go2_detector/go2_bringup）；
# run_mux/run_search/run_web 自己还会再 source 一遍并切到 ~/go2（与旧行为一致）。
# detector 权重 yolov8s-worldv2.pt 是相对路径，所以 cd ~/go2。
#
# 记录旧 det.log 的 ready 行作为基线：launch 的 log_router 启动时会清空 /tmp/det.log，
# 轮询要求出现“新的” backend ready 行，避免把上一轮旧行当成本轮就绪。
DET_READY_OLD=$(grep -m1 -F 'backend ready' /tmp/det.log 2>/dev/null)
(
  . /opt/ros/humble/setup.bash || exit 1
  . "$HOME/unitree_ros2-master/cyclonedds_ws/install/setup.bash" || exit 1
  . "$HOME/go2slam/install/setup.bash" || exit 1
  . "$HOME/go2/install/setup.bash" || exit 1
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
  export ROS_LOCALHOST_ONLY=0
  cd "$H" || exit 1
  setsid nohup ros2 launch go2_bringup wsl_stack.launch.py \
    > /tmp/bringup.log 2>&1 < /dev/null &
) || {
  fail "WSL 栈启动失败（source 环境或 cd $H 失败）；不启动 Jetson bridge/servo"
  exit 1
}
echo "  已发起（总控 /tmp/bringup.log；检测 /tmp/det.log、Nav2 /tmp/nav2.log、mux /tmp/mux.log、search /tmp/search.log、web /tmp/web.log）"

# ---- ④ 轮询就绪（最多 WSL_READY_TIMEOUT 秒）----
# 判定条件（全部满足才算就绪）：
#   1) http://127.0.0.1:8000/api/status 返回 200、JSON 可解析且 mode=stop / state=IDLE
#      （说明 search_manager/mux/web 已起来且空闲；query 为空也允许）
#   2) 进程存在：cmd_vel_mux.py / search_manager.py / web/server.py / detector_node /
#      Nav2（controller_server、planner_server、bt_navigator、lifecycle_manager、amcl、map_server）
#   3) /tmp/det.log 出现本轮新的 "backend ready" 行（检测模型就绪）
# 注意：不等待 Nav2 全部 active（激活依赖首次 initialpose/AMCL，触发任务前可能一直 activating），
# 只要求 Nav2 进程已启动；等待期间绝不启动 bridge/servo。
echo "--- 等待 WSL 栈就绪（最多 ${WSL_READY_TIMEOUT}s，每 ${WSL_POLL_INTERVAL}s 轮询；期间不启动执行端）---"
WSL_T0=$(date +%s)
WSL_ELAPSED=0
while :; do
  NOW=$(date +%s)
  WSL_ELAPSED=$((NOW - WSL_T0))
  MISSING=""
  _api_status_ready || MISSING="$MISSING api(/api/status 200+JSON+stop/IDLE)"
  MISSING="$MISSING$(_wsl_missing_procs)"
  _detector_ready_fresh || MISSING="$MISSING detector_backend_ready"
  if [ -z "$MISSING" ]; then
    break
  fi
  # launch 进程 5s 后仍不存在 → 视为启动失败（不等满超时）
  if [ "$WSL_ELAPSED" -ge 5 ] && ! _has_local_proc 'go2_bringup wsl_stack.launch.py'; then
    _fail_wsl "wsl_stack launch 进程不存在（可能已异常退出）" "$MISSING" "$WSL_ELAPSED"
  fi
  if [ "$WSL_ELAPSED" -ge "$WSL_READY_TIMEOUT" ]; then
    _fail_wsl "等待就绪超时（${WSL_READY_TIMEOUT}s）" "$MISSING" "$WSL_ELAPSED"
  fi
  sleep "$WSL_POLL_INTERVAL"
done
ok "WSL 栈就绪（耗时 ${WSL_ELAPSED}s）：/api/status=200+JSON mode=stop/state=IDLE；mux/search_manager/web/detector/Nav2 进程在；detector backend ready"

# ================================================================== 步骤 ⑤
echo "===== ⑤ Jetson bridge（jetson_stack.launch.py 只开 bridge；cmd_vel_topic=/cmd_vel_mux）====="
# 【顺序】此时 WSL 栈已就绪（mux/search_manager/web/detector 可用、mode=stop/IDLE），才启动执行端。
# 显式 enable_motion:=true dry_run:=false 保持原行为（会真正使能）；新 bridge 另有
# /search/mode 合法授权心跳 + Agile state_code==100 门槛，不满足不会 Move。
# 启动前确认机器人周围安全、mux 默认 stop。
if ! SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "setsid nohup bash $D/run_jetson_stack.sh enable_camera:=false enable_servo:=false enable_motion:=true dry_run:=false > /tmp/bridge.log 2>&1 < /dev/null &"; then
  fail "Jetson bridge 启动命令失败（ssh 失败或远端无法后台启动；日志 /tmp/bridge.log）"
  exit 1
fi
echo "  已发起 bridge，等待 bridge_node 进程出现（最多 ${JETSON_READY_TIMEOUT}s）..."
if _wait_jetson_proc '[l]ib/go2_bridge/bridge_node' "$JETSON_READY_TIMEOUT"; then
  ok "Jetson bridge_node 已启动（日志 /tmp/bridge.log）"
else
  fail "Jetson bridge 启动失败：${JETSON_READY_TIMEOUT}s 内未看到 bridge_node 进程（日志 /tmp/bridge.log）"
  _dump_jetson_diag /tmp/bridge.log
  _stop_jetson_exec
  fail "已尝试清理 Jetson 执行端；不启动 servo，排查后重试"
  exit 1
fi

# ================================================================== 步骤 ⑥
echo "===== ⑥ Jetson servo（jetson_stack.launch.py 只开 servo；cmd_topic=/cmd_vel_servo，prime_gait=false）====="
# 显式 dry_run:=false 与之前一致；bridge 已在 ⑤ 确认启动。
if ! SSHPASS="$JETSON_PASS" sshpass -e ssh $SSH_OPTS $J "setsid nohup bash $D/run_jetson_stack.sh enable_camera:=false enable_bridge:=false dry_run:=false > /tmp/servo.log 2>&1 < /dev/null &"; then
  fail "Jetson servo 启动命令失败（ssh 失败或远端无法后台启动；日志 /tmp/servo.log）"
  _stop_jetson_exec
  fail "已尝试清理 Jetson 执行端（避免只启动 bridge 半边）"
  exit 1
fi
echo "  已发起 servo，等待 servo_node 进程出现（最多 ${JETSON_READY_TIMEOUT}s）..."
if _wait_jetson_proc '[l]ib/go2_servo/servo_node' "$JETSON_READY_TIMEOUT"; then
  ok "Jetson servo_node 已启动（日志 /tmp/servo.log）"
else
  fail "Jetson servo 启动失败：${JETSON_READY_TIMEOUT}s 内未看到 servo_node 进程（日志 /tmp/servo.log）"
  _dump_jetson_diag /tmp/servo.log
  _stop_jetson_exec
  fail "已尝试停止 Jetson bridge/servo（避免只启动 bridge 半边）；排查后重试"
  exit 1
fi

# ================================================================== 步骤 ⑨
echo "===== ⑨ 就绪确认 + 只读检查调试推流（已用 ④ 的轮询替代原固定 sleep 40）====="
# ④ 已确认 WSL 接口/进程/检测模型就绪，⑤⑥ 已确认 bridge_node/servo_node 启动；
# 这里只留 2s 小余量让刚起的节点稳定，然后只读检查 1314，失败只提示不中断启动。
sleep 2
# 顺带确认 ③ 的调试推流是否健康：只读 /status，最多等 3s，失败只提示不中断启动。
_STREAM_CODE=$(curl -s -o /dev/null -w '%{http_code}' --max-time 3 \
  http://192.168.123.18:1314/status 2>/dev/null)
echo "--- 调试推流 1314 /status: HTTP ${_STREAM_CODE:-000}（失败可 ssh 看 /tmp/stream_health.log 与 /tmp/stream_dbg.log）---"

# ================================================================== 步骤 ⑩
echo "===== ⑩ 清空词表（等前端注入）====="
# 注意：空 /target_query 只清词表，不触发搜索（触发只认 /search/trigger）
(
  . /opt/ros/humble/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
  export ROS_LOCALHOST_ONLY=0
  timeout 5 ros2 topic pub --once /target_query std_msgs/msg/String "{}" >/dev/null 2>&1
)
echo "  词表已清空（不会触发搜索；等前端/语音注入词表 + 显式触发）"

echo
echo "===== 状态 ====="
echo "--- mux ---"
tail -2 /tmp/mux.log 2>/dev/null
echo "--- search_manager ---"
tail -4 /tmp/search.log 2>/dev/null
echo "--- /api/status 摘要 ---"
_api_status_summary || true
echo
echo "===== 就绪（不会自动发语音/触发搜索）====="
echo "  浏览器: http://192.168.123.20:8000"
echo "  在网页里注入词表 / 点「触发搜索」（用 box.wav）"

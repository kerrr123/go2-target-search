# go2_bringup

Go2「语音指令目标搜索」的分层 bringup launch 包。把原来 `scripts/start_search.sh`
里的 bash 编排拆成两台机器各一个 launch，`start_search.sh` 只做薄总入口（清理 →
Jetson 拉起相机/推流 → WSL 拉起全栈并轮询就绪 → 就绪后才拉起 Jetson bridge/servo →
只读检查 → 清词表）。本包只负责 launch/日志路由，业务节点逻辑在各自包（节点侧的安全门控
与参数见各节点 README 与 launch 默认值）。

## 分层设计（为什么不能合成一个 launch）

项目跨两台机器 + 两个 ROS 版本：

| 机器 | ROS | 进程 | launch |
|---|---|---|---|
| WSL（192.168.123.20） | Humble | go2_detector、Nav2（go2_navigation2）、cmd_vel_mux、search_manager、web(8000) | `wsl_stack.launch.py` |
| Jetson（192.168.123.18） | Foxy | d435i_camera、go2_bridge、go2_servo（+ 调试推流 1314 仍由 `jetson_stream.sh` 的 docker 容器负责） | `jetson_stack.launch.py` |

launch 只能管本机进程，且 Humble/Foxy 不能混在一个 ROS 上下文里，所以必须两个 launch；
`start_search.sh` 通过 `ssh + run_jetson_stack.sh` 拉起 Jetson 栈，通过 `ros2 launch`
拉起 WSL 栈。

## 文件

- `launch/wsl_stack.launch.py`：WSL 全栈。
  - `IncludeLaunchDescription` 已安装的 `go2_detector` / `detector.launch.py`（参数与原
    `wsl_detector.sh` 逐项一致；`PYTHONPATH` 里加 `~/go2/venv/lib/python3.10/site-packages`
    仅作用于 detector，系统解释器 + rclpy 不变）。
  - `IncludeLaunchDescription` 已安装的 `go2_navigation2` / `go2_nav2.launch.py`
    （`enable_twist_bridge:=false use_nav2_rviz:=false` 不变）。
  - `ExecuteProcess` 调用部署目录里原有的 `run_mux.sh` / `run_search.sh` / `run_web.sh`
    （wrapper 内部 source Humble + `~/go2/install` + RMW/CycloneDDS 环境并 `exec python3`，
    行为与原脚本一致）。
- `launch/jetson_stack.launch.py`：Jetson 全栈。
  - 相机：直接起 `d435i_camera/d435i_node`，参数与 `run_cam_compressed.sh` 完全一致
    （`publish_compressed=true compressed_every_n=1 jpeg_quality=80
    qos_reliability=best_effort fps=15 publish_rate=15.0`）。
    *为什么不 include `d435i.launch.py`*：该 launch 只暴露 width/height/fps/topic_prefix/
    enable_depth/publish_compressed，没有 `compressed_every_n`/`jpeg_quality`/
    `qos_reliability`/`publish_rate`；include 它只能得到每 10 帧压一张、reliable QoS，
    和现有压缩流行为不一致。为了不改 `src/d435i_camera/**` 又保持逐项一致，改为在
    `jetson_stack` 里起同一个 `d435i_node` 可执行文件并传同样参数（节点名 `d435i_camera`）。
  - `IncludeLaunchDescription` 已安装的 `go2_bridge` / `bridge.launch.py`
    （`enable_motion` / `dry_run` / `cmd_vel_topic=/cmd_vel_mux` / `max_vyaw=1.2` / `soft_start_sec=0.1`）。
  - `IncludeLaunchDescription` 已安装的 `go2_servo` / `servo.launch.py`
    （`enable=true dry_run enable_approach=true prime_gait=false cmd_topic=/cmd_vel_servo
    kp_v=0.8 max_vx=0.32 min_vx=0.28 standoff_m=0.6 arrive_band=0.1 min_distance_m=0.55`）。
    H-06：`min_distance_m` 由 0.45 收紧到 0.55（= 节点默认，仍 `< standoff_m=0.6`）；理由见下。
  - 前置环境由 `scripts/run_jetson_stack.sh` 负责（部署在 Jetson
    `~/go2_docker/run_jetson_stack.sh`）：Foxy + unitree_ros2 setup + `dds_env.sh`
    （eth0、无 `<Peers>`）+ `~/go2dev/ws/install`，与 `run_bridge.sh`/`run_servo.sh` 顺序一致。
  - 默认参数安全：`enable_motion=false`、`dry_run=true`（与 bridge/servo 节点自身默认一致），
    直接运行只打印、不使能运动；真正使能必须显式 `enable_motion:=true dry_run:=false`
    （`start_search.sh` ⑤⑥ 显式传）。`enable_camera/enable_bridge/enable_servo` 默认仍为 true。
- `go2_bringup/log_router.py`：WSL 栈的按服务日志分流（见下）。
- 包装脚本（仓库 `scripts/`，部署到 WSL `~/go2/` 或 Jetson `~/go2_docker/`）：
  - `run_wsl_stack.sh`：手动在 WSL 上 source 全套环境后 `exec ros2 launch go2_bringup wsl_stack.launch.py "$@"`。
  - `run_jetson_stack.sh`：手动在 Jetson 上 source 全套 Foxy 环境后 `exec ros2 launch go2_bringup jetson_stack.launch.py "$@"`。
  - `start_search.sh`：薄总入口（见下）。

## 启动参数

### wsl_stack.launch.py（默认 = 现状全开）

| 参数 | 默认 | 说明 |
|---|---|---|
| `enable_detector` | `true` | include go2_detector |
| `enable_nav2` | `true` | include go2_navigation2（twist bridge / RViz 关闭） |
| `enable_mux` | `true` | 起 `run_mux.sh` |
| `enable_search` | `true` | 起 `run_search.sh` |
| `enable_web` | `true` | 起 `run_web.sh`（端口走 `GO2_WEB_PORT`，默认 8000） |
| `go2_home` | `~/go2` | 部署目录 |
| `detector_log` / `nav2_log` / `mux_log` / `search_log` / `web_log` | `/tmp/det.log` `/tmp/nav2.log` `/tmp/mux.log` `/tmp/search.log` `/tmp/web.log` | 各服务日志文件 |
| `detector_target_height_m` | `0.12` | 单目测距假设的目标真实高度（m）；默认 0.12 保持当前纸箱任务行为，杯子约 0.095。`d = focal_py * target_height_m / box_h_px`；换目标必须同步，否则真实停距偏差；单目测距约 ±15% 误差，现场标定后再调 |

### jetson_stack.launch.py（默认安全：只打印、不使能运动）

| 参数 | 默认 | 说明 |
|---|---|---|
| `enable_camera` | `true` | d435i 相机压缩流 |
| `enable_bridge` | `true` | include go2_bridge（默认 disarmed/dry_run，不使能运动） |
| `enable_servo` | `true` | include go2_servo（默认 dry_run，只打印） |
| `enable_motion` | `false` | bridge 的 enable_motion；真正使能需显式 `true` |
| `dry_run` | `true` | bridge/servo 共用；真正使能需显式 `false` |

安全提示：默认与 bridge/servo 节点自身默认一致（`enable_motion=false dry_run=true`），
直接 `ros2 launch go2_bringup jetson_stack.launch.py` 只启动节点、只打印，不会使能运动。
真正使能必须显式 `enable_motion:=true dry_run:=false`——`start_search.sh` ⑤⑥ 正是显式传
这两个参数（保持原行为）。只验证/调试时保持默认即可，或
`enable_bridge:=false enable_servo:=false`（只看相机）。

> 2026-12-15 二轮后两节点内部另有授权门控（本轮 H-09 后 launch 默认也已改为安全值）：`go2_bridge`
> 默认 disarmed，需 `/search/mode` 心跳（nav/scan/servo，1.5 s 内）且 `/sportmodestate`
> 的 `error_code==100`（Agile，1.0 s 新鲜）才允许 Move；`go2_servo` 仅 `/search/mode=servo`
> 授权（1.5 s），`prime_gait` 默认已改为 **false**。`start_search.sh` 起的 search_manager
> 会每 0.2 s 发 `/search/mode`，所以真正使能后仍会被授权——**启动前必须确认真机
> `state_code=100`（当前为 1001 Damping，bridge 会拒绝 Move）、旁边有人、遥控器在手**。

### C-08 / H-05 / H-06 / H-07 软件实现（真机实测待做）

- **H-07 健康门（go2_bridge）**：实测 Jetson 上 `/lf/lowstate` 与 `/lowstate` 均为
  `unitree_go/LowState`（各 2 个发布者）。字段：`bms_state.soc`（%）、
  `bms_state.bq_ntc[2]`/`mcu_ntc[2]`（°C）、`motor_state[20].temperature`（°C）、
  `imu_state.rpy[3]`（弧度）/`quaternion[4]`。bridge 默认 `require_health_state=true`，
  要求 2.0s 内健康数据有效、SOC>=20%、BMS 温度<=55°C、电机温度<=75°C、|roll|/|pitch|<45°
  （持续 0.5s 才判倾倒）；不满足/收不到 → 立即 disarm 并锁存 `_health_fault`，需
  `/search/reset`。**启动后收不到健康数据会禁止运动（fail-safe）**。
- **H-05 前进避障（go2_servo）**：实测 Jetson 上 `/scan` 为 `sensor_msgs/LaserScan`，
  2 个发布者（unitree 雷达 bare DDS 与 `pointcloud_to_laserscan_node`），
  `angle_min=-3.14 angle_max=3.14 angle_increment≈0.0087 range_max=10.0`。servo 默认
  `require_clear_scan=true`：`/scan` 缺失/过期(1.0s)/前方 ±30° 扇区最小有效距离 <0.55m
  → 强制 `vx=0`（不影响 wz）；`require_clear_scan=false` 可旁路。真实避障效果待真机验证。
- **H-06 测距/停距一致性**：`wsl_stack.launch.py` 新增 `detector_target_height_m`（默认
  0.12 保持当前纸箱任务；杯子约 0.095），`DETECTOR_ARGS` 的 `target_height_m` 用它；
  `jetson_stack.launch.py` 的 servo `min_distance_m` 从 0.45 收紧到 0.55
  （节点默认，仍 < standoff_m 0.6）。单目测距公式
  `d = focal_py * target_height_m / box_h_px`，估计距离受目标高度假设影响（0.12 vs
  杯子真实 0.095 → 估计偏大约 26%），再叠加约 ±15% 单目误差，原 0.45 原始估计停距时
  真实距离可能约 0.31–0.42m；`min_distance_m` 是“原始估计停距”，实际停距需现场标定。
- **C-08 空闲释放（go2_bridge）**：armed 且已夺权时连续 `idle_release_sec=1.0s` 无非零
  新 cmd → 归还一次 `SwitchJoystick(1027,data:false)` 并停止周期 1027；新非零 cmd 且
  arm 心跳/state/健康门通过时先重新 claim 再 Move。正常退出/SIGINT/SIGTERM 走
  `shutdown()`（3 次 StopMove + 归还）；**SIGKILL/断电/主机崩溃/无线完全失联无法覆盖，
  必须依赖硬件急停/遥控器优先**——这部分及实际停距、避障效果、健康阈值需真机实测。

## 日志约定（前端 /api/logs 不破坏）

`scripts/web/server.py` 固定读 `/tmp/search.log`、`/tmp/mux.log`、`/tmp/det.log`、
`/tmp/nav2.log`、`/tmp/web.log`。改成 launch 后仍保持这些路径：

- 为什么需要 `log_router.py`：detector / Nav2 通过 `IncludeLaunchDescription` 包含进来，
  它们节点里的 `output='screen'` 都走父 launch 唯一的 screen handler（写父进程 stdout），
  launch 没有「按 include 分别重定向到文件」的能力。`install_log_router()` 在 launch 启动时
  把 `launch.logging.launch_config.screen_handler` 换成按进程名分流到文件的 handler：
  logger 名 `<进程名>-<序号>-stdout/-stderr` 去掉后缀/序号后匹配路由
  （`detector_node`→det.log、`cmd_vel_mux`→mux.log、`search_manager`→search.log、
  `web_server`→web.log；其余 → nav2.log）。日志文件在 launch 启动时清空，等价原 `>` 重定向。
  launch 顶层 logger 在替换前已创建，仍写父进程 stdout，由 start_search 重定向到
  `/tmp/bringup.log`（总控日志，新增文件，不影响前端）。
- Jetson 侧不使用 router：`start_search.sh` 按步骤用 shell 重定向到原路径
  `/tmp/cam_comp.log`、`/tmp/bridge.log`、`/tmp/servo.log`；调试推流仍是
  `/tmp/stream_health.log` 与容器内 `/tmp/stream_dbg.log`。
- 与旧行为的小差异：旧 `mux/search/web` 日志是 wrapper 直接 `>` 文件；现在由 launch 捕获
  后经 router 写入（多一层 launch 的 `[进程名-序号]` 前缀由 `output_format='{line}'` 去掉，
  仍可能带 launch 启停的 `[INFO] [name]: ...` 行）。detector/Nav2 日志格式保持原样
  （`[detector_node-1] ...` / `[节点-序号] ...`）。

## 使用

WSL（或 `run_wsl_stack.sh`，它负责 source 环境并 `cd ~/go2`）：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/unitree_ros2-master/cyclonedds_ws/install/setup.bash"
source "$HOME/go2slam/install/setup.bash"
source "$HOME/go2/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
export ROS_LOCALHOST_ONLY=0
cd "$HOME/go2"
ros2 launch go2_bringup wsl_stack.launch.py            # Ctrl-C 优雅收尾全部 WSL 服务
```

Jetson（默认安全：不显式传 `enable_motion:=true dry_run:=false` 时只打印、不使能运动；
**确认安全且需要使能执行端时才显式加这两个参数**）：

```bash
bash ~/go2_docker/run_jetson_stack.sh enable_bridge:=false enable_servo:=false   # 只相机
bash ~/go2_docker/run_jetson_stack.sh enable_camera:=false enable_servo:=false   # 只 bridge（默认不使能）
bash ~/go2_docker/run_jetson_stack.sh enable_camera:=false enable_bridge:=false  # 只 servo（默认不使能）
bash ~/go2_docker/run_jetson_stack.sh enable_camera:=false enable_servo:=false \
  enable_motion:=true dry_run:=false                                              # 真使能 bridge（确认安全）
```

`start_search.sh` 的启动流程变成（顺序：先起服务 → 轮询等就绪 → 只读验证 → 最后才起执行端）：

1. ① 清理：先 `kill`（SIGTERM）旧 `wsl_stack` 总 launch —— 它由 `setsid nohup ... &`
   在非交互后台启动，bash 会把 SIGINT 设成忽略，`kill -INT` 对 launch 无效；launch 的
   SIGTERM 不代收子进程，所以紧接着按进程名/可执行文件兜底清 search/mux/web/detector/nav2，
   以及 `go2_nav2.launch.py` 里 include 的 robot_state_publisher / go2_driver / ekf /
   go2_perception 等孤儿节点。ssh Jetson 跑 `stop_bridge.sh`/`stop_servo.sh`、清旧
   `jetson_stack` launch（同样先 SIGTERM 再 -9；`pkill -f` 用 `[g]`/`[r]` 方括号避免匹配 ssh
   自己的命令行）、`docker rm -f dbgstream`。清理步骤保持容错（进程/容器/Jetson 暂不可达不中断）。
2. ② Jetson 相机（`run_jetson_stack.sh enable_bridge:=false enable_servo:=false > /tmp/cam_comp.log`，
   先 `pkill -x d435i_node`、等 8s 看 `ready`；ssh 失败则 `[FAIL]` 非零退出）。
3. ③ Jetson 调试推流（`jetson_stream.sh`，与旧一致，注意 ① 会清 dbgstream；失败只提示不中断）。
4. ④ WSL 全栈 `ros2 launch go2_bringup wsl_stack.launch.py > /tmp/bringup.log`（含原 ②的检测、
   原 ④Nav2、原 ⑦mux+search_manager、原 ⑧web；日志路径不变）。
5. ④ 后轮询 WSL 就绪（最多 90s、每 1s；替代原固定 `sleep 40`）：
   - `http://127.0.0.1:8000/api/status` 返回 200、JSON 可解析且 `mode=stop`、`state=IDLE`
     （`query` 为空也允许）；
   - 进程存在：`cmd_vel_mux.py`、`search_manager.py`、`web/server.py`、`detector_node`，
     以及 Nav2 的 `controller_server`/`planner_server`/`bt_navigator`/`lifecycle_manager`/`amcl`/`map_server`；
   - `/tmp/det.log` 出现**本轮新的** `backend ready` 行（记录旧行基线，避免误认上一轮残留）；
   - **不等待 Nav2 全部 active**（激活依赖首次 initialpose/AMCL，触发前可能一直 activating）；
   - 超时或 `wsl_stack` launch 进程异常退出：打印 `/tmp/bringup.log`、`/tmp/search.log`、
     `/tmp/det.log` 等尾部并 `[FAIL]` 非零退出，**期间及失败时绝不启动 bridge/servo**。
6. ⑤ Jetson bridge（只开 bridge，显式 `enable_motion:=true dry_run:=false`，日志 `/tmp/bridge.log`），
   轮询确认远端 `bridge_node` 进程出现（最多 30s）；失败打印日志尾部、清理执行端并非零退出。
7. ⑥ Jetson servo（只开 servo，显式 `dry_run:=false`，日志 `/tmp/servo.log`），
   轮询确认远端 `servo_node` 进程出现（最多 30s）；失败打印日志尾部、停止已起执行端并非零退出。
8. ⑨ 去掉固定 `sleep 40`（由 ④ 的轮询替代，仅留 2s 余量）+ 只读查 1314 `/status`；
   ⑩ `ros2 topic pub --once /target_query std_msgs/msg/String "{}"` 清词表（只清不触发，保持原样），
   最后打印 `/tmp/mux.log`、`/tmp/search.log` 和 `/api/status` 摘要。

关于优雅退出：在终端前台手动 `ros2 launch go2_bringup wsl_stack.launch.py` 时 Ctrl-C（SIGINT）
会由 launch 转发给所有节点并等待退出；`start_search.sh` 后台拉起时 SIGINT 被忽略，所以它
的 ① 用「SIGTERM launch + 按名兜底 kill」保证下次启动前清理干净。

注意：⑤⑥ 里 `enable_motion:=true dry_run:=false` 与原脚本一致，**会真正使能执行端**；
脚本在 WSL 就绪检查通过后才启动 ⑤⑥，启动前仍应确认机器人周围安全、mux 处于 stop（默认）。检测参数目前从
`wsl_detector.sh` 复制到 `wsl_stack.launch.py` 的 `DETECTOR_ARGS`，换目标/阈值时要一起改，
或改回用 `wsl_detector.sh` 的单一来源（后续可做）。

## 部署与构建（已实际执行）

> 以下是首次手动部署记录；日常请用仓库的 `scripts/deploy_sync.sh`（默认 dry-run 只读，
> `--apply` 才写入并构建；`--only bringup` 同时处理 WSL 与 Jetson 的 `go2_bringup`，
> `--only jetson` 处理 Jetson 6 包 + 脚本白名单；不启停任何服务）。

```bash
# WSL（Humble）
rsync -a --exclude '__pycache__' /mnt/d/project/ros/go2/src/go2_bringup/ ~/go2/src/go2_bringup/
cp /mnt/d/project/ros/go2/scripts/start_search.sh /mnt/d/project/ros/go2/scripts/run_wsl_stack.sh ~/go2/
cd ~/go2 && source /opt/ros/humble/setup.bash
colcon build --packages-select go2_bringup --base-paths src

# Jetson（Foxy）
rsync -a --exclude '__pycache__' /mnt/d/project/ros/go2/src/go2_bringup/ \
  unitree@192.168.123.18:~/go2dev/ws/src/go2_bringup/
scp /mnt/d/project/ros/go2/scripts/run_jetson_stack.sh unitree@192.168.123.18:~/go2_docker/run_jetson_stack.sh
# Jetson 上：
cd ~/go2dev/ws && source /opt/ros/foxy/setup.bash && colcon build --packages-select go2_bringup --base-paths src
```

验证（不启动执行端、不触发搜索）：

```bash
ros2 launch go2_bringup wsl_stack.launch.py --show-args
ros2 launch go2_bringup jetson_stack.launch.py --show-args
bash -n scripts/start_search.sh scripts/run_wsl_stack.sh scripts/run_jetson_stack.sh
python3 -m py_compile src/go2_bringup/launch/*.launch.py src/go2_bringup/go2_bringup/*.py
```

## 已知注意点 / 未做

- Jetson 侧 `jetson_stack.launch.py` 已 `colcon build`、`--show-args` 验证，并用
  `enable_bridge:=false enable_servo:=false`（只相机）**实际运行过**（D435i ready、detector
  frames 递增、无 bridge/servo）；**bridge/servo 经新 launch 尚未实际使能运行**（参数与
  `--show-args` 已核对；当前安全起见未启动）。
- `scripts/deploy_sync.sh` 已支持 `bringup` 范围与 Jetson 6 包（含 `go2_bringup`）以及
  `run_jetson_stack.sh`/`run_wsl_stack.sh`；新增的 `go2_bringup` 文件需先 `git add` 才会进同步清单。
  日常部署推荐：`bash scripts/deploy_sync.sh --only bringup --apply`（或 `--apply` 全量）。
- 相机从 `d435i.launch.py` 改为直接 `Node(d435i_node)` 的说明见上（行为参数逐项一致）。
- 2026-12-15 安全整改（H-09/H-12）：`jetson_stack.launch.py` 默认改为
  `enable_motion=false dry_run=true`（与 bridge/servo 节点默认一致；`start_search.sh` ⑤⑥ 仍显式
  `enable_motion:=true dry_run:=false`，保持真实使能行为）；`start_search.sh` 去掉固定 `sleep 40`，
  改为 WSL 就绪轮询（最多 90s：`/api/status` 200+JSON+stop/IDLE、mux/search_manager/web/detector/Nav2
  进程、`/tmp/det.log` 新一轮 `backend ready`；不等 Nav2 全 active），就绪后才起 bridge/servo 并分别
  轮询 `bridge_node`/`servo_node`（各最多 30s），关键步骤失败打印 `[FAIL]` 日志尾部并非零退出。
  新 bridge 的 `/search/mode` 授权心跳与 Agile `state_code==100` 校验由节点自身（并发改动）负责，
  本 launch 只显式传 `enable_motion`/`dry_run`，与节点默认兼容。
- `start_search.sh` 的清理新增了旧 `wsl_stack`/detector/`jetson_stack` 的兜底清理，
  保证可重复执行不遗留进程；Jetson 侧 ssh 远程 `pkill -f` 用 `[g]o2_bringup ...` 方括号写法，
  避免匹配到 ssh 命令自身。
- WSL 侧 `wsl_stack.launch.py` 实际运行验证：5 个日志文件有内容、`/api/status`=stop/IDLE、
  `query=''`、`search_job=idle`、`target_query.txt` 0 字节（2026-12-15）。
- WSL 侧 2026-12-15 二轮后 `/api/status` 另有 `pose_source`（amcl/lidar/none）与 `progress`
  （来自 `/search/progress`）；执行端 bridge/servo 的新安全状态机只做了 `dry_run` 单节点验证，
  **bridge/servo 经新 launch 尚未真实使能运行**（当前停止；当前真机 `state_code=1001` 非 Agile）。

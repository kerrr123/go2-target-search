# Go2 语言指令目标搜索

基于 Unitree Go2、ROS 2、YOLO-World 与 Nav2 的语言指令目标搜索系统。用户输入“找红色的杯子”等指令，系统将语音转换为目标词表，通过相机检测目标，结合导航与视觉伺服接近目标，并在目标前完成停靠；Web 控制台提供语音输入、任务控制、实时画面与状态展示。

## 功能特性

- **语音/文本目标指令**：中文语音识别后转换为检测词表，支持网页录音、音频上传和命令行输入。
- **开放词汇目标检测**：YOLO-World 在 GPU 主机运行，输出 `/target/state`（目标标签、置信度、画面偏移与估计距离）。
- **多种搜索方式**：Nav2 路点巡航 + 原地扫视，以及不依赖导航的视野内逼近 + 原地扫视。
- **视觉伺服**：根据目标位置转向与接近，支持停距、到达区间与前方避障约束。
- **Web 控制台**：任务触发、搜索方式切换、语音上传、实时检测画面、地图与航点、任务进度、服务状态、日志和急停/复位。
- **分层启动与部署**：WSL/Jetson 各自 launch，统一的部署同步脚本；默认 launch 为只打印模式，显式启用后才下发运动指令。
- **安全控制**：运动授权心跳、Agile 状态校验、健康检查、急停锁存与复位、命令超时归零。
- **自动化测试**：覆盖目标状态机、Web 后端、速度仲裁、检测过滤、运动桥与视觉伺服的本地回归测试。

## 系统架构

系统分布在两台主机上：感知、导航与 Web 运行在带 GPU 的 WSL/Linux 主机，相机采集与运动执行运行在 Go2 随附的 Jetson 上。两者通过 ROS 2 DDS 经 `eth0` 通信。

```text
Jetson（Ubuntu 20.04 / ROS 2 Foxy）              WSL / Linux（Ubuntu 22.04 / ROS 2 Humble，GPU）
├─ d435i_camera        相机 15 fps 压缩流 ─────→ go2_detector（YOLO-World）
├─ go2_debug_stream    :1314 MJPEG 推流           ├─→ /target/state
├─ go2_servo           /target/state → /cmd_vel_servo   ├─→ go2_servo（跨机）
└─ go2_bridge          /cmd_vel_mux → /api/sport/request ├─→ search_manager
                                                       ├─→ web :8000（Flask）
                                                       └─→ Nav2（go2_navigation2）
command flow:
  Nav2 → /cmd_vel_nav ─┐
  servo → /cmd_vel_servo ─┼→ cmd_vel_mux → /cmd_vel_mux → go2_bridge → Go2 sport API
  search_manager → /cmd_vel_scan ─┘
  search_manager → /search/mode（0.2 s 授权心跳）→ cmd_vel_mux / go2_bridge / go2_servo
```

关键设计：

- **感知/执行分离**：Jetson 内存有限，检测在 WSL 的 GPU 上运行；Jetson 负责相机、伺服和运动桥。
- **统一速度仲裁**：Nav2、视觉伺服、搜索扫视分别发布到独立话题，由 `cmd_vel_mux` 选择唯一来源，再交给 `go2_bridge`。
- **授权与安全门**：运动桥默认 `enable_motion=false`、`dry_run=true`；只有在授权心跳、Agile 状态与健康检查通过后才允许运动。
- **急停锁存**：`/search/abort` 会锁存急停并停止输出，需要显式 `/search/reset` 复位后才能再次触发。
- **AMCL 位姿**：规划路径使用 `/amcl_pose`（map 坐标系）；`/utlidar/robot_pose` 仅用于发送 `/initialpose` 的初始猜测。

交互架构图见 [docs/architecture/go2-architecture.html](docs/architecture/go2-architecture.html)。

## 仓库结构

```text
go2-target-search/
├─ src/
│  ├─ go2_interfaces/       Target 消息定义
│  ├─ d435i_camera/         D435i 相机节点（Jetson）
│  ├─ go2_detector/         开放词汇检测、过滤与距离估计（WSL）
│  ├─ go2_debug_stream/     调试 MJPEG 推流（Jetson）
│  ├─ go2_servo/            视觉伺服（Jetson）
│  ├─ go2_bridge/           运动桥与安全控制（Jetson）
│  └─ go2_bringup/          WSL/Jetson 分层 launch
├─ scripts/                 启动、搜索管理、速度仲裁、语音、部署与 Web 服务
├─ tests/                   本地回归测试
├─ docs/architecture/       交互式架构图
└─ README.md
```

### ROS 2 包

| 包 | 运行位置 | 作用 |
| --- | --- | --- |
| `go2_interfaces` | 两侧 | `Target.msg`：检测结果接口 |
| `d435i_camera` | Jetson | D435i 取帧，发布图像与压缩流 |
| `go2_detector` | WSL / GPU | 开放词汇检测、稳定过滤、估计目标偏移与距离 |
| `go2_debug_stream` | Jetson | 浏览器可视化目标画面（`/`、`/stream`、`/snapshot`、`/status`） |
| `go2_servo` | Jetson | 目标跟踪与接近，输出 `/cmd_vel_servo` |
| `go2_bridge` | Jetson | `/cmd_vel_mux` → Unitree sport API，限幅、超时归零、授权与急停 |
| `go2_bringup` | 两侧 | 启动相机、检测、Nav2、搜索、Web 与执行节点 |

`go2_navigation2` 及外部 `go2slam` 工作区需要单独准备，由 `go2_bringup` 的 WSL launch 引入。Unitree ROS 2 SDK（`unitree_ros2-master`）、模型权重、构建产物与本地运行目录不随仓库提供。

### 常用脚本

| 脚本 | 作用 |
| --- | --- |
| `scripts/start_search.sh` | 一键启动：清理旧进程 → 相机 → 推流 → WSL 全栈 → 就绪检查 → 启动运动桥与伺服 |
| `scripts/run_wsl_stack.sh` | 手动启动 WSL 全栈（默认只打印运动指令） |
| `scripts/run_jetson_stack.sh` | 手动启动 Jetson 相机/运动桥/伺服（默认只打印运动指令） |
| `scripts/search_manager.py` | 搜索任务状态机、进度上报、搜索选项、急停与复位 |
| `scripts/cmd_vel_mux.py` | 三路速度仲裁与授权超时保护 |
| `scripts/query.sh` / `query_send.py` | 文本指令 → 目标词表；`--inject` 只注入不触发 |
| `scripts/voice.sh` / `voice.py` | 语音识别 → 词表 → 触发搜索 |
| `scripts/deploy_sync.sh` | 按 `git ls-files` 同步代码并构建；默认 dry-run，`--apply` 才写入 |
| `scripts/web/` | Web 后端、前端单页与接口文档 [API.md](scripts/web/API.md) |

## 环境要求

| 组件 | 要求 |
| --- | --- |
| 机器人 | Unitree Go2，DDS 通过 `eth0` 连接，具备运动控制与状态话题 |
| Jetson | Ubuntu 20.04、ROS 2 Foxy、Unitree ROS 2 SDK、D435i 相机与 `pyrealsense2` |
| WSL / Linux | Ubuntu 22.04、ROS 2 Humble、Python 3.10、NVIDIA GPU |
| 感知依赖 | `ultralytics` + YOLO-World / CLIP 权重、`numpy`、OpenCV |
| 服务与测试 | Flask、`pytest`、`PyAV`（语音，可选）、`faster-whisper`（语音，可选） |
| 外部工作区 | `~/go2slam` 中的 `go2_navigation2`（Nav2）、`~/unitree_ros2-master` |
| 调试推流 | Docker 镜像 `go2/dev:v4`（可选；不影响核心控制链路） |

> 脚本中的 `JETSON_HOST`、`JETSON_PASS` 与网络地址请按实际环境修改或通过环境变量设置；请勿把凭据提交到仓库。项目默认使用示例网段的地址，跨机通信前请确认 WSL 与 Jetson 处于同一可达网络。

## 快速开始

### 1. 获取代码

```bash
git clone https://github.com/kerrr123/go2-target-search.git ~/go2
cd ~/go2
```

`~/go2` 是 WSL 侧的工作目录；Jetson 侧的 ROS 工作空间为 `~/go2dev/ws`，脚本目录为 `~/go2_docker`。

### 2. 配置 SSH 与网络

```bash
export JETSON_HOST="unitree@<JETSON_IP>"
export JETSON_PASS="<SSH_PASSWORD>"
```

同步与一键启动脚本通过 `JETSON_HOST` / `JETSON_PASS` 访问 Jetson；DDS 网络接口与机器人地址按 `scripts/env.sh`、`scripts/dds_env.sh` 及 `CYCLONEDDS_URI` 配置，确保 WSL 与 Jetson 使用一致的 CycloneDDS 配置。优先使用 `eth0`：机器人 ddsrouter 将 sport API 暴露在 `eth0` 上。

### 3. 准备外部依赖与构建

- WSL：安装 ROS 2 Humble、Unitree ROS 2 SDK 与外部 `go2slam`/`go2_navigation2`，准备 YOLO-World 权重与 Python 虚拟环境。
- Jetson：安装 ROS 2 Foxy、Unitree ROS 2 SDK、`librealsense2`/`pyrealsense2`；如需调试推流，准备 `go2/dev:v4` 镜像。

也可以使用部署同步脚本自动分发并构建：

```bash
# 先查看帮助与 dry-run 输出
bash scripts/deploy_sync.sh --help
bash scripts/deploy_sync.sh --only all

# 确认后同步并构建
bash scripts/deploy_sync.sh --only all --apply
```

手动构建示例：

```bash
# WSL（ROS 2 Humble）
source /opt/ros/humble/setup.bash
cd ~/go2
colcon build --symlink-install --packages-select go2_interfaces go2_detector go2_bringup

# Jetson（ROS 2 Foxy）
source /opt/ros/foxy/setup.bash
cd ~/go2dev/ws
colcon build --packages-select go2_interfaces d435i_camera go2_debug_stream go2_bridge go2_servo go2_bringup
```

详细编译与话题说明见 [src/d435i_camera/README.md](src/d435i_camera/README.md)、[src/go2_detector/README.md](src/go2_detector/README.md)、[src/go2_bridge/README.md](src/go2_bridge/README.md)、[src/go2_servo/README.md](src/go2_servo/README.md)、[src/go2_bringup/README.md](src/go2_bringup/README.md)。

### 4. 启动搜索

启动前确认机器人周围无遮挡、遥控器在手，并确认机器人处于 Agile 状态（`state_code=100`），且 Jetson 上没有其他正在运行的运动控制程序：

```bash
python3 ~/go2_docker/check_go2_state.py
bash ~/go2/start_search.sh
```

`start_search.sh` 会依次启动相机、调试推流、WSL 全栈、就绪检查、运动桥与视觉伺服；详细阶段与失败处理见脚本头部说明。

浏览器打开 `http://<WSL_IP>:8000`（或 `localhost:8000`）即可使用 Web 控制台：

- 触发搜索（固定 `box.wav`）或上传/录制语音；
- 切换搜索方式：路点巡航 / 视野内逼近；
- 查看任务进度、目标词表、位姿来源、检测画面、日志和航点；
- 急停与复位急停。

也可以直接使用命令行：

```bash
# 语音识别并触发搜索
bash ~/go2/voice.sh /path/to/audio.wav

# 只注入目标词表，不触发
bash ~/go2/query.sh --inject "找纸盒"

# 急停 / 复位
ros2 topic pub --once /search/abort std_msgs/msg/Empty "{}"
ros2 topic pub --once /search/reset std_msgs/msg/Empty "{}"
```

只启动 WSL 或 Jetson 一侧时使用 `run_wsl_stack.sh` / `run_jetson_stack.sh`；两者默认只打印运动指令，需要显式传入 `enable_motion:=true dry_run:=false`（或使用 `start_search.sh`）才会使能运动。

## 交互与接口

- **Web API**：`/api/status`、`/api/search`、`/api/voice`、`/api/options`、`/api/stop`、`/api/reset`、`/api/query`、`/api/logs` 等，完整字段见 [scripts/web/API.md](scripts/web/API.md)。
- **目标词表**：`/target_query`（`std_msgs/String`），空字符串表示清除；只注入词表，不触发搜索。
- **触发与终止**：`/search/trigger`、`/search/abort`、`/search/reset`（`std_msgs/Empty`）。
- **状态与模式**：`/search/state`、`/search/mode`、`/search/progress`、`/search/options`、`/search/estop`。
- **速度接口**：`/cmd_vel_nav`、`/cmd_vel_servo`、`/cmd_vel_scan` 汇聚到 `/cmd_vel_mux`，由 `go2_bridge` 转换为 Go2 sport API 请求。
- **检测结果**：`/target/state`（`go2_interfaces/Target`），频率约 10 Hz。
- **调试画面**：Jetson 上 `http://<JETSON_IP>:1314/`、`/stream`、`/snapshot`、`/status`。

## 运行注意事项

- **默认安全模式**：`go2_bridge` 与 `go2_servo` 默认关闭运动输出；`start_search.sh` 才会显式使能运动。运行前请确认场地安全、周围有人并持有遥控器。
- **机器人状态**：`go2_bridge` 在 `state_code != 100`（非 Agile）时拒绝运动；搜索流程会继续运行但机器人不会移动。先通过 `check_go2_state.py` 确认状态。
- **外部运动程序**：如 Jetson 上还有其它运动控制服务，请先停止，避免多个系统同时向机器人发送速度指令。
- **网络与 DDS**：只绑定 `eth0`，不要将 WLAN 地址广告给 DDS；WSL 与 Jetson 都需要正确的 CycloneDDS 配置。
- **单目测距**：`distance_m` 基于目标高度假设估计，换目标时需要同步调整 `target_height_m`，并在现场标定停距。
- **原地转向**：Go2 纯 yaw 可能不触发 trot 步态；原地扫视时若机器人不转，请检查步态状态与相关参数。
- **Web 网络安全**：当前 Web 控制台与 API 未启用登录/TLS，仅适合受控局域网使用，请勿直接暴露到公网。
- **安全急停**：软件急停无法覆盖断电、主机崩溃或无线完全失联；这些情况请优先使用物理遥控器或硬件急停。

## 测试

```bash
bash tests/run_tests.sh
```

测试通过 ROS 2 stub 在本地运行，不启动真实节点、不占用 DDS、不加载模型，也不控制机器人。覆盖范围与用例说明见 [tests/README.md](tests/README.md)。

## 许可证

本项目采用 [MIT License](LICENSE)。

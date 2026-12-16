# go2_servo

视觉伺服：目标跟踪与接近。

> **当前版本（2026-12-15）**：本包已实现 v2（`enable_approach` 接近，以及 `standoff_m` /
> `arrive_band` / `min_distance_m` / `kp_v` / `max_vx` / `min_vx` 等参数）。部署启动时
> `cmd_topic:=/cmd_vel_servo`，由 `cmd_vel_mux` 按 `/search/mode=servo` 选路；`prime_gait`
> 默认已改为 **false**（`start_search.sh` / `jetson_stack.launch.py` 也传 false）。
> 新增**运动授权门控**：只有最近 `arm_timeout_sec`（1.5s）内收到 `/search/mode=servo`
> 才允许非零输出；`stop`/`nav`/`scan`/心跳超时立即输出零并重置回 INIT 状态。
> **急停锁存（C-07）**：`/search/abort` 立即锁存并撤销授权/输出归零/回 INIT（未授权或启动
> 状态也生效），锁存期间忽略 `servo` 心跳且不刷新 `_arm_last_t`；只能由显式 `/search/reset`
> 清除，复位后不自动授权，必须等待新的新鲜 `servo` 心跳；`_halted` 不受 reset 影响。
> **参数服务关闭（C-04）**：Foxy rclpy 支持 `Node(start_parameter_services=False)`，
> 不创建 set/get_parameters 服务，launch/yaml overrides 仍生效。
> **默认输出 topic 已改为 `/cmd_vel_servo`**（节点/launch/yaml 一致，H-10）。
> **前进避障门控（H-05）**：只约束 `vx>0`（approach/prime/lost_hold 保持前进都算），不影响
> 转向 `wz`。默认 `require_clear_scan=true`：订阅 `obstacle_topic`（默认 `/scan`，
> `sensor_msgs/LaserScan`，实测 Jetson 上可见，2 个发布者：unitree 雷达 bare DDS 与
> `pointcloud_to_laserscan_node`）。扫描从未收到/超过 `obstacle_timeout_sec`（1.0s）/
> 格式无效/前方 ±`obstacle_fov_deg`/2（±30°）扇区内最小有效距离小于
> `obstacle_stop_distance`（0.55m）→ 强制 `vx=0`，转向仍按 `dx` 计算；日志节流说明。
> NaN/Inf/超出 `[range_min, range_max]` 的读数在求最小距离时忽略；但扇区内没有任何有限
> 有效读数（全 NaN/Inf/超量程）或 ranges 为空/残缺覆盖不到前方时按无数据 fail-safe 阻止
> 前进。`require_clear_scan=false` 恢复旧行为（启动会告警）。
> **Jetson 上若收不到 `/scan` 会直接阻止前进（安全默认）**。
> **H-06 停距一致性**：单目测距 `d = focal_py * target_height_m / box_h_px`；换目标必须同步
> detector 的 `target_height_m`（当前纸箱 0.12；杯子真实约 0.095）。`min_distance_m` 是
> **原始估计停距**，真实距离受目标高度假设影响；`jetson_stack.launch.py` 已把
> `min_distance_m` 从 0.45 收紧到 0.55（= 节点默认，仍 < `standoff_m=0.6`）。单目测距约
> ±15% 误差，实际停距与避障效果需真机现场标定验证。
> 下文包含版本演进说明；当前参数以源码与 launch 默认值为准。

```
go2_detector ──/target/state──> go2_servo ──/cmd_vel_servo──> go2_bridge ──> Go2
（WSL/5060, GPU）              （Jetson）                    （Jetson）
```

看 `dx_px`（目标偏离画面中心多少像素），转过去，直到目标落在画面中间。

## 为什么 v1 只转向

| 版本 | 用到 Target 的字段 | 现在有吗 |
| --- | --- | --- |
| **v1（本包）** | `valid`、`dx_px` | ✅ |
| v2 | 再加 `distance_m` | ⬜ 测距没做 |

转向不需要距离，所以先做 v1——风险最小（只在原地转，不会往前冲），而且不阻塞在测距方案上。

## ⚠️ 符号：这个节点最容易翻车的地方

```
dx_px = 框中心 − 画面中心
  dx > 0 → 目标在画面右侧 → 该【右转】
  dx < 0 → 目标在左侧     → 该【左转】

ROS 约定：wz > 0 = 左转（逆时针）

所以：wz = sign * kp * dx_px，sign 默认 -1.0
```

**符号反了会形成正反馈**：目标在右 → 狗往左转 → 目标更右 → 转得更狠，最后原地疯转。

所以 `sign` 做成了参数，并且提供了**不动机器人的验证方法**（见下面"阶段 1"）。

| 输入 dx | 符号正确时 wz | 含义 |
| --- | --- | --- |
| `+200` | **负** | 右转 |
| `-200` | **正** | 左转 |

## ⚠️ 步态预热（这个项目的重要经验）

**纯 yaw（vx=0）不足以让 Go2 迈步**，只会出现"有转向趋势但不真转"。

`prime_gait` 默认 **false**；为 true 时也**只在授权（`/search/mode=servo` 心跳新鲜）后**
才执行一小段 `vx + vyaw` 弧线预热，启动/非授权期间绝不预热（避免空闲乱动）。

```
未授权 → 只发零（状态保持 INIT）
授权 → INIT → PRIME(0.5s, vx=0.15 + wz=0.30) → SETTLE(2s, 静止) → TRACK
```

授权被撤销/心跳超时后输出零并回到 INIT；重新授权后再按上述逻辑走。

## 安全闸

| 闸 | 默认 | 作用 |
| --- | --- | --- |
| `enable` | **false** | 关着就一条 `cmd_vel` 都不发 |
| `dry_run` | **true** | 开着就只打印 `[DRY]` |
| `target_timeout` | 1.5 s | 数据过期立刻发零（**笔记本一睡，机器人必停**） |
| `arm_topic` | `/search/mode` | 运动授权心跳（std_msgs/String） |
| `arm_timeout_sec` | 1.5 s | 只有最近收到 `servo` 才允许非零输出；超时立即归零回 INIT |
| `prime_gait` | **false** | 仅在授权后才预热；false 时授权后直接跟踪 |
| `/search/abort` | 订阅（std_msgs/Empty） | 急停锁存：立即撤销授权、输出零、回 INIT；需 `/search/reset` |
| `/search/reset` | 订阅（std_msgs/Empty） | 清急停锁存；不自动授权，需新的新鲜 `servo` 心跳；不清 `_halted` |
| `require_clear_scan` | **true** | 前进避障门控（H-05，只约束 `vx>0`）；false 恢复旧行为（告警） |
| `obstacle_topic` | `/scan` | 前方测距（`sensor_msgs/LaserScan`）；收不到会阻止前进（fail-safe） |
| `obstacle_stop_distance` | 0.55 m | 前方扇区最小有效距离小于它就强制 `vx=0` |
| `obstacle_fov_deg` | 60.0° | 前方扇区 ±fov/2（按 `angle_min`/`angle_increment` 判断） |
| `obstacle_timeout_sec` | 1.0 s | 扫描新鲜度上限；缺失/过期按无数据阻止前进 |

授权语义：`servo`（strip/lower）且心跳在 `arm_timeout_sec` 内 → authorized；收到
`stop`/`nav`/`scan` 或心跳超时 → 立即撤销，所有输出置零（`enable=true` 时仍按周期发布
零 Twist，不发布任何非零值），并把内部状态重置回 INIT；未知 mode 忽略且不刷新心跳。

急停语义（C-07）：收到 `/search/abort` → 置 `_estop_latched=True`、`_authorized=False`、
输出零、状态回 INIT（`enable=true` 且未 `_halted` 时立即发布一条零 Twist；启动/未授权状态
同样立即锁存）；锁存期间忽略所有授权心跳且不刷新 `_arm_last_t`，`_tick` 只输出零/反授权。
收到 `/search/reset` → 清 `_estop_latched`，**不自动授权**，需等待新的新鲜
`/search/mode=servo` 心跳后重新按 INIT/PRIME/SETTLE/TRACK 走；`max_runtime_sec` 触发的
`_halted` 锁死不清除（需重启节点）。

还有下游多层：`cmd_vel_mux` 1s 无 `/search/mode` 强制 stop；`go2_bridge` 的 500 ms
超时归零、运动授权、Agile 状态校验与 LowState 健康门（SOC/温度/倾倒，H-07）。

### 状态心跳 `/go2/servo/status`（只读遥测）

节点约 **1 Hz** 发布 `std_msgs/String`（JSON，紧凑分隔符）到 `/go2/servo/status`，供网页
`GET /api/status.services` 判断执行端 servo 是否在线/授权。**只读遥测**：不改变授权、急停锁存、
状态机（INIT/PRIME/SETTLE/TRACK）或输出行为，也不发布任何 Twist。

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `online` | bool | 节点在线（发布即 `true`） |
| `authorized` | bool | 当前是否已授权（最近 `arm_timeout_sec` 内收到 `/search/mode=servo` 且未被锁存撤销）；**IDLE 下 false 属正常** |
| `estop` | bool | `/search/abort` 急停锁存（需 `/search/reset`） |
| `halted` | bool | `_halted`（`max_runtime_sec` 到点永久锁死，需重启节点） |
| `enable` / `dry_run` | bool | 启动参数（`enable=true dry_run=false` 才可能真发 Twist） |
| `state` | string | 跟踪状态机：`INIT` / `PRIME` / `SETTLE` / `TRACK`（未授权时回到 INIT） |
| `reason` | string | 简短代码：`idle`（等待 servo 心跳）/`authorized`/`dry_run`/`disabled`（enable=false）/`estop`/`halted` |

`reason` 优先级：`disabled` → `halted` → `estop` → `dry_run` → `authorized` → `idle`。
注意与 bridge 一样，`dry_run=true` 时即使 authorized 也不会真发（Web 会提示不会动）；
`enable=false` 时不会发布任何 Twist（状态仍显示 `authorized` 实际值，reason 为 `disabled`）。

Web 端 `/api/status.services` 对心跳使用 3 s 超时（`ACTUATOR_STATUS_STALE_S`）：从未收到、
超时、JSON 解析失败或缺少 `online=true` 都按离线处理（`online=false` + 原因）。

### 前进避障（H-05）语义

- 只约束 `vx>0`：approach 前进、`prime_gait` 预热弧线、`lost_hold_sec` 内保持的旧输出，
  只要 `vx>0` 都要过门控；`vx<=0` 或纯转向 `wz` 不受影响。
- 门控判定（`require_clear_scan=true`）：扫描从未收到 / 超过 `obstacle_timeout_sec` /
  扫描格式无效（空 ranges、`range_max<=range_min`、角度不覆盖前方等）/ 前方扇区
  最小有效距离 `< obstacle_stop_distance` → `vx=0`，`wz` 仍按 `dx` 计算。
- NaN/Inf/超出 `[range_min, range_max]` 的读数忽略；但如果整个扇区没有任何有限有效
  读数（全 NaN/Inf/超量程），按“无有效测距数据”fail-safe 阻止前进。
- `require_clear_scan=false` 完全跳过（不检查扫描，恢复旧行为）。
- 扫描订阅只读，不发布任何话题；单元测试用自包含 LaserScan stub 注入。
- 注意：真实 `/scan` 由 WSL `go2_driver` 等发布；Jetson 上若看不到 `/scan` 会一直
  阻止前进（安全默认），现场确认 `ros2 topic hz /scan` 正常后再评估是否需要调整。

## 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `target_topic` | `/target/state` | 输入 |
| `cmd_topic` | `/cmd_vel_servo` | 输出（与 mux/部署一致；旧默认 `/cmd_vel` 已改） |
| `kp` | 0.003 | rad/s per px（dx=100 px → 0.3 rad/s） |
| `sign` | **-1.0** | 符号，见上 |
| `max_wz` | 0.40 | 角速度限幅 |
| `deadband_px` | 30 | 死区：目标够居中就不转 |
| `lowpass_tau` | 0.15 | 一阶低通，防抖 |
| `min_wz` | 0.0 | 转向不动时设 **0.5**（Go2 最小角速度门限） |
| `target_timeout` | 1.5 | 数据过期阈值 |
| `publish_rate` | 15.0 | 必须 > 2 Hz，否则 bridge 会超时 |
| `arm_topic` | `/search/mode` | 授权心跳话题（只有 `servo` 授权） |
| `arm_timeout_sec` | 1.5 | 授权心跳超时（秒） |
| `prime_gait` | **false** | 仅授权后预热步态；false 时直接跟踪 |
| `prime_vx` / `prime_wz` | 0.15 / 0.30 | 预热弧线 |
| `prime_duration` / `prime_settle` | 0.5 / 2.0 | 预热时长 / 静置 |
| `max_runtime_sec` | 0.0 | >0 时到点锁死（`/search/reset` 不清 `_halted`，需重启节点） |
| `enable_approach` | false | 是否前进接近目标（v2） |
| `kp_v` / `max_vx` / `min_vx` | 0.40 / 0.25 / 0.16 | 前进控制律与限幅/步态门限 |
| `standoff_m` / `arrive_band` | 0.70 / 0.10 | 目标停距与到位窗口 |
| `min_distance_m` | 0.55 | 原始估计距离小于它就停（必须 `< standoff_m`） |
| `obstacle_topic` | `/scan` | 前进避障测距话题（LaserScan） |
| `require_clear_scan` | **true** | 扫描缺失/过期/前方障碍时禁止前进（只约束 vx>0） |
| `obstacle_stop_distance` | 0.55 | 前方扇区最小有效距离阈值（m） |
| `obstacle_fov_deg` | 60.0 | 前方扇区角度（±fov/2） |
| `obstacle_timeout_sec` | 1.0 | 扫描新鲜度上限（s） |

> **参数面（C-04）**：节点用 `start_parameter_services=False` 构造，不创建
> `/go2_servo/set_parameters`、`/go2_servo/get_parameters` 等服务；运行时 `ros2 param
> set/get` 不可用，安全参数只能通过 launch/yaml 启动时配置（`declare_parameter` 仍读取
> launch/yaml 的 parameter overrides，默认值不变）。

## 编译

```bash
source /opt/ros/foxy/setup.bash
source $HOME/unitree_ros2-master/setup.sh
cd ~/go2dev/ws
rm -rf build/go2_servo install/go2_servo
colcon build --packages-select go2_servo
source install/setup.bash
```

## 测试

> **授权提醒**：以下阶段即使 `enable:=true`，也只有收到新鲜 `/search/mode=servo`
> 心跳（默认 1.5s 内）才会输出非零；没有授权时 servo 只发零并保持 INIT。
> 正常由 `search_manager` 在 TRACKING 阶段发布心跳；独立调试 servo 时需要自行提供
> 周期 `/search/mode=servo`（注意这会授权真实节点，务必配合 `dry_run:=true` 或确保
> 机器人安全），否则观察到的恒为零是预期行为。

### 阶段 1：验符号（**机器人完全不动**）

需要 `fake_target.py` 造一个假的 Target（并保持新鲜 `/search/mode=servo` 心跳）：

```bash
# 终端 A：servo 只打印，且关掉预热（预热会动机器人）
bash ~/go2_docker/run_servo.sh enable:=true prime_gait:=false

# 终端 B：目标在右侧 200 px
python3 ~/go2_docker/fake_target.py 200 10

# 终端 C：目标在左侧 200 px（换一条）
python3 ~/go2_docker/fake_target.py -200 10
```

**判定**（终端 A）：

| 输入 | 期望日志 | 结论 |
| --- | --- | --- |
| `dx=+200` | `wz=-0.60`（负） | ✅ 右转，符号对 |
| `dx=-200` | `wz=+0.60`（正） | ✅ 左转，符号对 |

符号对了才往下走。错了就加 `sign:=+1.0` 再验。

### 阶段 2：接真检测（仍不动）

先恢复完整链路（相机 + 检测），把真杯子放进画面：

```bash
# Jetson
bash ~/go2_docker/run_cam_compressed.sh
# WSL
bash ~/go2_home/...  # 见 wsl_start_all.sh
```

```bash
# servo 仍 dry_run，看它跟着杯子算出的 wz 变不变
bash ~/go2_docker/run_servo.sh enable:=true prime_gait:=false
```

移动杯子，`dx` 应该跟着变，`wz` 方向和大小也应该跟着变。

### 阶段 3：落地真转

```bash
# 终端 A：bridge
bash ~/go2_docker/run_bridge.sh enable_motion:=true dry_run:=false \
  max_runtime_sec:=60.0 max_vyaw:=1.2 soft_start_sec:=0.1

# 终端 B：servo（真发）
bash ~/go2_docker/run_servo.sh enable:=true dry_run:=false \
  max_wz:=0.5 prime_gait:=true min_wz:=0.0
```

期望：狗先做一次预热弧线 → 停 2 秒 → 然后转头对准杯子 → 对准后停住。

**旁边必须有人扶着。**

### 阶段 4：失效演练（很重要）

| 操作 | 期望 |
| --- | --- |
| 把杯子拿走 | `valid=false` → 狗停 |
| 拔掉网线 | 数据过期 → 狗停（1.5 s 内） |
| Ctrl+C 杀 servo | bridge 500 ms 超时 → 狗停 |
| Ctrl+C 杀 bridge | 退出时连发 3 次 StopMove |

## 出问题对照表

| 现象 | 原因 | 处理 |
|---|---|---|
| 一条都不发 | `enable=false` | 看启动日志 |
| 有 `[DRY]` 但狗不动 | `dry_run=true` | 加 `dry_run:=false` |
| 恒为零、日志 `未授权` | 未收到新鲜 `/search/mode=servo`（或收到 stop/nav/scan/超时） | 确认 search_manager 在 TRACKING 且心跳 0.2s；独立调试需自行提供周期 `servo` 心跳 |
| 急停后 `servo` 心跳也不授权 | `/search/abort` 急停锁存中（设计） | 排查安全后显式发 `/search/reset`；之后仍需新的新鲜 `servo` 心跳，不自动授权 |
| 无人动却预热/乱动 | 误开 `prime_gait` 且已授权 | 默认已 false；仅在 TRACKING 授权下才应开启 |
| 有目标但一直不前进（日志 `禁止前进`） | `require_clear_scan=true` 且 `/scan` 未收到/过期/前方扇区有障碍/无有效读数 | 只读确认 `ros2 topic hz /scan`、`ros2 topic echo /scan`；检查 `obstacle_stop_distance`/`obstacle_fov_deg`；确认安全后现场再评估 |
| **越转越偏、疯转** | **`sign` 反了** | 改 `sign:=+1.0` |
| 狗不动但日志有 wz | 纯转向不触发步态 | 确认 `prime_gait:=true`（且已授权） |
| 转一下停一下 | Go2 最小角速度门限 | `min_wz:=0.5` |
| 来回摆 | kp 太大 / 死区太小 | 降 `kp`、加 `deadband_px` |
| 目标一动就狂转 | 没低通 | 加大 `lowpass_tau` |

## v2 要加什么

- 测距（`distance_m`）：先单目框高 `d = focal_py * target_height_m / box_h_px`，后 D435i 深度
- 前进 `vx = Kp_v * (distance - 0.7)`，限幅 0.3
- 状态机：`SEARCH → TRACK → APPROACH → ARRIVE → LOST`
- **ARRIVE 判定**：距离进入 0.6–0.8 m 且持续 1 秒
- **SEARCH 扫视**：没目标时原地慢转一圈（注意也要预热）
- 前进避障已有 H-05 软件门控（`/scan` 前方 ±30°、`obstacle_stop_distance`）；真实避障
  效果、停距与 `target_height_m` 标定需真机现场验证。

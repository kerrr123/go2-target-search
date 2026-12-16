# go2_bridge

`/cmd_vel_mux` → `/api/sport/request`，**安全优先**的运动桥。

```
cmd_vel_mux ──/cmd_vel_mux──> go2_bridge ──/api/sport/request──> Go2 底盘
(geometry_msgs/Twist)              (unitree_api/Request, api_id=1008)
```

> **当前部署链路**：三路速度（`/cmd_vel_nav`、`/cmd_vel_servo`、`/cmd_vel_scan`）
> 先由 `scripts/cmd_vel_mux.py` 仲裁输出到 `/cmd_vel_mux`，`go2_bridge` 以
> `cmd_vel_topic:=/cmd_vel_mux` 启动（`start_search.sh` / `jetson_stack.launch.py`）。
> **节点代码、launch、yaml 的默认 `cmd_vel_topic` 已统一为 `/cmd_vel_mux`**（H-10），
> 与部署一致；显式传参仍可覆盖。
> **安全状态机（二次加固）**：默认 disarmed，只有在 `arm_topic`（默认 `/search/mode`）收到
> `nav`/`scan`/`servo` 且心跳在 `arm_timeout_sec`（1.5s）内、**并且先通过 state 门**
> 才 armed；`stop` 或超时立即 disarmed（发一次 StopMove + 归还控制权），因此**空闲不周期夺权**。
> 默认要求 `/sportmodestate` 最近 1.0s 内 `error_code==100`（Agile）才允许 claim/arm/Move；
> state 门未通过或 armed 期间失效会进入 `_state_fault` 锁存（不再自动恢复），需 `/search/reset` 复位。
> **急停锁存**：`/search/abort` 立即锁存并 disarm；只能由 `/search/reset` 清除，复位后仍需新的
> 新鲜 arm 心跳（详见下文状态表）。`enable_motion:=true dry_run:=false` 且未被锁存时才会真实下发。
> **健康门（H-07，独立锁存 `_health_fault`）**：默认要求 `/lf/lowstate`（实测
> `unitree_go/LowState`，与 `/lowstate` 同源，2 个发布者）在 `health_timeout_sec`（2.0s）内
> 上报有效数据，且 `bms_state.soc >= 20%`、BMS NTC（`bq_ntc`/`mcu_ntc`，°C）`<= 55°C`、
> `motor_state[].temperature <= 75°C`、IMU 姿态（`imu_state.rpy` 弧度，缺失时用
> `quaternion` 换算）未持续倾倒（|roll|/|pitch| 45°，持续 0.5s）。不满足/从未收到/超时/
> 字段无效 → 立即 disarm（StopMove + 归还）并锁存，需 `/search/reset`；复位后仍需新的新鲜
> arm 心跳。`require_health_state=false` 可跳过此门（会打印告警，仅限现场临时调试）。
> **启动后若收不到健康数据会禁止运动（fail-safe）**。
> **空闲释放控制权（C-08）**：armed 且已夺权时，连续 `idle_release_sec`（1.0s）没有非零新
> cmd → 归还一次 `SwitchJoystick(1027,data:false)` 并停止周期 1027 重发；之后收到新的非零
> cmd 且仍 armed/心跳新鲜/state+health 通过时先重新 claim(True) 再允许 Move。
> **参数服务关闭（C-04）**：Foxy rclpy 支持 `Node(start_parameter_services=False)`，本节点不创建
> set/get_parameters 服务，运行时无法用 `ros2 param set` 改安全参数；launch/yaml 的 parameter
> overrides 仍生效。
> **真机当前 `state_code=1001`（Damping，非 Agile）**：`require_agile_state=true` 下 bridge 会按设计
> 拒绝 arm/claim/Move 并进入 `_state_fault`（日志提示需 `/search/reset`）；启动搜索前先用
> `python3 ~/go2_docker/check_go2_state.py` 确认并恢复 `state_code=100`。

## 它是干什么的

上游只说「往前走 0.2 m/s、右转 0.3 rad/s」，不用知道 Go2 的 sport API 长什么样。
这层负责：换算请求 → 限幅 → 超时归零 → 软启动 → 夺权 → 周期重触发。

## 安全闸（重点）

| 闸 | 默认 | 作用 |
| --- | --- | --- |
| `enable_motion` | **false** | 关着就什么都不发 |
| `dry_run` | **true** | 开着就只打印，不真发 |
| `max_runtime_sec` | 0（不限） | >0 时到点强制停并锁死，需重启节点 |
| `arm_topic` | `/search/mode` | 运动授权心跳（std_msgs/String） |
| `arm_timeout_sec` | 1.5 | 心跳超时即 disarmed |
| `require_agile_state` | **true** | 要求机器人状态为 Agile 才允许 Move |
| `state_topic` | `/sportmodestate` | `unitree_go/SportModeState` |
| `state_timeout_sec` | 1.0 | 状态新鲜度上限；收不到/过期按不允许处理（fail-safe） |
| `pose_grace_sec` | 2.0 | `stand_down` 在解除后仍放行的宽限窗口（兼容 search_manager 顺序） |
| `/search/abort` | 订阅（std_msgs/Empty） | 急停锁存：立即 disarm（若 armed）并忽略运动输入，直到 `/search/reset` |
| `/search/reset` | 订阅（std_msgs/Empty） | 清急停/状态/健康故障锁存；不自动 arm、不清 `_halted`（max_runtime 需重启） |
| `require_health_state` | **true** | 健康门（H-07）：要求 LowState 健康数据有效且未超阈值 |
| `health_topic` | `/lf/lowstate` | 健康数据话题（`unitree_go/LowState`；实测 `/lowstate` 同源） |
| `health_timeout_sec` | 2.0 | 健康数据新鲜度上限；收不到/过期按不允许运动（fail-safe） |
| `battery_min_soc` | 20.0 | `bms_state.soc`（%）下限 |
| `battery_max_temp_c` | 55.0 | `max(bms_state.bq_ntc[2], mcu_ntc[2])`（°C）上限 |
| `motor_max_temp_c` | 75.0 | `max(motor_state[].temperature)`（°C）上限 |
| `fall_pitch_deg` / `fall_roll_deg` | 45.0 / 45.0 | IMU |pitch|/|roll| 倾倒阈值（度） |
| `fall_confirm_sec` | 0.5 | 持续倾倒多久才判定（秒；回阈值内计时清零） |
| `idle_release_sec` | 1.0 | C-08：armed 且已夺权时连续无非零新 cmd 这么久即归还；<=0 禁用 |

**不加参数启动，机器人绝对不会动。** 必须同时给 `enable_motion:=true dry_run:=false`，
并且通过 arm 心跳 + state 门 + health 门等授权条件才会真正 Move。

### 状态心跳 `/go2/bridge/status`（只读遥测）

节点约 **1 Hz** 发布 `std_msgs/String`（JSON，紧凑分隔符）到 `/go2/bridge/status`，供网页
`GET /api/status.services` 判断执行端是否在线/可动。**只读遥测**：不改变授权、状态/健康门、
急停/锁存或任何命令行为，也不发布任何运动请求。

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `online` | bool | 节点在线（发布即 `true`） |
| `armed` | bool | 当前是否 armed（任务授权心跳新鲜且门控通过）；**IDLE 下 false 属正常** |
| `claimed` | bool | 是否已 `SwitchJoystick(1027,data:true)` 夺权（空闲释放后为 false） |
| `enable_motion` / `dry_run` | bool | 启动参数（`enable_motion=true dry_run=false` 才可能真发） |
| `state_code` | int/null | 最近 `/sportmodestate.error_code`（未收到为 null；100=Agile） |
| `state_ok` | bool | 此刻状态门是否通过（与 `require_agile_state` 一致；不等同于 `state_fault` 锁存） |
| `state_fault` | bool | `_state_fault` 锁存（需 `/search/reset`） |
| `health_ok` | bool | 此刻健康门是否通过（SOC/温度/倾倒/数据新鲜度） |
| `health_fault` | bool | `_health_fault` 锁存（需 `/search/reset`） |
| `estop` | bool | `/search/abort` 急停锁存（需 `/search/reset`） |
| `halted` | bool | `_halted`（`max_runtime_sec` 到点永久锁死，需重启节点） |
| `reason` | string | 简短代码：`idle`（等待授权）/`armed`/`dry_run`/`disabled`/`estop`/`state_fault`/`health_fault`/`halted` |

`reason` 优先级：`disabled`（`enable_motion=false`）→ `halted` → `estop` → `state_fault` →
`health_fault` → `dry_run` → `armed` → `idle`。除 `disabled` 外，armed=true 且锁存/故障时优先
显示故障原因；`dry_run=true` 时不会真发（即使 armed）。

Web 端 `/api/status.services` 对心跳使用 3 s 超时（`ACTUATOR_STATUS_STALE_S`）：从未收到、
超时、JSON 解析失败或缺少 `online=true` 都按离线处理（`online=false` + 原因），避免旧数据
冒充在线。网页只展示状态与启动方法，不提供远程启动/执行接口。

### 运动授权状态机

| 当前 | 事件 | 动作 | 结果 |
| --- | --- | --- | --- |
| 初始 / disarmed | 启动（即使 `enable_motion=true`） | 不 claim、不发 Move；忽略 `/cmd_vel_mux`（含零） | disarmed |
| disarmed | `arm_topic` 收到 `nav`/`scan`/`servo` 且 state 门通过 | 先检查 state（`require_agile_state=false` 或最近 `state_timeout_sec` 内 `error_code==100`）；通过后才 arm、重置运动状态；若使能且 `claim_joystick`：先 `SwitchJoystick(1027, data:true)` | armed |
| disarmed | 收到 `nav`/`scan`/`servo` 但 state 门未通过（缺失/超时/非 Agile） | **不 arm、不 claim、不发 Move**；置 `_state_fault=True`，日志提示需 `/search/reset` | disarmed + 状态故障锁存 |
| armed | 上述有效模式续期（state 门通过） | 刷新心跳；保持周期性 claim / 限幅 Move / 软启动 / 重触发 | armed |
| armed | `arm_topic=stop` 或心跳 > `arm_timeout_sec` | 发一次 `StopMove(1003)`；若已夺权再发一次 `SwitchJoystick(1027, data:false)`；重置内部状态，之后不再 claim | disarmed |
| armed | state 超时 / 非 100 / 缺失 | **立即 disarm**（一次 `StopMove(1003)` + 归还一次）并置 `_state_fault=True`；状态恢复也不自动 arm/Move | disarmed + 状态故障锁存 |
| disarmed | `arm_topic` 收到 `nav`/`scan`/`servo` 但 health 门未通过（从未收到/超时/字段无效/低电量/高温/倾倒） | **不 arm、不 claim、不发 Move**；置 `_health_fault=True`，日志提示需 `/search/reset` | disarmed + 健康故障锁存 |
| armed | health 数据超时/字段无效/低电量/高温/持续倾倒 | **立即 disarm**（一次 StopMove + 归还一次）并置 `_health_fault=True`；恢复也不自动 arm/Move | disarmed + 健康故障锁存 |
| armed 且已 claim | 连续 `idle_release_sec` 无非零新 cmd（零/超时/无指令） | 归还一次 `SwitchJoystick(1027,data:false)`，`_claimed=False`、停止周期 1027；仍 armed（若当时有 Move 则先 StopMove） | armed（未持权） |
| armed 未持权 | 新的非零 cmd 且 arm 心跳新鲜、state+health 通过 | 先重新 `SwitchJoystick(1027,data:true)` 再允许 Move | armed（已持权） |
| armed / disarmed | `/search/abort` | 置 `_estop_latched=True`（disarmed 也锁存）；若已 armed 立即 disarm（一次 StopMove + 归还一次）；清 `_arm_last_t` | disarmed + 急停锁存 |
| 任意锁存（急停/状态故障/健康故障/`_halted`） | `/search/mode` 心跳、`/go2/pose`、`/cmd_vel_mux` | 一律忽略；不刷新 `_arm_last_t`、不 arm、不 claim、不发 Move；`_tick` 不输出 | 锁存保持 |
| 任意（未 halted） | `/search/reset` | 清 `_estop_latched`、`_state_fault` 与 `_health_fault`；不自动 arm、不产生 Move；等待新的新鲜 arm 心跳 | disarmed（无锁存） |
| 任意 | `_halted`（`max_runtime_sec` 到点） | StopMove + 归还一次后永久锁死；`/search/reset` **不清除**，需重启节点 | halted |
| armed / disarmed | `arm_topic` 未知值（如 `fly`、空串） | 忽略：不改变 armed、不刷新心跳 | 不变 |

- disarmed 时绝不发 Move(1008)、绝不周期性夺权；`/cmd_vel_mux` 指令（包括零）被忽略且不缓存。
- `enable_motion=false` 时不发任何请求；`dry_run=true` 时只打印 `[DRY]`。
- **state 门**：只有通过 `_state_allows_motion(now)`（`require_agile_state=false` 或最近
  `state_timeout_sec` 内 `error_code==100`）才允许 arm/claim/Move；`_enter_armed` 在 arm/claim
  之前检查，未通过即进入 `_state_fault` 锁存（不自动恢复）。
- **health 门（H-07）**：`_health_allows(now)` 与 state 门同级，`_motion_allowed(now)` 统一组合；
  arm/claim/tick/pose 全部必须两道门同时通过。健康数据缺失/超时/字段无效/低电量/高温/持续倾倒
  都按“不允许运动”处理并锁存 `_health_fault`（与 `_state_fault` 独立、同样只由
  `/search/reset` 清除）。`require_health_state=false` 时跳过该门、不触发 `_health_fault`
  （启动会告警）。数据字段已按实测 `/lf/lowstate` 的 `unitree_go/LowState` 核对：
  `bms_state.soc`（uint8，%）、`bms_state.bq_ntc[2]`/`mcu_ntc[2]`（int8，°C）、
  `motor_state[20].temperature`（int8，°C）、`imu_state.rpy[3]`（float32，弧度；
  `quaternion` 为 [w,x,y,z]，rpy 不可用时换算 roll/pitch）。字段缺失按无效数据 fail-safe。
- **急停/复位**：`/search/abort` 锁存到显式 `/search/reset`；锁存期间
  `/search/mode` 心跳不刷新 `_arm_last_t`，`/go2/pose`、`/cmd_vel_mux` 全部忽略，`_tick` 不输出。
  `/search/reset` 只清急停/状态/健康故障锁存，不自动 arm，且不清 `_halted`；之后必须等待新的新鲜
  arm 心跳且 state/health 门通过才会 arm，不会自动产生 Move。`require_agile_state=false` 时 state 门
  不启用、不触发 `_state_fault`。
- `/go2/pose`：`stand_up`/`stand_down` 必须同时满足 `enable_motion`、未 `_halted`、未急停、
  无状态/健康故障、已授权（`stand_up` 需 armed 且心跳新鲜；`stand_down` 另可在 armed→disarmed 后
  `pose_grace_sec` 窗口内放行，兼容 search_manager 顺序）**并且 state 门与 health 门均通过**
  （grace 窗口内也要过两道门），否则只告警忽略、不发 StandUp/StandDown。
  `SwitchJoystick(1027, data:true)` 只在 armed 且 state+health 门通过的 `_enter_armed` 发送；
  `_claim_tick` 只在 armed、心跳新鲜、state+health 门通过、未锁存且 `_claimed=True` 时重发；
  `_disarm`/`_halt`/`abort` 时归还一次。
- **空闲释放（C-08）**：见下节。
- `shutdown()`：使能时连发 3 次 StopMove；若已 armed/夺权再归还一次控制权。

### 空闲释放（C-08）与软件能覆盖的边界

- armed 且已 claim 时，连续 `idle_release_sec`（默认 1.0s）没有**非零的新 cmd**（`/cmd_vel_mux`
  为零、超时或无指令）→ 归还一次 `SwitchJoystick(1027,data:false)`，`_claimed=False`、停止
  周期性 1027 重发（若当时仍有 Move 输出则先 StopMove）。空闲释放**不 disarm**：保持 armed
  但不再持权，也不发 Move。
- 之后收到新的非零 cmd，且仍 armed、arm 心跳新鲜、state+health 门通过 → 先在 `_tick` 里
  重新 `SwitchJoystick(1027,data:true)`，再允许 Move；零 cmd/超时不会重新 claim。
- `stop`/心跳超时/`/search/abort`/state 或 health 故障/`max_runtime_sec` 仍按原逻辑**立即
  disarm + StopMove + 归还**（若此时已归还过控制权则只 StopMove，不重复归还），不依赖 idle。
- `main()` 对 SIGINT/SIGTERM 统一转 KeyboardInterrupt，`finally` 里走 `shutdown()`（3 次
  StopMove + 若仍持权则归还一次）；`shutdown()` 内的 Ctrl+C 也不会跳过归还。
- **边界（必须真机现场验证）**：软件只能覆盖正常退出、SIGINT/SIGTERM、arm 心跳超时、
  cmd 超时/归零、空闲释放、`/search/abort`、state/health 锁存、`max_runtime_sec`。
  **SIGKILL、断电、主机崩溃、无线完全失联时机器人对最后一条指令的行为未知，必须依赖硬件急停
  与物理遥控器优先**；本轮只做软件实现与单元测试，以上真机行为未验证。

## 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `cmd_vel_topic` | `/cmd_vel_mux` | 输入（与 mux/部署一致；旧默认 `/cmd_vel` 已改） |
| `sport_request_topic` | `/api/sport/request` | 输出 |
| `max_vx` | 0.30 | 前进限幅 m/s |
| `max_vy` | **0.0** | 横移限幅（默认禁） |
| `max_vyaw` | 0.60 | 转向限幅 rad/s |
| `deadband` | 0.02 | 死区 |
| `min_turn_vyaw` | 0.0 | 原地转向最小速度；**转向不动就设 0.5** |
| `command_timeout` | 0.50 | 超时归零（秒） |
| `soft_start_sec` | 0.30 | 软启动时间常数 |
| `retrigger_interval` | 0.50 | 底盘忽略长期不变的 Move，需周期重发 |
| `max_runtime_sec` | 0.0 | 硬停止：>0 时到点锁死，需重启节点 |
| `claim_joystick` | true | 发 SwitchJoystick(1027) 夺权 |
| `claim_retry_sec` | 3.0 | 遥控器一碰就抢权，仅在 armed 时周期重发 |
| `arm_topic` | `/search/mode` | 授权心跳话题（nav/scan/servo=授权，stop=解除） |
| `arm_timeout_sec` | 1.5 | 授权心跳超时（秒） |
| `require_agile_state` | true | 是否要求 `state_code==100`（Agile）才允许 Move |
| `state_topic` | `/sportmodestate` | 机器人状态话题（`unitree_go/SportModeState`） |
| `state_timeout_sec` | 1.0 | 状态新鲜度上限（秒） |
| `pose_grace_sec` | 2.0 | `stand_down` 解除后宽限（秒） |
| `require_health_state` | true | 健康门（H-07）；false 跳过并告警，不触发 `_health_fault` |
| `health_topic` | `/lf/lowstate` | 健康数据话题（`unitree_go/LowState`） |
| `health_timeout_sec` | 2.0 | 健康数据新鲜度上限（秒，fail-safe） |
| `battery_min_soc` | 20.0 | 电量下限（%，`bms_state.soc`） |
| `battery_max_temp_c` | 55.0 | 电池 NTC 温度上限（°C，`bq_ntc`/`mcu_ntc` 最大值） |
| `motor_max_temp_c` | 75.0 | 电机温度上限（°C，`motor_state[].temperature` 最大值） |
| `fall_pitch_deg` | 45.0 | 俯仰倾倒阈值（度，`imu_state.rpy`/`quaternion`） |
| `fall_roll_deg` | 45.0 | 横滚倾倒阈值（度） |
| `fall_confirm_sec` | 0.5 | 持续倾倒确认时间（秒） |
| `idle_release_sec` | 1.0 | C-08 空闲释放控制权时间（秒；<=0 禁用） |

> **参数面（C-04）**：节点用 `start_parameter_services=False` 构造，不创建
> `/go2_bridge/set_parameters`、`/go2_bridge/get_parameters` 等服务；运行时 `ros2 param
> set/get` 不可用，安全参数只能通过 launch/yaml 在启动时配置（`declare_parameter`
> 仍读取 launch/yaml 的 parameter overrides，默认值不变）。

## API id

| 用途 | id |
| --- | --- |
| `Move(vx, vy, vyaw)` | **1008** |
| `StopMove()` | **1003** |
| `SwitchJoystick(data)` | **1027** |

`Move` 的 `parameter` 是 JSON：`{"x":vx,"y":vy,"z":vyaw}`

## 前人踩过的三个坑（本节点已内置对策）

1. **物理遥控器持权时，底盘静默丢弃 Move** → 必须周期性发 `SwitchJoystick(1027, {"data":true})`
2. **原地转向有最小速度门限**，低于约 0.5 rad/s 底盘不动 → 用 `min_turn_vyaw` 抬到门限
3. **同一条 Move 持续发会被忽略** → 用 `retrigger_interval` 周期重发

## 编译

```bash
source /opt/ros/foxy/setup.bash
source $HOME/unitree_ros2-master/setup.sh      # 提供 unitree_api
cd ~/go2dev/ws
rm -rf build/go2_bridge install/go2_bridge     # 别偷懒，踩过"编了没生效"
colcon build --packages-select go2_bridge
source install/setup.bash
```

## 自检（只读，安全）

```bash
bash scripts/check_sport.sh
```

期望看到 `/api/sport/request` 的 **Subscription count ≥ 1**（底盘在听）。
如果是 0，说明 DDS 没连上底盘，后面发什么都白搭。

## 分阶段测试

配套脚本：`run_bridge.sh` / `cmd_vel_send.py`

> **新授权门控提醒**：阶段 1–4 都必须有新鲜的 `/search/mode`（`nav`/`scan`/`servo`，
> 默认 1.5s 内）才会 armed；否则节点保持 disarmed、不 claim、不发 Move。
> 正常由 `search_manager` 每 0.2s 发布心跳；脱离 search_manager 调试时需自行提供
> 周期心跳（这会授权当前 bridge，只允许在 dry_run 或机器人离地/扶稳时进行）。
> 默认还要求 `/sportmodestate` 最近 1.0s 内 `error_code==100`（Agile），以及
> `/lf/lowstate` 最近 2.0s 内健康数据通过（SOC/温度/倾倒）；收不到状态或健康数据
> 都会 fail-safe 禁止 Move。现场验证前可用
> `ros2 topic hz /lf/lowstate` 确认健康话题在发。

### 阶段 0：默认启动（不动）

```bash
bash run_bridge.sh
```
期望：启动日志 `enable_motion=false` 与 `armed=false`；发 `cmd_vel` 也没任何反应。

### 阶段 1：只打印（仍不动）

终端 A：
```bash
bash run_bridge.sh enable_motion:=true
```
终端 B（需要上层每 0.2s 发 `/search/mode` 心跳，且状态为 Agile）：
```bash
python3 cmd_vel_send.py 0.1 0.0 1.0
```
期望 A 打出：
```
[DRY] SwitchJoystick(1027) {"data":true}
[DRY] Move(1008) {"x":0.1,"y":0,"z":0}
[DRY] StopMove(1003)  (指令超时或为零)
```
**这一阶段专门验证限幅、软启动、超时归零的逻辑对不对，机器人完全不动。**
停止发送 `/search/mode` 心跳 1.5s 后应 disarm 并打印一次
`[DRY] StopMove(1003)` + `[DRY] SwitchJoystick(1027) {"data":false}`。

### 阶段 2：架起来 / 抬起来，真发

**必须离地。** 两个人，一个扶狗，一个操作。确认有新鲜 `/search/mode` 心跳与 Agile 状态。

终端 A：
```bash
bash run_bridge.sh enable_motion:=true dry_run:=false max_runtime_sec:=15.0
```
终端 B：
```bash
python3 cmd_vel_send.py 0.0 0.2 1.0    # 先只转向，最容易判断方向
```
期望：arm 后先夺权；腿开始原地转向 → 停止发 → **0.5 s 内停下**。
15 秒后节点自动锁死（`max_runtime_sec`），双重保险；`stop`/心跳超时也会立即
StopMove 并归还控制权。

**检查方向**：`wz>0` 应该是**左转**（ROS 右手系，逆时针）。若相反，在伺服层取负，不要改这里。

### 阶段 3：架起来测前进

```bash
python3 cmd_vel_send.py 0.15 0.0 2.0
```
期望：腿做前进动作，2 秒后停（同样需要新鲜授权心跳与 Agile 状态）。

### 阶段 4：落地

```bash
bash run_bridge.sh enable_motion:=true dry_run:=false max_runtime_sec:=30.0
python3 cmd_vel_send.py 0.10 0.0 2.0
```
0.1 m/s × 2 s ≈ 前进 0.2 m。

## 出问题怎么办

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 启动后完全不夺权、不发 Move | 默认 disarmed（正常） | 需要 `/search/mode` 心跳（nav/scan/servo，1.5s 内）且 state 门通过 |
| 有授权心跳仍不发 Move/不 claim | state 门未通过或 armed 期间 state 失效，进入 `_state_fault` 锁存 | 看 `/sportmodestate` 与「state_code 非 Agile/缺失…需 /search/reset」日志；确认 `error_code==100` 后显式 `/search/reset`，再等新的新鲜 arm 心跳 |
| 急停后心跳/姿态/指令都没反应 | `_estop_latched` 锁存中（设计） | 排查安全后显式发 `/search/reset`；之后仍需新的新鲜 arm 心跳，不自动 arm |
| 有授权心跳仍不发 Move、日志提示健康门 | `_health_fault` 锁存：从未收到/超时/字段无效/低电量/高温/倾倒 | 看 `/lf/lowstate` 是否在发（`ros2 topic hz /lf/lowstate`）、电量/温度/姿态；确认恢复后 `/search/reset` 再等新 arm 心跳；仅现场临时调试才考虑 `require_health_state:=false` |
| 空闲 1s 后狗不动/日志“空闲释放” | C-08 设计：已归还控制权，等新的非零 cmd 才重新 claim+Move | 看日志；发送非零 cmd 即自动重新夺权 |
| 收到姿态指令被忽略 | 未 armed / 已锁死 / 未使能 / 急停或状态/健康故障锁存 / state 或 health 门未通过 | 看 `收到姿态指令但未授权` 或 `state 门未通过` / `health 门未通过` / 锁存日志；`stand_down` 解除后 2s 宽限也需两道门通过 |
| 发指令完全没反应 | `enable_motion=false` | 看启动日志 |
| 日志有 `[DRY]` 但狗不动 | `dry_run=true` | 加 `dry_run:=false` |
| 真有 Move 发出但狗不动 | 遥控器持权 / 门限 | 确认 1027 在发；设 `min_turn_vyaw:=0.5` |
| 原地转向纹丝不动 | 转向低于门限 | `min_turn_vyaw:=0.5` |
| 一直往前冲不停 | 上游一直发 / bridge 挂了 | **直接按遥控器**，或 `pkill -f bridge_node` |
| 节点退出狗还在走 | — | 正常退出/SIGINT/SIGTERM 会连发 3 次 StopMove（仍持权时再归还）；**SIGKILL/断电/主机崩溃/无线完全失联无法覆盖，需硬件急停/遥控器** |

**永远先抓遥控器。** 遥控器优先级最高，碰一下就夺回控制权。

## 与 servo 的接口约定

- `cmd_vel_mux.linear.x` = 前进速度（m/s）
- `cmd_vel_mux.angular.z` = 转向角速度（rad/s），**正 = 左转**
- 伺服只要保证：不想要动作时**停止发布**（或发全零），bridge 会在 500 ms 内停下

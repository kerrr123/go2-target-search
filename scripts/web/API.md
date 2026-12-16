# 网页端接口（API）

后端：`scripts/web/server.py`（WSL，Flask + rclpy，系统 python3）
前端：`scripts/web/index.html`（单页，内联 CSS/JS，无外链）
默认端口：**8000**（WSL bridged IP `192.168.123.20`）

> 2026-12-15 联调增强：`/api/status` 新增 `query`（当前词表）与 `search_job`（最近搜索任务）；
> 新增 `GET /api/search/status`；`POST /api/search` 改为后台线程执行并回显结果，running 期间防重复。
>
> 坐标系 / 进度：`/api/status.pose` 优先来自 `/amcl_pose`（map 系）；一旦收到过
> AMCL 就保持 AMCL 最后已知位姿，`/utlidar/robot_pose` **仅在从未收到 AMCL 时**回退，
> 来源见 `pose_source`。新增 `progress`（`/search/progress` JSON，search_manager 任务进度）；
> `GET /api/search/status` 也附带 `progress`。
>
> 急停状态：`/api/status` 新增 `estop`（来自 `/search/estop` Bool，
> search_manager 锁存状态）；`POST /api/stop` 变为**锁存式急停**（连发 `/search/abort`、
> 终止 `voice.sh` 整个进程组、`search_job` 记 `error/急停中止`、再发 `/search/mode=stop`）；
> 新增 `POST /api/reset`（连发 `/search/reset` 清除锁存，**不触发搜索**）；
> 急停锁存期间 `POST /api/search` 返回 **409** 且不启动 `voice.sh`。
>
> 网页语音输入：新增 `POST /api/voice`（multipart 字段 `file` 或 `audio/*` 原始 body），
> 接收浏览器录音 / 上传的音频（wav / webm / ogg / mp3 / m4a），服务端保存到
> `~/go2/voice_uploads/` 后交给 `voice.sh`；与 `/api/search` 共用 `search_job` 与
> 急停 / 超时 / 忙锁逻辑，`search_job` 新增 `source`（`box.wav` / `web_voice`）。
> 音频解码由 `voice.py` 的 faster-whisper 通过 PyAV（`av`）完成，**不依赖系统 ffmpeg**。
>
> 搜索方式（视野内逼近 / 原地扫视，**无前移**）：新增 `POST /api/options`（校验后分配 rev
> 并发布 `/search/options` String JSON，等待 `/search/progress.options_rev` 回显确认后才返回
> 200；任务中 409、非法 400、确认超时 504；**不触发任务、不改急停锁存**）；`/api/status`
> 新增 `search_options`（**只用 `/search/progress` 的生效字段**，缺失为 null / `confirmed:false`，
> 绝不拿请求值冒充生效值；附带 `revision` / `pending`）；`progress` 新增 `search_mode` /
> `scan_in_place` / `result` / `options_rev`。存在未确认的 options 请求时 `/api/search` 与
> `/api/voice` 返回 409（关闭 options→trigger 跨话题竞态）。`in_view` 只做视野内视觉伺服逼近
> （**不调用 Nav2/航点/AMCL/initialpose**），无目标时按 `scan_in_place` 决定**严格原地**
> 扫视（仅 wz 转向、无任何非零 linear.x）或直接结束；触发守卫、急停锁存、目标新鲜度、
> 阶段/任务超时与 mode 心跳等现有安全门控**全部保持不变**。
>
> 服务/执行端状态：`/api/status` 新增 **`services`**（只读聚合，不新增 `/api/services` 或任何
> 启动/执行接口）：WSL 侧 detector / cmd_vel_mux / search_manager / web / Nav2（只读 `/proc` 扫描），
> Jetson 侧 bridge / servo（订阅 `/go2/bridge/status`、`/go2/servo/status`，String JSON 约 1 Hz，
> 3 s 心跳超时即离线）以及可选的 1314 `/status` 探测（相机帧/推流，短超时 + 缓存；默认开启，
> `GO2_WEB_PROBE_STREAM=0` 可关闭）。`services.ready` 表示执行端是否可动，`services.all_ready`
> 表示执行端可动且 `blockers` 为空；IDLE 下 `armed=false`/`authorized=false` 属正常（只给 hints，
> 不算故障）。字段、离线/就绪判定与 blocker 说明见下文「`services` 字段」。

---

## 页面

| 方法 | 路径 | 说明 |
| --- | --- | --- |
| GET | `/` | 返回 `index.html` |
| GET | `/map.png` | 地图底图（PGM 转 PNG，501×469） |

检测画面由 Jetson 的 `stream_node` 直接提供（MJPEG，端口 1314），不经 Flask 代理，见文末「检测画面」。

---

## GET `/api/status`

**每 0.5 秒轮询**（没有 SSE）。返回当前状态快照：

```json
{
  "mode": "nav",
  "state": "NAV",
  "target": {
    "valid": true,
    "label": "box",
    "score": 0.80,
    "distance_m": 0.85,
    "dx_px": 20.0
  },
  "cmd_vel": { "vx": 0.20, "vy": 0.0, "wz": -0.10 },
  "pose": { "x": 5.11, "y": 0.58, "yaw": 1.57 },
  "pose_source": "amcl",
  "estop": false,
  "search_options": {
    "mode": "waypoint",
    "scan_in_place": false,
    "confirmed": true,
    "revision": 7,
    "pending": false
  },
  "progress": {
    "state": "SCAN",
    "task_id": 4,
    "started_at": 1797331260.5,
    "elapsed_sec": 123.4,
    "waypoints_total": 7,
    "scan_points_total": 25,
    "nav_idx": 2,
    "target_valid": false,
    "target_label": "",
    "timeout_sec": 1800.0,
    "estop": false,
    "search_mode": "waypoint",
    "scan_in_place": false,
    "result": "",
    "options_rev": 7
  },
  "plan": [[4.91, 0.24], [5.0, 0.3], ...],
  "waypoints": [[4.91, 0.24], [8.81, 0.40], ...],
  "query": "red cup, cup",
  "search_job": {
    "id": 3,
    "state": "ok",
    "running": false,
    "started_at": 1797331234.125,
    "finished_at": 1797331252.480,
    "exit_code": 0,
    "message": "语音识别完成，已注入词表并触发搜索",
    "stdout_tail": "识别中（模型 small）...\n识别结果: 找红色的杯子\n目标词表: red cup, cup\n[INFO] 已发送词表: red cup, cup + /search/trigger",
    "stderr_tail": "",
    "recognized_text": "找红色的杯子",
    "query": "red cup, cup",
    "source": "web_voice"
  }
}
```

| 字段 | 含义 |
| --- | --- |
| `mode` | `/search/mode`：`nav` / `servo` / `scan` / `stop`（mux 选哪一路） |
| `state` | `/search/state`：`IDLE` / `INIT_WAIT` / `WAIT_TARGET` / `PLANNING` / `NAV` / `SCAN` / `TRACKING`（`WAIT_TARGET` 仅 `in_view` 模式、`scan_in_place=false`、触发后暂无目标时使用：短暂等待视野内目标，不发布非零运动；最多等待 `in_view_no_target_grace_sec`（默认 1.5s），有目标→`TRACKING`，超时→`IDLE` 且 `result="no_target"`；`state != "IDLE"` 时 `/api/options` 与重复触发均视为 busy/409） |
| `target` | `/target/state` 的当前目标 |
| `cmd_vel` | `/cmd_vel_mux` 当前速度 |
| `pose` | 机器人位姿（yaw 弧度）。优先来自 `/amcl_pose`（**map 系**）；**一旦收到过 AMCL，就永远保持 AMCL 最后已知位姿**（即使 AMCL 之后长时间不再发布，也不会被 lidar 覆盖）；仅当**从未收到** `/amcl_pose` 时，才回退到 `/utlidar/robot_pose`（uslam 系，与 map 可能差 1–2 m；静止场景 AMCL 可能只在 initialpose 后发布一次） |
| `pose_source` | 当前 `pose` 来源：`"amcl"`（map 系；收到后保持）/ `"lidar"`（仅在从未收到 AMCL 时通过 `/utlidar/robot_pose` 初始化回退）/ `"none"`（尚未收到任何位姿） |
| `estop` | bool：急停锁存状态，来自 `/search/estop`（search_manager 收到 `/search/abort` 后锁存为 `true`，收到 `/search/reset` 后清零为 `false`；变化立即发布并周期重发）。`true` 时 `POST /api/search` 返回 409，前端禁用「触发搜索」并显示「复位急停」 |
| `search_options` | 生效搜索方式状态：`{"mode": "waypoint"\|"in_view"\|null, "scan_in_place": bool\|null, "confirmed": bool, "revision": int\|null, "pending": bool}`。**只以 `/search/progress` 的 `search_mode` / `scan_in_place` 为准**；progress 缺失/无这些字段（search_manager 未运行/旧版）时 `mode=null`、`scan_in_place=null`、`confirmed=false`、`revision=null`，**不回退到任何请求值或默认生效值**。`revision` 取 `progress.options_rev`（未知为 null，旧版有生效字段但无 rev 时 `confirmed=true, revision=null`）；`pending=true` 表示存在已请求但尚未被 progress 回显确认的 options 请求（此时 `/api/search`、`/api/voice` 返回 409） |
| `progress` | `/search/progress` 最近一帧（JSON 解析后的对象；尚无数据或解析失败为 `{}`），字段见下 |
| `plan` | 最近一次 `/plan`（世界坐标 x,y 列表） |
| `waypoints` | 从 `~/go2/waypoints.txt` 读的航点 |
| `query` | 当前检测词表（字符串）。Web 启动时容错读取 `~/go2/target_query.txt` 作为初始值（文件不存在/空 → `""`，只读不写）；之后以订阅 `/target_query` 的实时值为准（`msg.data.strip()`，空串 = 清除）。**词表为空不会触发搜索** |
| `search_job` | 最近一次语音识别任务状态（`POST /api/search` 或 `POST /api/voice` 共用），字段见下；`state` 为 `idle`（尚未触发）/ `running` / `ok` / `error` |
| `services` | **新增**：服务/执行端只读状态聚合（WSL 服务心跳、Nav2 进程扫描、Jetson bridge/servo 状态心跳、可选 1314 推流探测）；结构、离线/就绪判定与 blockers/hints 见下文「`services` 字段」 |

### `search_job` 字段

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `id` | int | 任务序号，每次成功开始 +1（初始 0） |
| `state` | string | `idle`（尚未触发）/ `running` / `ok` / `error`；结束后保留最近一次结果 |
| `running` | bool | 是否执行中（等价于 `state == "running"`） |
| `started_at` | number/null | 开始时间，Unix epoch 秒（可为小数） |
| `finished_at` | number/null | 结束时间，Unix epoch 秒；进行中为 `null` |
| `exit_code` | int/null | `voice.sh` 退出码；超时/急停被终止时可能为负数或 `null`（`/api/stop` 急停中止记为 `null`）；启动失败/进行中为 `null` |
| `message` | string | 人类可读状态/错误原因（失败时含退出码与关键输出行，超时写明超时秒数；被 `/api/stop` 急停中止时为 `急停中止：…`，且不会再被被杀线程写回 `ok`） |
| `stdout_tail` | string | `voice.sh` stdout 尾部（UTF-8 解码 `errors='replace'`，最多 20 行且 ≤ 4096 字节） |
| `stderr_tail` | string | `voice.sh` stderr 尾部（同上限） |
| `recognized_text` | string | 从输出解析的「识别结果: ...」（最多 1000 字符；解析用完整输出，不受尾部截断影响） |
| `query` | string | 从输出解析的「目标词表: ...」（最多 1000 字符）；**注意这是 `voice.sh` 这次解析出的词表，实时生效词表以 `query` 字段为准** |
| `source` | string | 本次任务音频来源：`box.wav`（`POST /api/search` 固定文件）/ `web_voice`（`POST /api/voice` 网页录音或上传）；未触发过为空串 `""`；急停/完成后保留 |

### `progress` 字段

来自 search_manager 的 `/search/progress`（`std_msgs/String`，内容是 JSON；节流 ≥1 Hz，状态变化时立即发，`_finish` 时发 IDLE 终态）。Web 只做容错解析，解析失败保存 `{}`。

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `state` | string | 任务状态：`IDLE` / `INIT_WAIT` / `WAIT_TARGET` / `PLANNING` / `NAV` / `SCAN` / `TRACKING`（与 `/search/state` 一致；`WAIT_TARGET` 为 `in_view` 模式无目标短暂等待，不输出非零运动，见 `/api/status.state` 说明） |
| `task_id` | int | 任务序号，每次 `_start_search` 递增；初始 0，结束后在 IDLE 进度里保留最后值 |
| `started_at` | number/null | 任务启动时的 Unix epoch 秒（waypoint 实际进入 `INIT_WAIT` 时；`in_view` 在 `_start_search` 即开始并直接从 TRACKING/SCAN/结束开始计时）；从未启动为 `null`，结束后保留 |
| `elapsed_sec` | number | 任务已运行秒数（从任务启动起算，同 `started_at`；`in_view` 不等待 `INIT_WAIT`）；结束后冻结为最终用时 |
| `waypoints_total` | int | 任务启动时快照的航点数（`in_view` 不使用航点，为 `0`） |
| `scan_points_total` | int | 当前任务已拆分出的扫视点总数（规划过程中递增；终态保留最后值；`in_view` 只做原地扫视，为 `0`） |
| `nav_idx` | int | 当前目标扫视点的 **0-based** 下标（导航/扫视中；终态保留最后下标）。注意：与界面 1-based 编号差 1；`in_view` 不使用航点扫视点，为 `0` |
| `target_valid` | bool | 当前 `/target/state.valid`（waypoint 模式在任务开始/结束时重置为 `false`；`in_view` 开始时保留当前视野目标，但内部仍按 `target_timeout_sec` 做新鲜度判断；结束时重置为 `false`。见 tests/README 的 H-04） |
| `target_label` | string | 当前目标标签（`/target/state.label`，空为 `""`） |
| `timeout_sec` | number | 任务级总超时上限（秒），来自 search_manager 参数 `task_timeout_sec`；`0` 表示该任务的总超时已禁用（默认 `1800` = 30 分钟） |
| `estop` | bool | 急停锁存状态（与 `/api/status.estop` 同源，search_manager 写入 `/search/progress` 的 `estop` 字段；旧版后端可能没有该字段） |
| `search_mode` | string | **新增**：生效搜索方式 `"waypoint"`（航点巡航，默认原流程）或 `"in_view"`（视野内逼近，不导航）。任务进行中为本次任务开始时的快照；IDLE 时显示下一次任务将使用的模式 |
| `scan_in_place` | bool | **新增**：生效/下次将使用的「原地扫视（仅原地转向，无前移）」选项；仅在 `in_view` 模式下有意义（waypoint 下忽略，保持旧行为）。与 `search_mode` 同源：IDLE 显示下一次将用值，任务中显示本次快照 |
| `result` | string | **新增**：最近/本次结果：`""`（尚未结束/无结果）、`"no_target"`（未找到目标）、`"target_lost"`（追踪中目标丢失）、`"done"`（到位趴下）、`"timeout"`（任务/阶段超时）、`"estop"`（急停中止）、`"failed"`（配置/Nav/定位等失败）。新任务开始时清空，`_finish` 后保留到下次任务开始 |
| `options_rev` | int | **新增**：最近一次**成功接受**的 `/search/options` 版本号（默认 `0`；接受时记录 Web 下发的 `rev`，无 `rev` 的旧格式消息则内部自增；任务中/非法/非法 rev 被拒绝或丢弃时不更新）。Web 用它确认 `/api/options` 是否生效 |

> 总超时从任务启动起计时（waypoint 在 `INIT_WAIT`，`in_view` 在 `_start_search` 即开始），任何非 IDLE 状态超时都会取消导航、发零、`/search/mode=stop` 并回 IDLE；与规划 10 s / 导航 20 s / 跟踪 120 s 等阶段超时互不冲突（谁先到谁先收尾）。
> `in_view` 模式不会出现 `INIT_WAIT` / `PLANNING` / `NAV` 状态（不调用任何 Nav2 action，也不需要航点 / AMCL / `/utlidar/robot_pose` / `/initialpose`）；`scan_in_place=false` 且触发后暂无新鲜目标时会短暂进入 `WAIT_TARGET`（等待目标，不发布非零运动；最多 `in_view_no_target_grace_sec` 默认 1.5s，有目标→`TRACKING`，超时→`_finish(result="no_target")`）。前端状态徽章/进度块已映射 `WAIT_TARGET`（等待视野内目标），六阶段状态轨对未知/扩展状态不高亮任何阶段、不报错。但触发守卫、急停锁存、目标新鲜度（`target_timeout_sec`）、tracking 120 s、任务总超时、`/search/mode` 心跳与 `/cmd_vel_scan` 发零等安全门控全部照旧。`in_view` 的原地扫视是**严格原地**：SCAN 阶段（prime/wait/turn/pause）**不发布任何非零 `linear.x`**（prime 仅零速启动，不做 waypoint 的前向弧线预热；只允许 wz 转向）；扫视一圈（`scan_in_place=true`）未发现目标 → `result="no_target"` 直接结束（不转 nav）；扫视中发现新鲜目标 → TRACKING；TRACKING 丢目标 → `result="target_lost"` 直接结束（不循环重扫）。`in_view` 无目标且 `scan_in_place=false` 时不会发布任何非零运动指令（`_finish` 仍按旧约定向 `/cmd_vel_scan` 发零、mode=stop）。实机风险：去掉前向预热后，Go2 纯转向可能不激发 trot 步态（待真机实测）；为严格保证「原地」不保留 vx。waypoint 模式到航点后的 SCAN 仍保留原有 0.5 s 预热弧线（`0.15, 0.30`）不变。
> 位姿回退规则：`web/server.py` 只记录是否曾收到过 `/amcl_pose`；收到过之后，`STATE['pose']` 只由后续 `/amcl_pose` 更新并始终保留最后已知值（不做过期回退、不设固定超时），`pose_source` 保持 `"amcl"`；只有在从未收到 AMCL（例如 Web 先于 Nav2/AMCL 启动）时，`/utlidar/robot_pose` 才用于回退并置 `"lidar"`。该规则只影响网页展示，不影响 search_manager 的规划起点（规划起点始终要求 `/amcl_pose`）。

### `services` 字段（服务/执行端状态，只读聚合）

`GET /api/status` 附带 `services`，前端「服务状态」卡每 0.5 s 随状态轮询刷新。**不引入任何
启动/执行/写操作接口，也不执行 shell 命令**；只使用已有订阅话题、只读 `/proc` 进程扫描与
（可选的）1314 HTTP 只读探测。心跳缺失/超时/JSON 解析失败一律降级为 `online:false` + 原因，
不会让 `/api/status` 返回 500。

```json
"services": {
  "stale_after_s": { "actuator": 3.0, "wsl_heartbeat": 3.0 },
  "ready": true,
  "actuators_ready": true,
  "all_ready": true,
  "blockers": [],
  "hints": [
    "执行端正常（等待任务授权）：IDLE 下 armed=false 属正常，不会自动运动；触发搜索/任务授权后才会 armed"
  ],
  "wsl": {
    "detector": { "online": true, "age_s": 0.12, "source": "/target/state", "error": "" },
    "cmd_vel_mux": { "online": true, "age_s": 0.04, "source": "/cmd_vel_mux", "error": "" },
    "search_manager": { "online": true, "age_s": 0.6, "source": "/search/progress", "error": "" },
    "web": { "online": true, "age_s": 0.0, "source": "self", "error": "" },
    "nav2": { "online": true, "checked": true, "missing": [], "source": "/proc", "error": "" }
  },
  "jetson": {
    "bridge": {
      "online": true, "heartbeat": "ok", "age_s": 0.4, "error": "",
      "armed": false, "claimed": false, "enable_motion": true, "dry_run": false,
      "state_code": 100, "state_ok": true, "state_fault": false,
      "health_ok": true, "health_fault": false, "estop": false,
      "halted": false, "reason": "idle"
    },
    "servo": {
      "online": true, "heartbeat": "ok", "age_s": 0.3, "error": "",
      "authorized": false, "estop": false, "halted": false,
      "enable": true, "dry_run": false, "state": "INIT", "reason": "idle"
    },
    "camera": {
      "online": true, "checked": true, "source": "1314 /status",
      "frames": 1234, "fps": 15.0, "age_ms": 42.0, "error": ""
    },
    "debug_stream": {
      "online": true, "checked": true, "source": "1314 /status", "error": ""
    }
  }
}
```

#### 顶层判定字段

| 字段 | 含义 |
| --- | --- |
| `stale_after_s` | 新鲜度阈值：`actuator`（bridge/servo 状态心跳，默认 3.0 s）、`wsl_heartbeat`（detector/mux/search_manager 心跳，默认 3.0 s）；均基于 `time.monotonic()` |
| `ready`（= `actuators_ready`） | **执行端是否“可动”**：bridge 在线 && `!estop` && `!halted` && `!state_fault` && `!health_fault` && `state_ok` && `health_ok` && `enable_motion` && `!dry_run`，且 servo 在线 && `!estop` && `!halted` && `enable` && `!dry_run`。**IDLE 下 `armed=false`/`authorized=false` 属正常，不算故障**。`enable_motion`/`dry_run`/servo `enable`/`dry_run` 不满足时也不会显示为可动 |
| `all_ready` | `ready` 且 `blockers` 为空（WSL 关键服务 detector / cmd_vel_mux / search_manager / Nav2、执行端 bridge/servo，以及已探测且离线的相机/推流也正常） |
| `blockers` | 阻止 `all_ready` 的原因列表（中文消息 + 处理方法）；元素 `{service, code, message, hint?}` |
| `hints` | 非阻塞提示：如“执行端正常（等待任务授权）：IDLE 下 armed=false 属正常…”，或 `require_agile_state=false` 时对非 Agile `state_code` 的提醒 |

> 只要 `blockers` 非空，前端顶部显示红色服务警告；典型 blocker：`bridge_offline`（执行端
> bridge 未运行或未上报状态：狗不会动）、`servo_offline`、`bridge_state_not_ready`（如
> `state_code=1001 非 Agile（bridge 拒绝 Move）`）、`bridge_state_fault` / `bridge_health_fault` /
> `bridge_estop`（需 `POST /api/reset` 或 `/search/reset` 复位；`hint` 含复位提示）、
> `bridge_halted`/`servo_halted`（需重启节点）、`bridge_disabled`、`bridge_dry_run`、
> `servo_disabled`、`servo_dry_run`、`detector_offline`、`mux_offline`、`search_manager_offline`、
> `nav2_offline`、`camera_offline`、`debug_stream_offline`。
> 聚合本身异常时仍返回 200：`services.ready/actuators_ready/all_ready=false`，
> `blockers=[{service:"web",code:"services_snapshot_failed",message:"..."}]`，并带 `error` 字段。

#### `wsl` 条目

| 字段 | 含义 |
| --- | --- |
| `detector` | 来源 `/target/state`（detector 10 Hz 发布，即使 `valid=false`）；超过 3 s 无消息 → 离线；从未收到 → 离线 |
| `cmd_vel_mux` | 来源 `/cmd_vel_mux`（mux 20 Hz 持续发，包括零）；超时/从未收到 → 离线 |
| `search_manager` | 来源 `/search/progress`、`/search/state`、`/search/estop`（search_manager 心跳/状态，≥1 Hz）；超时/从未收到 → 离线 |
| `web` | 当前网页后端自身，`online:true`、`age_s:0` |
| `nav2` | 只读扫描 `/proc/*/cmdline`，要求同时存在 `nav2_controller/controller_server`、`nav2_planner/planner_server`、`nav2_bt_navigator/bt_navigator`、`nav2_lifecycle_manager/lifecycle_manager`、`nav2_amcl/amcl`、`nav2_map_server/map_server`；结果缓存 2 s。`online:true`（齐全）/`false`（缺进程，`missing` 列出）/`null`（无法读取 `/proc`，`checked:false`，**不写成在线**） |

心跳条目通用字段：`online`（bool）、`age_s`（距最近消息的 monotonic 秒数，未知为 `null`）、
`source`（话题或检查来源）、`error`（离线/超时原因，正常为空串）。注意这些都是**话题心跳
新鲜度**，不是进程是否存在的直接检查。

#### `jetson.bridge` / `jetson.servo` 条目

- 订阅 `/go2/bridge/status`、`/go2/servo/status`（`std_msgs/String` JSON，节点约 1 Hz 发布）。
- 通用字段：`online`（bool）、`heartbeat`（`ok` / `stale` / `missing` / `invalid`）、`age_s`、
  `error`。超时（> `ACTUATOR_STATUS_STALE_S`，默认 3 s）、从未收到、JSON 解析失败、不是 JSON
  对象、或缺少 `online=true`（包括节点自报 `online=false`）→ `online:false`，`error` 说明原因；
  `heartbeat` 未收到为 `missing`、超时为 `stale`、JSON/字段无效为 `invalid`。
- `bridge` 透传字段（类型/取值见 `src/go2_bridge/README.md`）：`armed`、`claimed`、
  `enable_motion`、`dry_run`、`state_code`（int/null）、`state_ok`、`state_fault`、
  `health_ok`、`health_fault`、`estop`、`halted`、`reason`。
- `servo` 透传字段（见 `src/go2_servo/README.md`）：`authorized`、`estop`、`halted`、
  `enable`、`dry_run`、`state`（`INIT|PRIME|SETTLE|TRACK`）、`reason`。
- 离线时仍返回这些字段（缺省为 `false` / `null` / `""`），但以 `online:false` 为准；前端不会
  把离线心跳展示为在线。
- `state_ok`/`health_ok` 表示**此刻门控是否通过**，`state_fault`/`health_fault` 是**锁存标志**；
  例如 `state_code=1001` 且尚未尝试 arm 时可能是 `state_ok=false, state_fault=false`，
  `blockers` 仍会给出 `bridge_state_not_ready`（bridge 因而拒绝 Move）。

#### `jetson.camera` / `jetson.debug_stream`（可选的 1314 探测）

- 默认对 `http://192.168.123.18:1314/status` 做只读 HTTP GET（`GO2_STREAM_STATUS_URL` 可覆盖
  地址；`GO2_WEB_PROBE_STREAM=0` 可关闭探测）。超时 0.5 s、结果缓存 2 s（在 `STATE['_stream_probe']`，
  `monotonic` 计时），不会每 0.5 s 都阻塞请求。探测不到时：
  - `debug_stream.online=false`、`error` 说明原因（探测失败/非 200/非 JSON）；`blockers` 增加
    `debug_stream_offline`；
  - `camera.online=null`（推流不可达时无法确认相机，**不写在线/离线**）；
  - 探测关闭时两者 `online:null`、`checked:false`，不产生阻断（显示“未知”）。
- 探测成功（HTTP 200 + JSON 对象）：`debug_stream.online=true`；`camera` 以 `/status` 的
  `frames`、`fps`、`age_ms` 判断，`frames > 0` 且 `age_ms` 在 `[0, 5000]` ms 内才 `online:true`，
  否则 `camera.online=false` + `camera_offline` blocker。字段：`frames`、`fps`、`age_ms`、
  `checked`、`source`、`error`。
- 取舍说明：相机状态依赖 1314 推流进程的 `/status`（`frames` 来自其收到的图像帧），**不是
  直接检查相机设备**；1314 不在或探测关闭时显示“未知”，绝不写成在线。

**没有扫描点列表** —— 前端不用画。

---

## GET `/api/search/status`

最近一次搜索任务状态，等价于 `/api/status` 的 `search_job` 字段，无副作用：

```json
{
  "ok": true,
  "search_job": {
    "id": 3,
    "state": "ok",
    "running": false,
    "started_at": 1797331234.125,
    "finished_at": 1797331252.480,
    "exit_code": 0,
    "message": "语音识别完成，已注入词表并触发搜索",
    "stdout_tail": "...",
    "stderr_tail": "",
    "recognized_text": "找红色的杯子",
    "query": "red cup, cup",
    "source": "box.wav"
  },
  "progress": {
    "state": "IDLE",
    "task_id": 4,
    "started_at": 1797331260.5,
    "elapsed_sec": 123.4,
    "waypoints_total": 7,
    "scan_points_total": 25,
    "nav_idx": 2,
    "target_valid": false,
    "target_label": "",
    "timeout_sec": 1800.0,
    "estop": false,
    "search_mode": "waypoint",
    "scan_in_place": false,
    "result": "",
    "options_rev": 7
  }
}
```

前端可直接轮询 `/api/status` 读取 `search_job`，也可单独轮询本接口。
本接口也附带 `progress`（与 `/api/status.progress` 相同；无数据时为 `{}`）。

---

## GET `/api/map`

```json
{
  "width": 501,
  "height": 469,
  "resolution": 0.05,
  "origin": [-11.5, -8.2],
  "image": "/map.png"
}
```

**坐标变换**（前端用）：

```
px = (x - origin_x) / resolution
py = height - (y - origin_y) / resolution      // 图片 y 轴向下
```

画路径 / 位姿 / 航点都按这个换算。

---

## GET `/api/logs`

各服务运行日志的尾部（真实日志，读 `/tmp/*.log`）。行为未变。

查询参数：
- `source`：`search` / `mux` / `detector` / `nav2` / `web`（默认全部）
- `lines`：每个服务返回行数，1~200（默认 40）

```json
{
  "ok": true,
  "logs": [
    { "name": "search", "path": "/tmp/search.log",
      "lines": ["[INFO] ... search_manager ... ", "..."] }
  ]
}
```

对应文件：`/tmp/search.log`、`/tmp/mux.log`、`/tmp/det.log`、`/tmp/nav2.log`、`/tmp/web.log`。
前端约每 2s 轮询（可切服务 / 过滤）。

---

## POST `/api/options`

**设置搜索方式**（视野内逼近 / 原地扫视，**仅原地转向、无前移**）—— 只影响下一次搜索任务，
**不触发任务、不启动 `voice.sh`、不改急停锁存**。成功返回必须等 search_manager 通过
`/search/progress.options_rev` 回显确认（最多约 1.5 s）。

请求（JSON）：

```json
{ "mode": "in_view", "scan_in_place": true }
```

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `mode` | string | `"waypoint"`（默认：原有完整搜索，航点→规划→导航→扫视→跟踪）或 `"in_view"`（视野内逼近：不导航，只对当前视野内目标做视觉伺服） |
| `scan_in_place` | bool | 仅 `in_view` 有意义：视野内无新鲜目标时是否**原地扫视 360°（仅原地转向，无前移）**（`true`）/ 直接报无目标结束（`false`，默认） |

- 可只给其中一个字段（省略字段沿用当前 progress 生效值；progress 尚无生效字段时按服务端
  默认 `waypoint`/`false` 合并），但至少给一个；未知字段忽略。`rev` 由服务端分配，
  客户端传入的 `rev` 会被忽略/覆盖。
- 校验：请求体必须是 JSON 对象；`mode` 只允许 `waypoint` / `in_view`；
  `scan_in_place` 必须是 JSON bool（`1` / `"true"` / `null` 均非法）。
  非法返回 **400**，不发布任何话题（先校验后判忙）。
- 忙锁：`/search/state` 非 `IDLE`、或 `/search/progress.state` 非 `IDLE`、或
  `search_job.running`（`/api/search` / `/api/voice` 的 `voice.sh` 识别任务）时返回 **409**，
  不发布、不递增 rev：`{ "ok": false, "error": "任务进行中，不能修改搜索方式", "busy": true }`。
- 急停锁存中（`estop=true`）**允许**设置（只保存下一次任务选项，不触发搜索、
  不清除/改变锁存）；触发仍被拒绝。
- **分配 rev 并发布**：`rev = max(服务端已分配 rev, 已知 progress.options_rev) + 1`
  （Web 重启后仍大于 search_manager 已接受版本），向 `/search/options` 发布完整 JSON
  `{"mode": ..., "scan_in_place": ..., "rev": rev}`（`std_msgs/String`，紧凑分隔符）。
- **等待确认**：轮询 `/search/progress.options_rev`（`OPTIONS_CONFIRM_TIMEOUT_S = 1.5 s`，
  每 0.02 s 检查）直到 `options_rev == rev`：
  - 确认 → **200**：

```json
{ "ok": true, "confirmed": true,
  "options": { "mode": "in_view", "scan_in_place": true },
  "revision": 7 }
```

  - 超时 → **504**（不更新任何「当前生效」状态，不把请求值写入 effective）：

```json
{ "ok": false, "confirmed": false,
  "error": "搜索管理器未确认（服务未运行或任务进行中），选项未生效",
  "revision": 7 }
```

- **未确认请求（pending）**：超时后该请求仍记为未确认；在其被 progress 回显确认
  （`options_rev >= 该 rev`）或被更新的 options 请求确认/覆盖之前，`POST /api/search`
  与 `POST /api/voice` 返回 **409**：

```json
{ "ok": false, "error": "搜索方式尚未确认，请稍候重试", "options_pending": true }
```

  此时不启动 `voice.sh`；`/api/voice` 在解析/保存上传文件之前就拒绝（不落盘）。
  检查优先级：**急停锁存 409 优先** → options pending 409 → 忙/文件/解析等其它 409/400/413/500。
- `/api/status.search_options` **只以 `/search/progress` 的 `search_mode` / `scan_in_place` 为准**；
  progress 缺失/无这些字段时返回 `mode=null`、`scan_in_place=null`、`confirmed=false`、
  `revision=null`（不回退请求值），`pending` 表示是否有未确认 options 请求。

| HTTP | 条件 | 响应 |
| --- | --- | --- |
| 200 | 已发布且 progress 回显 `options_rev == rev` | `{"ok":true,"confirmed":true,"options":{"mode":"...","scan_in_place":true},"revision":7}` |
| 400 | 非法 JSON / 非对象 / 字段非法 / 空对象 | `{"ok":false,"error":"..."}` |
| 409 | 搜索任务进行中 | `{"ok":false,"error":"任务进行中，不能修改搜索方式","busy":true}` |
| 504 | 发布后约 1.5 s 内未收到 `options_rev` 回显（服务未运行/任务进行中） | `{"ok":false,"confirmed":false,"error":"搜索管理器未确认（服务未运行或任务进行中），选项未生效","revision":7}` |
| 500 | `NODE` 未就绪 / 发布异常 | `{"ok":false,"error":"..."}` |

> `search_manager` 侧只在 IDLE 且非忙时接受 `/search/options`；任务中收到会 warn 并
> **丢弃**（不排队到下次），非法 JSON / 未知 mode / 非 bool / 非法 rev 忽略并 warn；
> 拒绝/丢弃**不更新 rev/选项**。接受时记录并回显 `rev`（无 `rev` 的旧格式/直发消息仍接受，
> 由 manager 内部自增），并在 `/search/progress.options_rev` 发布最近一次成功接受的版本
> （默认 `0`）；`rev` 须严格大于已接受版本，旧/重复请求被忽略（warn）。启动默认 `waypoint`/`false`。
> `/api/search` 与 `/api/voice` 的触发行为本身不变，开始任务时使用当前生效选项；
> 仅在存在未确认 options 请求时额外返回上述 409。

### `in_view` 状态流与安全边界

- 有新鲜目标（`target_valid` 且 age ≤ `target_timeout_sec`）→ 直接 `TRACKING`
  （mode=servo；到位 `stand_down` 逻辑不变）；不进入 `INIT_WAIT` / `PLANNING` / `NAV`。
- 无目标且 `scan_in_place=true` → `SCAN`（mode=scan，**严格原地**：prime 0.5s 仅零速启动、
  **无前向弧线预热**；wait → 每方向**仅 wz** turn/pause）；SCAN 任意阶段发现新鲜目标 →
  TRACKING；扫完一圈（`scan_sectors` 个方向）仍无目标 → `_finish(result="no_target")`
  （**不转 nav/下一航点**）。
- **`in_view` 的 SCAN 阶段（prime/wait/turn/pause）不发布任何非零 `linear.x`**（只允许
  `wz` 转向；prime 与前向预热弧线已去掉）。无目标且 `scan_in_place=false` → 直接
  `_finish(result="no_target")` 回 IDLE（不发布任何非零 `/cmd_vel_scan`、不发布非 stop 的
  mode、无 path/nav goal）。
- **waypoint 模式保持原行为**：到航点后的 SCAN 仍保留原有 0.5 s 前向预热弧线
  （`/cmd_vel_scan` `(vx=0.15, wz=0.30)` 约 0.5 s）→ wait → turn/pause。
- **实机风险**：`in_view` 去掉前向预热弧线后，Go2 纯转向可能不激发 trot 步态（真机待实测）；
  为严格保证「原地」不保留 vx。后续真机联调若确认纯转向无法启动步态，需另行设计安全方案，
  不得在 `in_view` 偷偷恢复前向 vx。
- TRACKING 目标不新鲜/`valid=false` → `_finish(result="target_lost")`（不循环重扫）；
  到位 `stand_down` → `done`；tracking 120s 超时 → `timeout`；任务总超时 → `timeout`；
  `/search/abort` 锁存 → `estop`。
- **不调用任何 Nav2 action / 不发 nav goal / 不发 `/initialpose`**；不需要航点、AMCL、
  `/utlidar/robot_pose`。`_finish` 仍取消 nav/plan（无 handle 时无害）、`/cmd_vel_scan` 发零、
  mode=stop、state=IDLE（与旧流程一致）。
- 保持不变的安全门控：`/search/trigger` 仍要求 IDLE + 词表非空 + 非急停锁存
  （`/target_query` 仍只注入）；`/search/abort` 仍锁存且只有 `/search/reset` 才清除；
  `/search/estop` 变化立即发 + 0.5s 重发；目标新鲜度 `target_timeout_sec=1.5`（H-04）；
  任务总超时 `task_timeout_sec=1800`（`in_view` 从任务开始即计时）；tracking 120s；
  `/search/mode` 0.2s 心跳（IDLE→stop、SCAN→scan、TRACKING→servo）；scan 档仍走
  `/cmd_vel_scan` 并由 mux 选路；`start_parameter_services=False`（不以 ros2 param 做开关，
  不新增参数服务）。

---

## POST `/api/search`

**触发搜索** —— 后端用固定 `/mnt/d/project/ros/go2/.tmp/box.wav` 走 `~/go2/voice.sh`
（whisper → `/target_query` 注入词表 → **`/search/trigger` 显式触发**）。

> 2026-12-15 起：`/target_query` 只注入词表，不再触发搜索（空串只清词表）；触发只认 `/search/trigger`，且要求词表非空。

**行为**：
0. **急停锁存检查**（优先于文件检查）：若 `STATE['estop']` 为 `true`（search_manager 急停锁存），返回 **HTTP 409**，**不启动 `voice.sh`**：

```json
{ "ok": false, "error": "急停锁存中，需先复位", "estop": true }
```

   需先 `POST /api/reset` 并等 `/api/status.estop` 变为 `false`，再重新触发。
0.5. **搜索方式未确认检查**（急停之后、忙锁之前）：若存在已请求但尚未被 progress 确认的
   `/api/options` 请求（`/api/status.search_options.pending == true`），返回 **HTTP 409**
   `{"ok": false, "error": "搜索方式尚未确认，请稍候重试", "options_pending": true}`，
   不启动 `voice.sh`。
1. 检查 `~/go2/voice.sh` 与 `box.wav`，缺失时返回 **HTTP 500** `{"ok": false, "error": "voice.sh 不存在"}` / `{"ok": false, "error": "box.wav 不存在"}`（与旧版一致）。
2. 后台 daemon 线程执行 `bash voice.sh box.wav`（`Popen(..., start_new_session=True)`，stdout/stderr 用管道收集，不阻塞请求线程），**立即返回**。
3. 若已有任务 `running`，不重复启动 `voice.sh`，返回 **HTTP 409**：

```json
{
  "ok": false,
  "busy": true,
  "running": true,
  "message": "已有搜索任务在执行",
  "error": "已有搜索任务在执行",
  "search_job": { "id": 3, "state": "running", "...": "..." }
}
```

4. 正常开始返回 **HTTP 200**：

```json
{
  "ok": true,
  "running": true,
  "message": "已开始后台语音识别（voice.sh，约 10–30 s）",
  "search_job": { "id": 3, "state": "running", "...": "..." }
}
```

> 结果不回在这里，而是通过 `GET /api/status` 的 `search_job` 或 `GET /api/search/status` 读取：
> - **成功**：`state: "ok"`、`exit_code: 0`，`recognized_text` / `query` 为解析出的「识别结果」/「目标词表」，`message` 为完成提示，输出尾部在 `stdout_tail` / `stderr_tail`。
> - **失败**：`state: "error"`，`message` 含退出码与关键原因（如 `没从这句话里解析出目标物体`、`Traceback`），`stderr_tail` / `stdout_tail` 保留尾部输出；`exit_code` 非 0。
> - **超时**：默认单次最长 120 s（环境变量 `GO2_SEARCH_TIMEOUT` 可调），超时会终止 `voice.sh` **整个进程组**并记 `state: "error"`、`message` 含「超时」、`exit_code` 可能为 `-9`/负数。
> - **急停中止**：`POST /api/stop` 会先锁存 `/search/abort`，再终止正在运行的 `voice.sh` 进程组并把该任务定格为 `state: "error"`、`message` 含「急停中止」、`running: false`、`finished_at` 非空；被杀线程的结束回调不会把状态写回 `ok`。
> - 若 `voice.sh` 退出码为 0 但输出里没有「目标词表: ...」，仍记 `ok`，`message` 会注明「未从输出解析到目标词表」。
> - 解析依赖 `voice.py` 的输出格式：`识别结果: ...`、`目标词表: ...`；输出按 UTF-8 解码（`errors='replace'`）。
> - 任务期间再次 `POST /api/search` 返回 409；前端在 `running` 期间禁用「触发搜索」按钮并显示已运行秒数。
> - 本接口启动的 `search_job.source` 为 `"box.wav"`；返回体中的 `search_job` 也带该字段。
> - 后端把启动逻辑抽成公共 `_start_voice_job(audio_path, source)`：`/api/search` 跑固定
>   `box.wav`，`POST /api/voice` 跑上传音频（`source: "web_voice"`），两者共用忙锁、
>   超时（默认 120 s，`GO2_SEARCH_TIMEOUT` 可调）、`/api/stop` 杀进程组与 SIGTERM 清理。

> 网页语音输入（浏览器录音 / 上传音频文件）见下一节 `POST /api/voice`；固定 `box.wav` 的
> 「触发搜索」仍保留，行为与消息文案兼容。

---

## POST `/api/voice`

**网页语音输入** —— 浏览器录音（MediaRecorder）或上传音频文件 → 后端保存到
`~/go2/voice_uploads/` → `~/go2/voice.sh`（whisper 识别 → `/target_query` 注入词表 →
**`/search/trigger` 显式触发**）。

与 `POST /api/search` 共用同一套 `search_job`、`SEARCH_LOCK`、超时、进程组终止与急停逻辑：
同一时刻只允许一个 `running`；结果（识别文本 / 词表 / 失败原因 / 急停中止 / `source`）从
`GET /api/status.search_job` 或 `GET /api/search/status` 读取。

### 请求（二选一）

1. **`multipart/form-data`，字段名 `file`（推荐）**：
   - 文件名需带扩展名 `wav` / `webm` / `ogg` / `mp3` / `m4a`（仅用于校验/推断格式，
     **绝不用于生成保存路径**；客户端文件名可带任意目录，服务端只取扩展名）；
   - `Content-Type` 白名单：`audio/wav`、`audio/x-wav`、`audio/wave`、`audio/vnd.wave`、
     `audio/webm`、`video/webm`、`audio/ogg`、`audio/mpeg`、`audio/mp3`、`audio/mp4`、
     `audio/x-m4a`、`audio/m4a`、`application/octet-stream`（后者需带白名单扩展名）；
     带参数（如 `audio/webm;codecs=opus`）会先去参数再判断；
   - 扩展名与 `Content-Type` 能互相推断但不一致（如 `a.wav` + `audio/webm`）→ 400；
   - 文件名无扩展名时可由白名单 `Content-Type` 推断。
2. **`audio/*` 原始请求体**（如 `Content-Type: audio/webm;codecs=opus`）：
   扩展名由 MIME 推断（`audio/webm`→webm、`audio/ogg`→ogg、`audio/wav`/`audio/x-wav`→wav、
   `audio/mpeg`→mp3、`audio/mp4`/`audio/x-m4a`→m4a）；不带 multipart。

### 限制与保存

| 项 | 值 / 行为 |
| --- | --- |
| 单文件大小上限 | **10 MB**（`GO2_VOICE_MAX_BYTES` 环境变量可调，最小 1024 字节；超过 → HTTP 413） |
| 整个请求体硬上限 | 文件上限 + 256 KB（multipart 余量；Flask `MAX_CONTENT_LENGTH`，超过 → JSON 413） |
| 空文件 / 缺字段 / 非白名单格式 | HTTP 400 |
| 时长 | 后端不探测时长（只按大小限制）；前端录音最长 **15 s**，到时自动停止并上传 |
| 保存路径 | `~/go2/voice_uploads/voice_<epoch_ms>.<ext>`（目录不存在自动创建；只由服务端生成；同一毫秒同名重试加 `_1`…，`O_EXCL` 防覆盖） |
| 旧文件清理 | 每次上传后按 mtime 只保留最近 **20** 个（`VOICE_MAX_FILES`），超出删除最旧；清理失败静默忽略、不影响任务；正在运行的任务文件不会被删（刚保存的最新文件受保护） |
| 中间文件 | 不做转码，因此没有中间产物；任务结束后上传文件按上述数量上限滚动保留 |

### 响应

**成功（HTTP 200，异步立即返回；后台 daemon 线程执行 `voice.sh`）**：

```json
{
  "ok": true,
  "running": true,
  "message": "已开始后台语音识别（voice.sh，约 10–30 s）",
  "search_job": {
    "id": 4,
    "state": "running",
    "running": true,
    "started_at": 1797331300.123,
    "finished_at": null,
    "exit_code": null,
    "message": "已开始后台语音识别（voice.sh，约 10–30 s）",
    "stdout_tail": "",
    "stderr_tail": "",
    "recognized_text": "",
    "query": "",
    "source": "web_voice"
  }
}
```

**错误响应**：

| HTTP | 条件 | 响应示例 |
| --- | --- | --- |
| 400 | 缺 `file` 字段 / 既非 multipart 又非 `audio/*` / 空文件 / 扩展名或 Content-Type 不在白名单 / 两者不一致 / 无法推断格式 | `{ "ok": false, "error": "缺少音频文件（multipart 字段名 file）" }`、`{ "ok": false, "error": "音频文件为空" }`、`{ "ok": false, "error": "不支持的音频格式：仅支持 wav / webm / ogg / mp3 / m4a" }`、`{ "ok": false, "error": "不支持的音频 Content-Type：text/plain" }`、`{ "ok": false, "error": "文件扩展名与 Content-Type 不一致" }` |
| 409 | 急停锁存中（优先于解析/保存，不落盘、不启动 voice） | `{ "ok": false, "error": "急停锁存中，需先复位", "estop": true }` |
| 409 | 存在未确认的 options 请求（急停之后、忙锁/解析/保存之前；不落盘、不启动 voice） | `{ "ok": false, "error": "搜索方式尚未确认，请稍候重试", "options_pending": true }` |
| 409 | 已有任务 `running`（`/api/search` 或 `/api/voice` 启动的均算；同一时刻只允许一个） | `{ "ok": false, "busy": true, "running": true, "message": "已有搜索任务在执行", "error": "已有搜索任务在执行", "search_job": { "id": 4, "state": "running", "...": "..." } }` |
| 413 | 音频文件 > 10 MB 或整个请求体超过硬上限 | `{ "ok": false, "error": "音频文件过大（上限 10 MB）" }`（整体超限时可能是 `"请求体过大（音频文件上限 10 MB）"`，均为 JSON） |
| 500 | `voice.sh` 不存在 / 保存失败 / 后台线程启动失败 | `{ "ok": false, "error": "..." }` |

> `estop` / `busy` 在解析请求体与落盘前检查（避免浪费上传/写盘）；解析后调用公共
> `_start_voice_job` 时会在锁内再检查一次，若竞态输给另一个任务或急停，会删除刚保存的
> 上传文件并返回对应 409。
> 任务执行失败（`voice.py` 非 0 退出、未解析出目标词表、音频损坏导致 PyAV 解码失败等）
> **不是** 同步 HTTP 错误：返回 200 后由 `search_job.state = "error"`、`message`、
> `exit_code`、`stdout_tail` / `stderr_tail` 反映。

### 音频格式与转码方案（基于 WSL 只读探查 + 实测）

| 探查项 | 结果 |
| --- | --- |
| `which ffmpeg ffprobe`（WSL） | 均找不到（exit 1）；**不依赖系统 ffmpeg** |
| `~/go2/venv/bin/python3` 导入 | `av` 17.1.0、`faster_whisper` 1.2.1、`ctranslate2` 4.9.3 均可用 |
| 系统 `python3` 导入 | 无 `av` / `faster_whisper` / `ctranslate2`；但 `voice.sh` 通过 `PYTHONPATH` 注入 venv site-packages，实际运行正常 |
| PyAV 解码器 / 容器 | 解码器 `opus` / `vorbis` / `mp3` / `aac` / `pcm_s16le` 可用；容器 `webm` / `ogg` / `mp3` / `mp4` / `wav` 可用 |
| `faster_whisper.audio.decode_audio` 实测 | 用 PyAV 编码的 webm(libopus) / ogg(libopus) / mp3(libmp3lame) / m4a(AAC) / wav(PCM) 全部解码成功（返回非空 PCM 数组）；不加载 whisper 模型 |

**结论与实现**：采用 **「后端直接保存上传文件、`voice.py` 由 faster-whisper 内置 PyAV 解码」**
方案，**不做 ffmpeg 转码、不需要前端 WebAudio 转 16k WAV**：

- Chrome / Edge `MediaRecorder` → `audio/webm;codecs=opus` → `.webm`；
- Firefox `MediaRecorder` → 优先 `audio/ogg;codecs=opus`（若支持）否则 webm/ogg → `.ogg` / `.webm`；
- Safari `MediaRecorder` → `audio/mp4` → `.m4a`；
- `<input type="file">` 上传 wav / webm / ogg / mp3 / m4a 原样保存；
- 后端把保存路径直接作为 `bash ~/go2/voice.sh <audio_path>` 的参数，`scripts/voice.py`
  的 `transcribe(path)` 保持原接口（faster-whisper 自行解码）。`voice.py` 的 CLI 兼容性不变，
  仅更新了 docstring 中的格式说明。

### 浏览器安全上下文与前端交互

- **安全上下文**：`navigator.mediaDevices.getUserMedia` + `MediaRecorder` 只在 HTTPS 或
  `localhost` 可用。常用地址 `http://192.168.123.20:8000` 在 Chrome 中是**非安全上下文**
  （`window.isSecureContext === false`、`navigator.mediaDevices` 不可用）。前端此时显示明确
  中文提示，并保留 `<input type="file" accept="audio/*,.wav,.webm,.ogg,.mp3,.m4a">` 的
  **上传音频文件**兜底（选择文件后直接 `POST /api/voice`；保留「上传并识别」按钮用于失败重试）。
- 提示中给出两种启用麦克风的办法：改用 `http://localhost:8000`（WSL 端口转发可用时），
  或给 Chrome 加启动参数
  `--unsafely-treat-insecure-origin-as-secure=http://192.168.123.20:8000` 后重启
  （提示按当前 `location.origin` 生成）。
- 前端「语音输入」卡（位于「最近搜索任务」卡下方）：
  - 「开始录音 / 停止并识别」：`getUserMedia({audio:true})` + `MediaRecorder`；录音中显示
    「录音中 mm:ss / 00:15」计时，最长 15 s 自动停止并上传；「取消录音」丢弃本次录音；
    MIME 依次探测 `audio/webm;codecs=opus`、`audio/ogg;codecs=opus`、`audio/webm`、
    `audio/ogg`、`audio/mp4`，文件名与扩展名随实际 MIME 生成（webm/ogg/m4a）；
  - 「上传音频文件」：选择后立即 `FormData`（字段 `file`）提交，提交成功后清空选择便于重选；
  - 权限被拒 / 无设备 / 被占用 / 初始化失败 / 上传失败 / 409 `estop` 或 `busy` 都会 toast +
    客户端事件日志；录音中若 `/search/estop=true` 或别的搜索任务开始，自动取消录音；
  - `estop=true` 时禁用录音、文件选择与「上传并识别」并提示先复位；
  - 与「触发搜索」共用 running 状态：`/api/voice` 或 `/api/search` 任一任务运行时，录音、
    选择文件、上传与「触发搜索」均禁用；语音输入卡的徽章显示「录音中 / 上传中 / 识别中… /
    急停锁存 / 仅上传文件 / 待机」等；
  - 成功上传后把返回的 `search_job`（`source: "web_voice"`）立即渲染到「最近搜索任务」卡；
    识别文本、词表、退出码、`message`、stdout/stderr 尾部以及失败/急停中止都沿用该卡展示，
    `job-meta` 会显示「来源 网页语音 / box.wav」。
- 后端上传接口**没有登录/token/CSRF/TLS**；请只在受控局域网使用。

### curl 示例（WSL）

```bash
# multipart，字段名 file
curl -F "file=@/tmp/test.wav;type=audio/wav" http://127.0.0.1:8000/api/voice
# 原始 audio/* 请求体
curl -H "Content-Type: audio/webm;codecs=opus" --data-binary @/tmp/test.webm \
     http://127.0.0.1:8000/api/voice
```

---

## POST `/api/stop`

**锁存式急停**—— 成功后返回 `{ "ok": true }`，顺序：

1. **先锁存**：向 `/search/abort`（`std_msgs/Empty`）连发 3 次（间隔 0.05 s 抗丢失）。
   `search_manager` 置急停锁存并 `_finish()`（取消导航、发零、`/search/mode=stop`、回 IDLE），
   并发布 `/search/estop=true`；`cmd_vel_mux` 也置锁存、强制 `mode=stop`、忽略后续所有
   `/search/mode`（含 nav/scan/servo 心跳）并持续发零；Jetson 的 `go2_bridge` / `go2_servo`
   同样订阅 `/search/abort` 并锁存（bridge：disarm + StopMove + 归还一次控制权；servo：
   撤销授权、只输出零、回 INIT），忽略后续 arm/servo 心跳直到复位。
2. **终止语音进程**：立即终止正在运行的 `voice.sh` **整个进程组**
   （`Popen(..., start_new_session=True)` → `os.killpg` SIGTERM → 短暂等待 → SIGKILL），
   包括 bash 拉起的 whisper / 子进程，避免其继续发 `/target_query` + `/search/trigger`。
   **`/api/search`（box.wav）与 `/api/voice`（网页上传）启动的任务共用同一个 `_VOICE_PROC`，都会被终止。**
3. **定格任务状态**：若当时有运行中的搜索任务，`search_job` 置为
   `state: "error"`、`running: false`、`finished_at` 非空、`message` 含「急停中止」；
   `_run_search_job` 线程随后退出时不会覆盖回 `ok`/其它错误。无运行中任务时保留历史。
   `source` 字段保留原值（`web_voice` / `box.wav`）。
4. 向 `/search/mode` 发 `stop`（mux 归零；即使 mux 没收到锁存也立即停转发）。

> 只发 `/search/mode=stop` 不够：search_manager 的授权心跳会在 0.2s 内把档位发回去；
> 且不终止 voice 进程会让它在急停后仍可能注入词表/发触发（虽然锁存会拒绝触发）。
> 命令行急停：`ros2 topic pub --once /search/abort std_msgs/msg/Empty "{}"`。
> 急停锁存是**持久的**，必须显式复位（`POST /api/reset` 或 `/search/reset`）才解除。

---

## POST `/api/reset`

**急停复位**—— 向 `/search/reset`（`std_msgs/Empty`）连发 3 次（间隔 0.05 s），
清除 `search_manager`、`cmd_vel_mux` 与 Jetson `go2_bridge` / `go2_servo` 的急停锁存
（bridge 同时清除 `_state_fault` / `_health_fault` 锁存，但不清 `_halted`；**复位不自动
arm/授权/触发**，还需新的新鲜 `/search/mode` 心跳与状态/健康门通过）；**不触发搜索**，仍需显式
`POST /api/search` / `/search/trigger`。接口幂等：

```json
{ "ok": true, "message": "已发送急停复位（/search/reset），等待 /search/estop=false" }
```

> 返回值不代表锁存已解除（以 ROS 实际状态为准）；前端随后轮询
> `GET /api/status.estop` 确认变为 `false` 后才恢复「触发搜索」按钮。
> 只清除锁存，不会自动开始任务；`search_job` 保留最近一次历史。

---

## 急停相关 ROS 话题协议（WSL search_manager / cmd_vel_mux / web 与 Jetson bridge / servo 共用）

| 话题 | 类型 | 方向 | 语义 |
| --- | --- | --- | --- |
| `/search/abort` | `std_msgs/Empty` | 任意节点 → search_manager / cmd_vel_mux / (Jetson bridge / servo) | 急停请求：**锁存**到显式复位；search_manager 立即 `_finish()`（取消导航、发零、mode=stop、IDLE）；mux 立即 mode=stop 并忽略 mode 心跳；不是一次性 |
| `/search/reset` | `std_msgs/Empty` | 操作者/Web → 同上 | 仅清除急停锁存（search_manager / mux / Jetson bridge / servo；bridge 另清 `_state_fault`/`_health_fault`，不清 `_halted`）；**不触发任务、不自动 arm/授权**；mux 清除后仍保持 stop，直到收到新的非 stop 心跳 |
| `/search/estop` | `std_msgs/Bool` | search_manager → web/其它观察者 | 锁存状态 `true/false`；变化立即发布 + 周期（≤1 s）重发；Web 把它写入 `/api/status.estop`（仅反映 search_manager 的急停锁存，不直接暴露 bridge/servo 内部 `_state_fault`/`_health_fault`） |
| `/search/options` | `std_msgs/String`（JSON） | Web（`POST /api/options`）/ 操作者 → search_manager | 搜索方式 `{"mode":"waypoint"\|"in_view","scan_in_place":bool,"rev":int（可选）}`（可只给其中一个字段）。仅 IDLE 且非忙时接受，接受时在 `/search/progress.options_rev` 回显最近成功接受的 rev（无 rev 时内部自增；rev 须严格大于已接受版本，旧/重复请求忽略）；任务中 warn 并丢弃；非法 JSON/未知 mode/非 bool/非法 rev 忽略并 warn；拒绝/丢弃不更新 rev/选项；不改状态/不触发任务/不影响急停锁存。默认 `waypoint`/`false` |

> 心跳超时（`/search/mode` 1 s 无消息 / 源 0.5 s 无数据）回 stop **不会**置急停锁存；
> 锁存只有 `/search/reset` 才清除。`WebNode` 在 SIGTERM 退出前也会先终止活动 `voice.sh` 进程组。

---

## 航点管理

### POST `/api/waypoints`

添加一个航点（世界坐标）：

```json
{ "x": 4.91, "y": 0.24 }
```

返回 `{"ok": true, "message": "add 4.91 0.24"}`。
后端发 `/waypoints_cmd` = `add 4.91 0.24` → search_manager 追加并写回 `~/go2/waypoints.txt`。

### DELETE `/api/waypoints/<idx>`

删除指定航点。**idx 是 0-based**，对应 `/api/status` 的 `waypoints` 数组下标
（前端显示编号 1-based 时记得减 1）。

返回 `{"ok": true, "message": "delete 0"}`（`message` 回显 `delete <idx>`）。

### DELETE `/api/waypoints`

清空所有航点。

---

## 词表注入 / 清除

### POST `/api/query`

注入检测词表（英文，逗号分隔）：

```json
{ "text": "red cup,cup" }
```

**`text` 为空字符串 = 清除词表**（detector 停止检测，`target.valid` 恒为 false）：

```json
{ "text": "" }
```

返回 `{"ok": true, "text": "..."}`。后端只发 `/target_query`（`text.strip()`），**不触发搜索**。

> ⚠️ 注入/清除词表**不会触发搜索**（2026-12-15 起）。任务触发只走 `POST /api/search` 或直接发 `/search/trigger`（且要求词表非空）。
> 当前生效词表请读 `GET /api/status` 的 `query` 字段（后端订阅 `/target_query` 实时缓存，空串 = 空）。

---

## 检测画面（MJPEG）

前端 `STREAM_URL = http://192.168.123.18:1314/stream`（保持不变）。

**1314 的 `/stream` 与 `/video` 等价**（由 `stream_node` 提供，见 `go2_debug_stream`）。
Flask 后端不代理 MJPEG；前端带看门狗与失败重试（约 6 s 重连）。

---

## 前端实现要点（当前 `index.html`）

- 单页 `index.html`（内联 CSS/JS，纯离线无外链，系统字体 + 内联 SVG），浅白/暖米色纸感主题
- **服务状态卡**（页面顶部、最近搜索任务卡上方，数据来自 `GET /api/status.services`，随 0.5 s 轮询刷新）：逐项显示检测器、cmd_vel_mux、search_manager、Nav2、Web 后端、执行端 bridge（armed/claimed/state_code/state_ok/state_fault/health_ok/health_fault/estop/halted/reason）、执行端 servo（authorized/state/enable/dry_run/estop/halted/reason）、相机（1314 帧）、调试推流 1314，带「在线/离线/未知」徽章与原因；`blockers` 非空时在页面顶部显示红色警告（如“执行端 bridge 未运行或未上报状态（狗不会动）”“state_code=1001 非 Agile（bridge 拒绝 Move）”“急停/故障锁存需复位”），并列出处理 hint；`ready`/`all_ready` 同时展示在卡头；IDLE 下 `armed=false`/`authorized=false` 不误报为故障。旧后端无 `services` 字段时全部显示「未知」并提示旧后端，不报错。
- **启动方法区**（服务状态卡内可折叠 `<details>`，只展示可复制命令 + 复制按钮，**不提供网页执行按钮**）：启动前检查（Jetson 外部 systemd `go2-patrol-web`/`go2-patrol-sensors`/`go2-speech` 是否 inactive、`python3 ~/go2_docker/check_go2_state.py` 必须 `state_code=100`、停止/恢复外部栈命令）、完整一键启动 `bash ~/go2/start_search.sh`（会真正使能执行端）、只启动 WSL 栈 `bash ~/go2/run_wsl_stack.sh`、只启动 Jetson bridge/servo 的两条 `ssh unitree@192.168.123.18 "setsid nohup bash /home/unitree/go2_docker/run_jetson_stack.sh ... > /tmp/bridge.log|servo.log ..."` 命令（与 `scripts/start_search.sh` ⑤⑥ 一致）、启动后检查清单（状态徽章、state_code=100、日志路径 `/tmp/bringup.log`、`/tmp/det.log`、`/tmp/nav2.log`、`/tmp/mux.log`、`/tmp/search.log`、`/tmp/web.log`、`/tmp/cam_comp.log`、`/tmp/bridge.log`、`/tmp/servo.log` 与安全提醒：外部栈必须已停、遥控器在手）。
- 客户端事件日志记录服务 online/offline/unknown 变化与执行端 reason/state_code 变化（按 key 节流 4–5 s，避免刷屏）；首次观察只建基线不写日志。
- 顶栏（触发搜索 / 急停）、最近搜索任务卡（含急停锁存行与「搜索方式」开关）、**语音输入卡**（网页录音 / 上传音频 → `POST /api/voice`；安全上下文不可用时显示中文提示并保底上传文件；录音最长 15 s，带计时/取消/上传状态，与搜索任务 running / 急停锁存联动）、态势三卡（模式/状态与状态轨、识别目标、速度与位姿）、地图 canvas（底图 `/map.png` + plan + pose + waypoints；悬停坐标、点击加航点）、检测画面 MJPEG、航点管理、检测词表、客户端事件日志（最多 200 条）、全宽真实服务日志面板（`GET /api/logs`，2 s 刷新，可切 source）、页脚
- **当前词表**：检测词表卡顶部显示 `GET /api/status.query`（空时显示「空（未注入 / 已清除，不触发搜索）」）；本页最近一次下发仅作补充，并记录词表变化到客户端事件日志
- **搜索任务反馈**：顶部「最近搜索任务」卡显示 `search_job`（`/api/search` 与 `/api/voice` 共用）：状态徽章（空闲/进行中/成功/失败）、来源（`web_voice` → 「网页语音」/ `box.wav`）、已运行时间（每秒刷新）、识别文本、目标词表、退出码、`message`、可滚动的 stdout/stderr 尾部（≤20 行 / ≤4 KB 截断，滚动不撑破布局）
- **搜索方式开关**：「最近搜索任务」卡内新增「搜索方式」块（`POST /api/options`）：「视野内逼近（不导航）」开关（开=`in_view` / 关=`waypoint`）与「原地扫视（仅原地转向，无前移）」开关（`scan_in_place`，仅 `in_view` 时可用；`waypoint` 下灰显并提示仅视野内生效）；**生效值只来自 `/api/status.search_options`（`mode`/`scan_in_place`/`confirmed`/`revision`/`pending`）**，不保存/显示 requested 为生效值；切换时显示「确认中…」并禁用两个开关，POST 返回 `confirmed:true` 后按响应/下一次 `/api/status` 的 effective 更新；400/409/504/超时均 toast + 客户端日志 + 刷新 `/api/status`（保持旧生效值）；`search_options.confirmed=false` / `mode=null`（search_manager 未运行/无 progress）或 `pending=true` 时显示「未确认/未知」并禁用「触发搜索」与语音录音/上传并提示「搜索方式未确认（搜索管理器未运行/未响应）」；搜索任务进行中（`search_job.running` 或 state/progress 非 IDLE）两个开关禁用；急停锁存中可切换但不触发任务（与后端一致）
- **任务进度**：「最近搜索任务」卡下方显示 `/api/status.progress`（来自 `/search/progress`）：状态徽章、任务号、航点数、扫视点（当前点/总数，`nav_idx` 0-based 换算为 1-based 显示）、已运行秒数、总超时上限与剩余时间、目标标签、搜索方式（`search_mode` + `scan_in_place`）与结果（`result`）；无数据（`{}`）或旧后端无该字段时整块隐藏，不影响原布局；`options_rev` 由后端用于确认 options，不在进度块单独展示
- **结果提示**：`progress` 变为 `IDLE` 且带非空 `result`（以及 task 变化）时，把结果文案写入客户端事件日志并 toast（`no_target` → 无目标（未找到，已停止）、`target_lost` → 目标丢失，已停止、`done` → 已完成（到位趴下）、`timeout` / `estop` / `failed` 等），不依赖 `search_job`（`voice.sh` 识别完成后 job 可能已 `ok`，而 search_manager 任务仍在进行）
- **位姿来源**：速度与位姿卡的航向行显示 `pose_source` 小标签（`amcl` map 系 / `lidar` 回退（仅从未收到 AMCL 时）/ `—`），不改卡片布局
- 「触发搜索」在任务 `running` 期间禁用并显示「搜索进行中…」，完成后恢复；成功/失败结果在客户端事件日志与 toast 中提示；`estop=true` 时禁用并显示「急停锁存中」。搜索方式未确认（`confirmed=false` / `mode=null`）或存在未确认切换（`pending=true`）时禁用并显示「搜索方式未确认」，同时禁用语音录音/上传并提示原因；语音输入的录音/上传按钮同样受 `running`、`estop` 与搜索方式确认状态约束；后端对 pending 的 `/api/search`/`/api/voice` 同样返回 409（前端先拦截，后端兜底）
- **急停锁存**：`/api/status.estop=true` 时「最近搜索任务」卡显示红色「急停锁存中」徽章与「复位急停」按钮（调用 `POST /api/reset`，随后轮询直到 `estop=false`）；进入锁存/解除写入客户端事件日志并 toast；复位不会自动开始搜索
- 「急停」按钮调用 `POST /api/stop`（锁存 `/search/abort` + 终止 `voice.sh` 进程组 + `mode=stop`）；成功/失败均有 toast 与事件日志（失败提示常驻）
- 每 0.5 秒 `fetch('/api/status')` 刷新；地图坐标变换见 `GET /api/map`
- 服务日志每 2 s 拉取；客户端事件日志仅存于本页内存

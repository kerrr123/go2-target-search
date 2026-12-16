# go2 自动化回归测试（纯本地）

本目录包含「语音指令目标搜索」的回归测试。测试仅在 `tests/` 下新增或修改文件，不直接修改生产代码，也不触碰运行中的服务。

测试是**纯本地单元测试**：用 stub 替代 ROS 2 运行时与消息类型，用假时钟驱动逻辑；不创建真实 ROS 节点、不占 DDS 话题、不加载 YOLO/模型、不连接 Jetson、不发布任何运动指令、不启动/停止/重启现有服务。WSL 里正在运行的 Nav2 / detector / mux / search_manager / web 不会被触碰。当前共 6 组 **262 个用例**（search_manager 96 / web 后端 42 / bridge 55 / servo 42 / cmd_vel_mux 17 / detector 10）。

## 运行方法

WSL 内执行（推荐，脚本自动进入仓库根目录）：

```bash
bash /mnt/d/project/ros/go2/tests/run_tests.sh
```

也可以从 Windows 侧调用：

```powershell
wsl -e bash -lc "bash /mnt/d/project/ros/go2/tests/run_tests.sh"
```

脚本行为：
- 先 source `/opt/ros/humble/setup.bash` 与 `$HOME/go2/install/setup.bash`；文件不存在或 source 失败只告警、不失败（测试本身用 stub，不依赖真实 ROS 运行时）。
- 自动 `cd` 到仓库根目录，退出码即测试成败（0=全部通过）。
- 优先用 `python3 -m pytest tests -v -p no:cacheprovider`；pytest 不可用时回退 `python3 -m unittest discover -s tests -p 'test_*.py' -v`。
- 设置 `PYTHONDONTWRITEBYTECODE=1`，并用 `-p no:cacheprovider` 避免在仓库根生成 `.pytest_cache` 或在生产目录生成 `__pycache__`。

单独跑某一组（WSL，可选）：

```bash
cd /mnt/d/project/ros/go2
python3 -m pytest tests/test_search_manager.py -v -p no:cacheprovider
python3 -m pytest tests/test_web_backend.py -v -p no:cacheprovider
python3 -m pytest tests/test_bridge.py -v -p no:cacheprovider
python3 -m pytest tests/test_servo.py -v -p no:cacheprovider
python3 -m pytest tests/test_cmd_vel_mux.py -v -p no:cacheprovider
python3 -m pytest tests/test_detector.py -v -p no:cacheprovider
```

环境依赖：系统 `python3`（WSL 为 3.10）、`pytest`（已装 6.2.5；没有也能用 unittest 回退）、detector 模块 import 所需的 `cv2`/`numpy`（WSL 已有）。不需要 `rclpy` 或 `go2_interfaces` 真的可用。

## 测试设计：stub 与副作用隔离

核心是 `tests/ros_stubs.py`，在导入真实生产模块前把 ROS 基础设施替换为最小替身：

| 真实依赖 | 替身做法 |
| --- | --- |
| `rclpy` / `rclpy.node.Node` | `FakeNodeBase`：只记录 publisher、subscription、timer；`declare_parameter` 读测试覆盖值；接受并记录 `start_parameter_services` 等构造 kwargs（`node.init_kwargs` / `node.start_parameter_services`）；不创建 participant。 |
| `rclpy.action.ActionClient` | `FakeActionClient`：可控制 `wait_for_server` 真/假、`send_goal_async` 返回 `FakeFuture`；测试手动完成 future 模拟接受/拒绝/成功/失败/异常。 |
| ROS 消息（`std_msgs`/`geometry_msgs`/`nav2_msgs`/`action_msgs`/`sensor_msgs`/`go2_interfaces`） | 最小字段替身，只实现生产代码读写的字段与常量，不 import 真实消息包。 |
| 时间 `time.monotonic()/perf_counter()/sleep()` | 每个测试一个 `FakeClock`，赋给生产模块的 `time` 全局变量；`sleep` 只推进假时钟，因此测试无真实等待、时序确定。 |
| `threading.Thread`（detector 后端初始化线程） | `FakeThread`：记录启动但不执行 target，保证 `_start_backend`/`_infer_loop` 不运行、不加载后端；`Lock/Event` 仍用真实对象。 |
| `go2_detector.backends` | 替身模块，`make_backend` 被调用即抛断言错误；detector 测试只验证词表层与 `_publish`，不跑推理。 |
| `torch` | 替身模块（`set_num_threads` 空操作），防止 `_infer_loop` 导入真实 torch/模型。 |
| 航点文件 `~/go2/waypoints.txt` | 测试参数 `waypoints_file` 指向 `tempfile.mkdtemp()` 下的临时文件，测试结束删除；不会读写仓库或用户目录的真实航点。 |
| 词表文件 `~/go2/target_query.txt` | 测试参数 `query_file` 指向临时目录；另用 `/etc/passwd`、`/tmp` 等非法路径验证回退逻辑，节点不会读写仓库/用户目录的真实词表。 |
| `voice.sh`（仅 web 后端测试） | `tests/test_web_backend.py` 在临时目录写本地 bash 替身（只执行 echo/sleep，不调用 ROS/真实 voice.sh），验证 `start_new_session` + `killpg` 杀整个进程组、急停中止与 SIGTERM 清理；不启动 Jetson/真实语音模型。 |
| `~/go2/voice_uploads`（仅 web 后端语音测试） | `VOICE_UPLOAD_DIR` 指向 `tempfile.mkdtemp()` 下的临时目录，上传音频是假字节；用假 `voice.sh` 验证 `/api/voice` 的保存/校验/忙锁/超时/急停/清理，不调用真实 whisper、不真实录音、不碰用户目录。 |

被测模块是从仓库**真实文件**加载的（`scripts/search_manager.py`、`scripts/cmd_vel_mux.py`、`src/go2_detector/go2_detector/detector_node.py`），不是复制出来的逻辑；测试不调用 `main()`、不调用 `rclpy.init()`、不 `spin`、不发布任何真实话题。`ros_stubs.load_script_module()` / `load_detector_module()` 在加载前设置 `sys.dont_write_bytecode = True`，避免改动生产目录。

## 覆盖矩阵

### search_manager（`tests/test_search_manager.py`）

| 覆盖项 | 对应用例 | 断言/驱动方式 |
| --- | --- | --- |
| 非空 `/target_query` 只注入、不触发 | `QueryTriggerTests.test_non_empty_query_only_injects_and_never_triggers` | 查询后多次 `_tick`，仍 IDLE、不 busy、无 action goal、无新 state 发布 |
| 空词表清除、不触发 | `test_empty_query_clears_vocab_without_trigger` | 先注入再发空串，`query==''`，IDLE |
| 空词表 trigger 被拒（含 0.5s 超时） | `test_trigger_with_empty_vocab_is_ignored_after_0_5s_timeout`、`test_trigger_rejected_when_vocab_cleared_before_tick` | 0.4s 仍 pending；0.51s 清除 pending；之后补词表也不启动；清除词表后再 tick 不启动 |
| 词表/触发乱序：0.5s 内到达接受、超时后到达不补触发 | `test_trigger_before_query_accepts_when_query_arrives_within_0_5s`、`test_trigger_before_query_times_out_even_if_query_arrives_later` | 0.2s 后 query 到达 → INIT_WAIT；0.6s 超时后再 query → IDLE |
| 非空词表 trigger 接受，进入 INIT_WAIT/PLANNING | `test_trigger_with_vocab_enters_init_wait`、`PlanningTests.test_init_wait_sends_initialpose_then_planning_and_sends_goal`、`test_path_goal_success_starts_nav_and_heads_to_scan` | 触发后 INIT_WAIT；用 bootstrap 位姿发 initialpose（3 次、covariance）；收到 `/amcl_pose` 后再等 1.5s 进 PLANNING 并发 ComputePathToPose goal（start=AMCL 坐标/goal/use_start）；路径结果后进 NAV |
| `/search/abort` 从非 IDLE 回 IDLE/stop，IDLE 下只刷新 stop | `StartupHeartbeatAbortTests.test_abort_from_nav_cancels_nav_and_returns_idle`、`test_abort_from_scan_returns_idle_and_stop`、`test_abort_from_idle_only_refreshes_stop` | 取消 nav handle、mode=stop、state=IDLE、/cmd_vel_scan 发零、字段清空 |
| 启动强制发布 stop/IDLE | `test_startup_publishes_stop_and_idle` | 构造后 mode 消息 `['stop']`、state 消息 `['IDLE']` |
| `_finish` 强制 stop/IDLE、发零、清执行残留 | `test_finish_forces_stop_even_when_mode_already_stop`、`test_finish_sends_zero_to_scan_and_clears_residuals` | PLANNING（mode 已是 stop）也强制重发 stop；SCAN 中 `_finish` 后 scan 话题最后一帧为零，nav cancel、队列/扫视点/阶段清空 |
| 每 0.2s 重发 mode 授权心跳 | `test_mode_heartbeat_republishes_current_mode_every_0_2s`、`test_mode_heartbeat_keeps_republishing_scan_mode` | 0.1s 不重发，0.21s 重发；SCAN 下重发 `scan` |
| 规划服务未就绪/被拒/异常时 1s 重试 | `PlanningTests.test_path_service_not_ready_retries_each_second_then_succeeds`、`test_path_goal_rejected_retries_after_one_second`、`test_path_send_exception_retries` | `wait_for_server` 0.2s 超时后 `retry_at=now+1`；0.9s 不重试、1.01s 重试；被拒/异常同样重试 |
| 规划重试超时回 IDLE | `test_plan_retry_timeout_returns_idle`、`test_plan_tick_timeout_before_retry_due_returns_idle` | `plan_timeout=2.0` 超时后 IDLE/stop；`plan_timeout=0.5` 走 `_tick` 超时分支 |
| 导航服务未就绪/被拒/异常时 1s 重试 | `NavigationTests.test_nav_service_not_ready_retries_then_times_out_to_idle`、`test_nav_goal_rejected_retries_within_deadline`、`test_nav_send_exception_retries` | 同规划；被拒后 1s 重新 send goal |
| 导航重试超时（20s）回 IDLE | `test_nav_service_not_ready_retries_then_times_out_to_idle` | 超过 `nav_ready_timeout` 后 `_finish` → IDLE/stop、发零、清 `_nav_goal` |
| 导航非 SUCCEEDED/结果异常回 IDLE | `test_nav_result_not_succeeded_returns_idle`、`test_nav_result_exception_returns_idle` | `STATUS_ABORTED` 或 future 异常 → `_finish`，cancel 被调用，IDLE/stop |
| 导航成功 → SCAN | `test_nav_success_then_tick_starts_scan` | SUCCEEDED 置 `_nav_done`，下一次 tick 进 SCAN/mode=scan/phase=prime |
| 扫视任意阶段 target_valid 立即切 TRACKING | `ScanTests.test_target_during_scan_tick_switches_to_tracking`、`test_scan_tick_target_valid_in_every_phase_switches_to_tracking` | prime/wait/turn/pause 四个阶段逐一验证：先发零、mode=servo、state=TRACKING、`_track_t0` 更新 |
| 扫视无目标时阶段推进 | `test_scan_tick_without_target_advances_phases` | prime→wait→turn，速度和 phase 断言 |
| 导航途中发现目标 → TRACKING | `test_target_during_nav_cancels_nav_and_starts_tracking` | 取消 nav goal、mode=servo、state=TRACKING |
| 无航点 / 5s 无 robot_pose 回 IDLE | `test_no_waypoints_returns_idle_after_init_wait`、`test_no_robot_pose_returns_idle_after_5s` | INIT_WAIT 后分别触发取消；4.9s 仍等待、5.1s 取消 |
| 非 IDLE 时忽略 trigger | `test_trigger_ignored_when_not_idle` | NAV 中 trigger 不置 pending/triggered |
| 坐标系：规划起点用 `/amcl_pose`（map），`/utlidar/robot_pose` 仅 bootstrap | `CoordinateSystemTests.test_planning_start_uses_amcl_while_initialpose_uses_robot_pose`、`test_initial_pose_xy_yaw_override_replaces_robot_pose_bootstrap`、`test_custom_pose_topics_are_used` | initialpose 的 x/y/orientation 来自 robot_pose（或 initial_pose_xy_yaw）；ComputePathToPose `start` 来自 amcl_pose；默认/自定义话题参数生效 |
| 坐标系：AMCL 必须本次任务新到达；晚到则等 1.5s；超时 abort | `test_amcl_received_before_initialpose_is_not_reused`、`test_amcl_late_arrival_waits_for_amcl_then_1_5s_then_plans`、`test_no_amcl_pose_times_out_and_aborts` | initialpose 前收到的旧位姿不复用；late AMCL 前不规划；超时（默认 5s）日志含 `/amcl_pose`/超时并回 IDLE/stop、发零、不建 path goal |
| H-03 AMCL 新鲜度 / 任务间重置 | `AmclFreshnessTests.test_stale_amcl_at_planning_returns_idle_without_planning`、`test_build_plan_queue_rejects_missing_or_stale_amcl`、`test_amcl_max_age_zero_disables_freshness_check`、`test_new_task_does_not_reuse_previous_task_amcl_pose`、`test_amcl_timeout_zero_waits_without_timeout` | age > `amcl_pose_max_age` 或缺失 → error → IDLE 不规划；任务结束/重启清 `amcl_pose`，新任务只认 initialpose 后新序号 |
| H-04 目标新鲜度 | `TargetFreshnessTests.test_default_timeout_and_on_target_updates_timestamp`、`test_nav_does_not_start_tracking_on_stale_target`、`test_scan_does_not_start_tracking_on_stale_target`、`test_tracking_ends_when_target_stale`、`test_target_reset_on_start_and_finish`、`test_target_timeout_zero_disables_timeout` | 假时钟推进超过 `target_timeout_sec=1.5s` 后 NAV/SCAN 不进 TRACKING、TRACKING 结束；START/FINISH 重置 valid |
| H-14 abort 后迟到 action accepted/result | `AsyncGoalRaceTests.test_late_nav_accepted_after_abort_is_cancelled`、`test_late_nav_accepted_after_finish_is_cancelled`、`test_late_path_accepted_after_abort_is_cancelled`、`test_late_nav_result_after_abort_is_ignored` | 离开 NAV/PLANNING 或急停锁存后才 accepted → `cancel_goal_async`、不注册结果回调、不置 `_nav_done`/不转 SCAN |
| C-07 急停锁存/复位/estop | `EstopLatchTests.test_abort_latches_and_rejects_direct_and_pending_trigger`、`test_abort_clears_pending_trigger_and_keeps_latch`、`test_abort_during_nav_latches_finishes_and_progress_reports_estop`、`test_reset_clears_latch_without_starting_search_then_trigger_works`、`test_estop_republished_periodically_within_one_second`、`test_finish_without_abort_does_not_latch_estop` | abort 置锁存并拒绝 trigger/pending；reset 只清锁存不触发；`/search/estop` 变化立即发 + 0.5s 周期重发；progress 带 `estop` |
| C-04 参数服务关闭 / query_file 路径限制 | `QueryFilePathSecurityTests.test_node_disables_parameter_services`、`test_allowed_query_file_under_tmp_is_accepted_and_persisted`、`test_query_file_outside_allowed_dirs_or_directory_falls_back`、`test_query_state_helper_validation` | `start_parameter_services=False`；`/tmp/...` 可用；`/etc/passwd`、`/tmp` 目录 → warn 回退 `~/go2/target_query.txt`；持久化仍原子写 |
| 任务级总超时（默认 1800s，0 禁用） | `TaskTimeoutTests.test_default_task_timeout_is_1800s`、`test_task_timeout_in_init_wait_returns_idle`、`test_task_timeout_in_nav_cancels_handle_and_finishes`、`test_task_timeout_zero_disables_total_limit` | 假时钟推进超时 → IDLE/stop、取消 nav handle、任务计时清零；`0` 时 NAV 超 5000s 仍保持 |
| `/search/progress` 字段 / 1Hz 节流 / 状态变化立即发 / 终态 | `ProgressTests.test_initial_idle_progress_fields`、`test_progress_throttled_at_1hz_and_immediate_on_state_change`、`test_progress_fields_through_planning_nav_scan_tracking_and_terminal`、`test_progress_task_id_increments_and_elapsed_resets_on_new_search`、`test_progress_publish_does_not_touch_state_mode_or_scan` | JSON 字段齐全（含 `search_mode`/`scan_in_place`/`result`）；0.5s 不重发、1.1s 重发；状态变化同 tick 发布；`_finish` 发 IDLE 且 elapsed 冻结；task_id 递增；不额外发 mode/state/scan |
| 搜索方式选项 `/search/options`（含 rev） | `SearchOptionsTests.test_defaults_subscription_and_idle_progress`、`test_idle_accepts_options_without_triggering_or_touching_state`、`test_invalid_options_are_ignored_with_warning`、`test_busy_states_reject_options_and_request_is_discarded`、`test_options_rev_accepted_echoed_and_stale_rev_ignored`、`test_options_change_accepted_during_estop_latch_but_never_triggers`、`test_waypoint_default_after_invalid_options_still_uses_init_wait` | 默认 waypoint/false、options_rev=0；IDLE 且非忙接受并立即在 progress 回显（含 options_rev，不改 state/mode、不触发、无 goal）；rev 接受/回显、旧 rev 与重复 rev 均丢弃（严格递增）、无 rev 内部自增；NAV/SCAN/TRACKING 中拒绝并丢弃（warn，不排队，不更新 rev/选项）；非法 JSON/非对象/未知 mode/非 bool/非法 rev 忽略并 warn（不更新 rev）；急停锁存中可设置但不触发；waypoint 默认与旧流程不变 |
| `in_view`（视野内逼近，不导航） | `SearchOptionsTests.test_in_view_fresh_target_tracks_directly_without_nav_or_pose`、`test_in_view_without_target_no_scan_finishes_no_target_without_motion`、`test_in_view_without_target_scan_in_place_covers_full_circle_then_no_target`、`test_in_view_scan_finds_target_and_tracks`、`test_waypoint_scan_keeps_forward_prime_arc`、`test_in_view_tracking_loses_target_ends_target_lost_without_rescan`、`test_in_view_tracking_arrival_stands_down_done`、`test_in_view_task_timeout_still_finishes_with_timeout`、`test_in_view_abort_still_latches_and_blocks_next_trigger`、`test_result_is_kept_after_finish_and_cleared_on_next_task_start` | 新鲜目标直接 TRACKING（mode=servo，无 INIT_WAIT/PLANNING/NAV、无 path/nav goal/wait、无 initialpose、不需航点/AMCL/robot_pose）；无目标且不扫视 → IDLE/result=no_target，无非零 `/cmd_vel_scan`、无 mode 非 stop；**in_view 扫视严格原地：SCAN 任意阶段（含 prime）无任何非零 linear.x（prime 为零速启动）**，8 方向一圈后 IDLE/no_target 不转 nav，扫视中发现目标 → TRACKING；**waypoint SCAN 仍保留 prime 前向弧线 (0.15,0.30)**；丢目标（过期或 valid=false）→ target_lost 且不重扫；到位 stand_down → done；总超时/急停锁存仍生效（result=timeout/estop）；新任务清空 result、结束后保留 |

另有 `_tick` 的 INIT_WAIT initialpose 发布、`_finish` 字段清理等断言穿插在上述用例中。

### web 后端（`tests/test_web_backend.py`）

| 覆盖项 | 对应用例 | 断言/驱动方式 |
| --- | --- | --- |
| `/api/status` 暴露 `pose_source` / `progress` | `WebPoseTests.test_subscriptions_and_initial_status`、`WebProgressTests.test_status_survives_missing_progress_key` | 初始 `pose_source=none`、`progress={}`；缺字段仍返回 |
| `/amcl_pose` 优先更新位姿，`/utlidar/robot_pose` 仅初始化回退 | `WebPoseTests.test_amcl_pose_updates_pose_and_source`、`test_lidar_used_as_fallback_without_amcl`、`test_fresh_amcl_is_not_overwritten_by_lidar`、`test_lidar_never_overwrites_after_amcl_even_after_60s`、`test_on_pose_alias_falls_back_only_before_amcl` | 从未收到 AMCL 时 lidar 更新 `pose_source=lidar`；AMCL 后 `pose_source=amcl`；收到过 AMCL 后即使推进 60s/1h 也不再被 lidar 覆盖；`_on_pose` 别名行为一致 |
| `/search/progress` 容错 JSON | `WebProgressTests.test_progress_valid_json_is_cached_and_returned`、`test_progress_invalid_json_saves_empty_dict` | 合法 JSON 原样缓存并在 `/api/status`、`/api/search/status` 返回；非法/非对象 JSON 保存 `{}` |
| C-04 参数服务关闭 / C-07 estop 订阅 | `WebEstopTests.test_node_kwargs_topics_and_initial_estop_status`、`test_estop_topic_updates_status` | `WebNode` 关参数服务；订阅 `/search/estop` Bool 并反映到 `/api/status.estop`；有 `/search/reset` 发布器 |
| C-07 急停锁存期间 `/api/search` 409 | `WebEstopTests.test_search_returns_409_when_estop_latched_without_starting_voice` | 返回 409 `{ok:false,error:'急停锁存中，需先复位',estop:true}`，不启动 voice/job |
| C-07 `/api/stop` 锁存 + 杀 voice 进程组 + job error | `WebEstopTests.test_stop_publishes_abort_triple_and_mode_stop`、`test_stop_kills_voice_process_group_and_keeps_job_error` | 临时 bash 脚本拉起 `sleep` 子进程验证 `killpg` 杀整组；`/search/abort` 连发 3 次、mode=stop、job=error/急停中止且不被线程覆盖 |
| C-07 `/api/reset` 幂等不触发搜索 | `WebEstopTests.test_reset_publishes_reset_triple_and_does_not_start_search` | `/search/reset` 连发 3 次；不启动 voice、不改 job 历史 |
| C-07 SIGTERM 清理 voice | `WebEstopTests.test_sigterm_terminates_voice_process_group_then_exits` | mock `os._exit`；先杀 voice 进程组再以 0 退出 |
| voice 正常任务回归 | `WebEstopTests.test_normal_voice_job_still_finishes_ok` | 临时脚本输出识别结果/目标词表，exit 0 → `state=ok` |
| `/api/voice` 上传启动任务：服务端文件名 / `source=web_voice` / 运行与解析 | `WebVoiceUploadTests.test_upload_starts_job_with_server_generated_name_and_source` | 客户端文件名 `..\..\my voice.wav` 被忽略，保存名匹配 `^voice_\d+\.wav$` 且内容原样；`search_job.source=web_voice`，传参给 voice.sh 的是保存路径；完成后 `recognized_text`/`query` 解析，`/api/status` 与 `/api/search/status` 可见 source |
| 多格式 + `audio/*` 原始 body | `WebVoiceUploadTests.test_accepts_webm_ogg_mp3_m4a_and_raw_audio_body` | webm/ogg/mp3/m4a 各上传一次均 200 并落盘对应扩展名；`audio/webm;codecs=opus` 原始 body 原样保存为 `.webm` |
| 空/坏 body 400 | `WebVoiceUploadTests.test_empty_or_bad_body_returns_400_without_starting_job` | 无 body、缺 file 字段、空文件、非 multipart/非 audio/*、坏扩展名、坏 Content-Type、扩展名与 MIME 不一致、无法推断格式 → 均 400 且不落盘、不启动任务 |
| 大小上限 413 | `WebVoiceUploadTests.test_oversize_upload_returns_413`、`test_default_limits` | 临时改小 `VOICE_MAX_BYTES`/`VOICE_BODY_SLACK`：请求体超限与音频文件本身超限都返回 413 JSON；默认上限 10 MB、保留 20 个 |
| 急停锁存 409（不落盘） | `WebVoiceUploadTests.test_estop_returns_409_and_saves_nothing` | `STATE['estop']=true` → 409 `{ok:false,error:'急停锁存中，需先复位',estop:true}`，无文件、job 仍 idle |
| running/busy 409（与 `/api/search` 互斥） | `WebVoiceUploadTests.test_busy_returns_409_for_voice_and_search`、`test_voice_returns_409_when_box_search_job_running` | voice 任务运行中再上传/再 `/api/search` 均 409 `busy:true` 且不落盘、不覆盖当前 job；box.wav 任务运行中 `/api/voice` 同样 409 |
| `/api/stop` 对 voice 任务杀进程组并定格 error | `WebVoiceUploadTests.test_stop_aborts_voice_upload_job_and_keeps_error` | 假脚本 `sleep 30 & wait`：`/api/stop` 后整个进程组死亡；job `state=error`、`message` 含「急停中止」、`source` 保留 `web_voice`，线程不覆盖；`/search/abort` 3 次 + mode=stop |
| SIGTERM 清理 voice 上传任务 | `WebVoiceUploadTests.test_sigterm_terminates_voice_upload_process_group` | mock `os._exit`；先杀 voice 上传任务进程组再以 0 退出，job 不再 running |
| 超时终止进程组 | `WebVoiceUploadTests.test_voice_job_timeout_kills_process_group` | 临时改小 `SEARCH_TIMEOUT_S`；job 变 `error`、`message` 含「超时」、进程组死亡、source 保留 |
| 失败原因/退出码/stderr 记录 | `WebVoiceUploadTests.test_voice_job_failure_records_error_with_stderr` | 假脚本输出「没从这句话里解析出目标物体」+ stderr + exit 1 → `state=error`、`exit_code=1`、message 含退出码与原因、`stderr_tail` 保留 |
| 上传目录最多保留 20 个（删最旧） | `WebVoiceUploadTests.test_upload_prune_keeps_at_most_20_newest` | 预置 25 个旧文件 → 上传后剩 20 个：新文件保留，最旧 6 个删除，其余保留 |
| `/api/search` 兼容性（source=box.wav） | `WebVoiceUploadTests.test_search_job_source_is_box_wav_for_existing_endpoint` | 原 `/api/search` 仍跑并解析成功，`search_job.source=box.wav` |
| `POST /api/options` 等待确认后才 200 且不触发任务 | `WebSearchOptionsTests.test_node_has_options_publisher_and_unknown_status_by_default`、`test_post_options_waits_for_confirmation_and_never_triggers_search`、`test_partial_payload_merges_with_progress_effective_options`、`test_estop_latched_allows_setting_without_trigger_or_clearing_latch` | 初始 progress 无字段 → search_options mode/scan=null、confirmed=false（不拿请求/默认冒充）；发布 `/search/options` 完整 JSON + 服务端单调递增 rev；progress 回显 `options_rev == rev` 才返回 200 `confirmed:true/revision`；只给一个字段时与 progress 生效值合并；不触发 voice/job、不发 trigger/abort/reset/mode/query/waypoints；急停锁存中允许设置但不触发、不改锁存；`WebNode` 新增发布器且仍 `start_parameter_services=False` |
| `/api/options` 400 / 忙 409 / NODE 500 / 确认超时 504 + pending | `WebSearchOptionsTests.test_invalid_payloads_return_400_without_publishing_or_changing_rev`、`test_running_task_returns_409_without_publishing_or_bumping_rev`、`test_node_not_ready_returns_500_without_publishing_or_bumping_rev`、`test_timeout_504_keeps_old_effective_blocks_search_voice_then_late_confirm_unblocks`、`test_newer_confirmed_options_supersede_timed_out_pending`、`test_estop_priority_over_pending_options_on_search_and_voice` | 非法 JSON/非对象/未知 mode/非 bool/空对象/缺 Content-Type → 400 不发布、不递增 rev；state 非 IDLE、progress 非 IDLE 或 voice 识别任务 running → 409 `{ok:false,error:'任务进行中，不能修改搜索方式',busy:true}` 不发布/不递增 rev；NODE=None → 500 不发布/不递增 rev；确认超时 → 504 `{ok:false,confirmed:false,error:'搜索管理器未确认（服务未运行或任务进行中），选项未生效',revision}` 且旧生效值不变、pending=true；pending 未确认期间 `/api/search` 与 `/api/voice` 409 `{ok:false,error:'搜索方式尚未确认，请稍候重试',options_pending:true}`、不启动 voice/不落盘；迟到 progress 回显该 rev 或更新的 options 请求确认后解除 pending，`/api/search`、`/api/voice` 恢复允许；急停 409 优先于 pending 409 |
| `/api/status.search_options` 只取 progress（mode/confirmed/revision/pending） | `WebSearchOptionsTests.test_status_search_options_only_from_progress_no_request_fallback`、`test_node_has_options_publisher_and_unknown_status_by_default` | progress 缺失/无新字段/解析失败/字段非法 → mode=null、scan_in_place=null、confirmed=false、revision=null（**不回退请求值或默认生效值**）；progress 有 `search_mode`+`scan_in_place`+`options_rev` → confirmed=true、revision=rev、pending=false；旧版有字段无 rev → confirmed=true、revision=null；请求未确认（504）→ pending=true，旧生效值不变 |

### cmd_vel_mux（`tests/test_cmd_vel_mux.py`）

| 覆盖项 | 对应用例 |
| --- | --- |
| 默认 stop 输出零 | `test_defaults_and_initial_mode_are_stop`、`test_default_stop_publishes_zero`、`test_stop_mode_ignores_fresh_sources` |
| 正确转发被选源（nav/servo/scan） | `test_selected_source_is_forwarded_for_each_mode`、`test_mode_is_trimmed_and_case_insensitive`、`test_only_selected_source_is_forwarded` |
| 被选源 0.5s 无数据归零（mode 不变） | `test_source_stale_after_0_5s_is_zero_but_mode_stays`、`test_source_still_fresh_after_0_49s_is_forwarded` |
| mode 心跳超时 1.0s 强制 stop | `test_mode_heartbeat_timeout_forces_stop`（超时后即时旧源有新数据也发零） |
| 心跳续期 | `test_heartbeat_refresh_keeps_authorization_alive` |
| 未知 mode 忽略且不刷新心跳 | `test_unknown_mode_is_ignored_and_does_not_refresh_heartbeat`、`test_empty_mode_is_ignored` |
| C-04 参数服务关闭 | `CmdVelMuxEstopTests.test_node_kwargs_and_estop_subscriptions` | `start_parameter_services=False`；订阅 abort/reset |
| C-07 abort 锁存忽略 mode 心跳持续发零 | `test_abort_latches_force_stop_and_publishes_zero` | abort 立即 mode=stop 并发零；nav/scan/servo 心跳与源数据均忽略 |
| C-07 reset 清锁存但仍保持 stop 到新心跳 | `test_reset_clears_latch_but_stays_stop_until_new_mode_heartbeat`、`test_reset_without_latch_is_idempotent_and_keeps_stop` | reset 后 tick 发零；收到新非 stop 心跳+新鲜源才恢复转发 |
| 心跳超时不锁存 | `test_heartbeat_timeout_is_not_estop_latch` | 1s 超时回 stop 但 `_estop_latched=False`，新心跳可恢复 |

### bridge（`tests/test_bridge.py`）

| 覆盖项 | 代表用例 |
| --- | --- |
| 初始 disarmed：不 claim、不发 Move、忽略 cmd_vel（含零） | `ArmGateTests.test_startup_is_disarmed_never_claims_or_moves` |
| `nav`/`scan`/`servo` 授权 → armed 且先夺权再 Move | `test_all_authorized_modes_arm_and_claim_first`、`test_nav_arms_then_claim_before_move`、`test_armed_heartbeat_refresh_keeps_alive` |
| `stop` / 心跳超时 → disarm：一次 StopMove + 一次归还 | `test_stop_disarms_immediately_with_stop_and_release_once`、`test_heartbeat_timeout_disarms_with_stop_and_release`、`test_disarm_after_armed_without_move_still_sends_stop_and_release` |
| 未知/空 mode 不授权、不刷新心跳 | `test_unknown_mode_does_not_arm_or_refresh_heartbeat`、`test_empty_mode_is_unknown_and_does_not_arm` |
| 仅 armed 且 1.0 s 内 `error_code==100`(Agile) 才 Move；缺失/非 100/超时 fail-safe | `StateGateTests.test_armed_without_any_state_never_moves`、`test_armed_non_agile_state_never_moves`、`test_state_timeout_after_move_stops_once`、`test_non_agile_after_move_stops_once`、`test_require_agile_state_false_allows_without_state`、`test_state_freshness_resumes_move` |
| `enable_motion=false` 不发请求 / `dry_run=true` 只打印 | `EnableAndDryRunTests.test_enable_motion_false_sends_nothing`、`test_dry_run_never_publishes_but_prints_dry` |
| `/go2/pose`：`stand_up` 需 armed；`stand_down` disarm 后 2 s 宽限 | `PoseTests.test_pose_requires_armed`、`test_stand_down_and_stand_up_when_armed`、`test_stand_down_grace_after_stop_but_stand_up_not`、`test_pose_ignored_when_halted` |
| `max_runtime_sec` halt+归还、退出清理、限幅/软启动/超时、launch 默认安全 | `RuntimeAndRegressionTests.test_max_runtime_halts_stops_releases_and_locks`、`test_shutdown_when_armed_stops_and_releases`、`test_clamp_soft_start_and_command_timeout_zero`、`test_launch_defaults_are_safe` |

### servo（`tests/test_servo.py`）

| 覆盖项 | 代表用例 |
| --- | --- |
| 默认安全（`enable=false`、`dry_run=true`、`prime_gait=false`）与 launch 默认 | `DefaultsTests.test_defaults_are_safe`、`test_launch_defaults_are_safe` |
| 仅 `mode=servo` 心跳新鲜（1.5 s）才授权；未授权只发零 | `AuthorizationTests.test_unauthorized_with_valid_target_publishes_only_zero`、`test_authorized_servo_mode_with_valid_target_tracks` |
| `stop`/`nav`/`scan`/心跳超时撤销授权并回 INIT；重新授权恢复 | `test_nav_stop_scan_revoke_authorization`、`test_heartbeat_timeout_zeroes_output_and_resets_state`、`test_reauthorization_tracks_again_after_reset` |
| 未知 mode 不授权、不刷新心跳；dry_run 已授权不发布 | `test_unknown_mode_does_not_grant_authorization`、`test_dry_run_authorized_does_not_publish` |
| `prime_gait` 默认 false 直接跟踪；true 仅授权后预热；撤销回 INIT | `PrimeGaitTests.test_prime_gait_true_waits_for_authorization`、`test_prime_gait_only_on_authorized_then_settle_then_track`、`test_deauthorization_during_prime_resets_to_init`、`test_prime_gait_false_tracks_directly` |
| 跟踪/接近边界/最小 vx/arrive_band/超时/`max_runtime_sec` | `RegressionTests.test_lost_hold_keeps_output_briefly_then_stops`、`test_approach_min_vx_and_arrive_band`、`test_too_close_stops_even_with_target`、`test_max_runtime_halts_and_stops_publishing` |

### detector（`tests/test_detector.py`）

| 覆盖项 | 对应用例 |
| --- | --- |
| 冷启动 `classes=[]`、valid=false（`_initial_classes` 只用于后端） | `test_cold_start_classes_empty_and_valid_false`（同时断言未同步加载后端、有候选/命中帧也 valid=false） |
| `/target_query` 解析、逗号/中文逗号、空串清除暂存 | `test_on_query_parses_commas_and_stages_classes` |
| 非空 query 应用后 `classes` 更新，valid 才可能为 true | `test_infer_loop_applies_non_empty_query_and_enables_valid`（直接跑一轮 `_infer_loop` 的词表切换段落，不建线程、不推理） |
| 空 query 清除 `classes`/候选/计数，valid=false | `test_infer_loop_clear_query_clears_classes_and_candidate` |
| `_publish` 的 valid 条件（classes、候选、连续帧、图像宽度） | `test_publish_valid_when_classes_candidate_and_stable_hits`、`test_publish_invalid_when_geometry_candidate_or_hits_missing` |
| 单目测距边界 | `test_estimate_distance_caps_and_handles_bad_input` |
| C-04 参数服务关闭 | `test_node_disables_parameter_services` | `start_parameter_services=False` |
| C-04 query_file 路径限制与持久化 | `test_query_file_default_and_allowed_tmp_path`、`test_query_file_outside_allowed_dirs_or_directory_falls_back` | `/tmp` 临时路径可用并原子写；`/etc/passwd`、目录 `/tmp` → warn 回退 `~/go2/target_query.txt` |

## 只能安全做集成验证的部分

以下内容本套单元测试**不覆盖**，因为会触碰真实 ROS/DDS、Nav2、相机、推理或机器人运动；请在维护窗口或隔离环境里另行验证，且不要在现有服务运行时执行 `~/go2/start_search.sh`：

- 真实 `rclpy` 节点创建、QoS 兼容性、WSL↔Jetson 跨机 DDS 的消息实际到达顺序与时序抖动；
- Nav2 Action 真实握手：服务发现耗时、goal 被拒的真实原因、cancel 是否真正让机器人停下、路径结果类型；
- `Path`/`NavigateToPose` 结果回调在真实 executor 下的线程/回调时序（本测试用同步 future 回调模拟）；
- detector 后端真实加载、`set_classes` 的 CLIP 更新耗时、推理帧率、真实画面下 `/target/state` 的 valid/距离/框精度；
- cmd_vel_mux 真实话题流量、与 `go2_bridge` 的实际转发、真实墙钟下 0.5s/1.0s 边界和源抖动；
- `go2_bridge`/`go2_servo` 真实跨机 `/search/mode` 心跳（0.2s 发送、丢包 >1.5s disarm）、
  `/sportmodestate` 真实 state_code、`SwitchJoystick`/`Move`/`StopMove` 的真实物理效果与 QoS；
- 启动/停止脚本（`start_search.sh` 等）、进程崩溃/重启场景（search_manager 崩溃后 mux 的 1s 心跳超时是否在真实进程退出时及时生效）；
- 任何涉及机器人运动的端到端闭环：巡航、扫视、追踪、到位趴下、急停、`/search/abort` 的实际物理效果；
- 浏览器真实麦克风录音（`getUserMedia` / `MediaRecorder`、安全上下文、权限弹窗、15 s 自动停止）与 `http://192.168.123.20:8000`（非安全上下文）下的上传文件兜底，需在浏览器里人工/无头验证；
- 真实 `voice.py`/whisper 对浏览器录音（webm/ogg/m4a）的完整识别与 `/search/trigger` 触发（本套测试只验证后端上传与任务编排；音频格式解码能力用 WSL 里 `decode_audio` 临时验证确认，不加载模型）。

## 文件说明

| 文件 | 说明 |
| --- | --- |
| `tests/ros_stubs.py` | ROS 2 stub（含 `std_msgs/Bool`）、假时钟、假 Future/ActionClient、生产模块加载器（含 `load_query_state_module()`） |
| `tests/test_search_manager.py` | search_manager 状态机、安全心跳/失败收敛、坐标系/总超时/进度回归 |
| `tests/test_web_backend.py` | web 后端 `pose_source`/`progress` 接口与 JSON 容错、`/api/voice` 上传（服务端文件名 / 格式白名单 / 大小 413 / 急停与忙锁 409 / 超时 / 急停中止 / SIGTERM / 上传目录清理）回归（Flask test_client + stub rclpy + 临时目录假 voice.sh） |
| `tests/test_bridge.py` | go2_bridge 授权门控/state_code 校验/pose 宽限/运行时安全回归 |
| `tests/test_servo.py` | go2_servo 授权门控/prime_gait 默认 false/跟踪边界回归 |
| `tests/test_cmd_vel_mux.py` | cmd_vel_mux 仲裁/超时回归 |
| `tests/test_detector.py` | detector 词表冷启动/切换与 `_publish` valid 回归 |
| `tests/run_tests.sh` | 测试入口（bash、LF、无 BOM） |
| `tests/README.md` | 本文件（UTF-8 带 BOM） |

## 本轮新增的 search_manager 参数（供测试/运维参考）

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `amcl_pose_topic` | `/amcl_pose` | AMCL 的 PoseWithCovarianceStamped（map 系）；任务内位姿与规划起点 |
| `bootstrap_pose_topic` | `/utlidar/robot_pose` | uslam 系；仅用于 INIT_WAIT 发 `/initialpose` 的初始猜测（与 map 可能差 1–2 m，AMCL 激光匹配会收敛） |
| `amcl_pose_timeout` | `5.0` | 发 initialpose 后等**本次任务新** `/amcl_pose` 的最长秒数；超时 → error → `_finish()`；`<=0` 不设等待超时（仍不沿用旧位姿） |
| `amcl_pose_max_age` | `10.0` | H-03：使用 AMCL 位姿前的新鲜度上限（秒）；`<=0` 禁用新鲜度检查；缺失/过期 → error → `_finish()`，不用旧位姿规划 |
| `target_timeout_sec` | `1.5` | H-04：`/target/state` 新鲜度上限（秒）；`<=0` 禁用超时检查；NAV/SCAN/TRACKING 只认 `target_valid && age <= timeout` |
| `initial_pose_xy_yaw` | `''`（不启用） | 运维可选：`"x,y,yaw"`（m/rad，map 系）替代 robot_pose 作为 bootstrap；格式无效会告警并忽略 |
| `task_timeout_sec` | `1800` | 任务级总超时（waypoint 从进入 INIT_WAIT、`in_view` 从 `_start_search` 起算）；`0` 禁用；与阶段超时（plan/nav/tracking）互不冲突 |
| `progress_topic` | `/search/progress` | JSON 进度（std_msgs/String）；≥1Hz 节流，状态变化/`_finish` 立即发；`nav_idx` 为 0-based；含 `estop`、`search_mode`、`scan_in_place`、`result` 字段 |
| `query_file` | `~/go2/target_query.txt` | C-04：search_manager / detector 均经 `query_state.resolve_query_file` 校验，只允许 realpath 位于 `~/go2` 或临时目录（`/tmp` 等）且非目录；否则 warn 并回退默认 |

### 搜索方式选项协议（`/search/options`，默认 `waypoint` / `false`）

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/search/options` | `std_msgs/String`（JSON） | `{"mode":"waypoint"\|"in_view","scan_in_place":true\|false,"rev":int（可选）}`（可只给其中一个字段）。search_manager 仅在 IDLE 且非忙时接受并更新；接受时记录/回显 rev（无 rev 内部自增；rev 须严格大于已接受版本，旧/重复请求忽略）；任务中 warn 并丢弃；非法 JSON/非对象/未知 mode/非 bool/非法 rev 忽略并 warn；拒绝/丢弃不更新 rev/选项；不改状态、不触发任务、不影响急停锁存。Web `POST /api/options` 校验后分配 rev 发布并等待 progress 回显确认（任务中 409、非法 400、确认超时 504、不触发任务） |

- `/search/progress` 新增 `search_mode`（任务中为本次快照，IDLE 为下一次将用模式）、`scan_in_place`、`result`（`""`/`no_target`/`target_lost`/`done`/`timeout`/`estop`/`failed`；新任务开始清空，`_finish` 后保留）、`options_rev`（最近一次成功接受的 options 版本，默认 0；拒绝/丢弃不更新）。
- **options 确认与跨话题竞态**：Web `POST /api/options` 分配单调递增 rev（>= 已知 progress.options_rev）并发布，轮询等待 `progress.options_rev == rev`（最多约 1.5 s）；确认才 200 `confirmed:true`，超时 504 `confirmed:false` 且不改生效值；未确认请求（pending）在 progress 回显确认或更新请求确认前，`/api/search` 与 `/api/voice` 返回 409（急停 409 优先；`/api/voice` 不解析/不落盘）。`/api/status.search_options` 只取 progress 生效字段并附带 `confirmed`/`revision`/`pending`；progress 缺失/无字段时为 `mode:null,scan_in_place:null,confirmed:false,revision:null`，不回退请求值或默认值。前端不乐观写入，确认中显示「确认中…」并禁用开关；`confirmed=false`/`mode=null`/`pending=true` 时禁用触发搜索与语音录音/上传并提示原因。
- `in_view` 不调用任何 Nav2 action / 不需要航点、AMCL、robot_pose、initialpose；不出现 INIT_WAIT/PLANNING/NAV。有新鲜目标直接 TRACKING；无目标且 `scan_in_place=false` 直接 IDLE/`no_target`（无非零 `/cmd_vel_scan`、无 mode 非 stop）；`scan_in_place=true` → SCAN **严格原地（仅原地转向，无前移）：prime/wait/turn/pause 全程不发布任何非零 `linear.x`，prime 仅零速启动、无前向预热弧线**，8 方向一圈仍无目标 → IDLE/`no_target`（不转 nav），扫视中发现目标 → TRACKING；TRACKING 丢目标 → `target_lost`（不重扫）。waypoint 模式到航点后的 SCAN 仍保留 prime 前向弧线 `(0.15,0.30)` 0.5s 不变。
- **实机风险**：`in_view` 去掉前向预热弧线后，Go2 纯转向可能不激发 trot 步态，真机待实测；为严格保证「原地」不保留 vx，后续联调不得在 in_view 偷偷恢复前向 vx。
- 全部既有安全门控不变：触发（IDLE + 词表非空 + 非急停锁存）、abort 锁存/显式 reset、`/search/estop` 发布、目标新鲜度（H-04）、tracking 120s、任务总超时、mode 心跳、scan 档经 mux、`start_parameter_services=False`。

### 急停协议（C-07，跨节点）

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/search/abort` | `std_msgs/Empty` | 急停请求，**锁存**到显式复位；search_manager 立即 `_finish()` 回 IDLE/stop；cmd_vel_mux 强制 stop 并忽略 mode 心跳 |
| `/search/reset` | `std_msgs/Empty` | 仅清除急停锁存（不触发任务）；mux 清除后仍 stop，等待新的非 stop 心跳 |
| `/search/estop` | `std_msgs/Bool` | search_manager 发布锁存状态：变化立即发 + 周期 0.5s（≤1s）重发；Web 订阅并写入 `/api/status.estop` |

- `search_manager` / `cmd_vel_mux` / `go2_detector` / `WebNode` 均以 `start_parameter_services=False` 关闭 rclpy 参数服务（参数仍来自 launch/CLI）。
- Web `/api/stop` 连发 3 次 `/search/abort`、终止 `voice.sh` 整个进程组（`start_new_session=True` + `killpg`）、置 `search_job=error/急停中止`、再发 `/search/mode=stop`；`/api/reset` 连发 3 次 `/search/reset`；`/search` 在 `estop=true` 时返回 409。SIGTERM 退出前先清理活动 voice 进程组。

Web 端位姿规则：一旦收到过 `/amcl_pose`，`STATE['pose']` 永远保持 AMCL 最后已知位姿（不因 AMCL 长时间未更新而回退），`pose_source` 保持 `"amcl"`；仅当从未收到 AMCL 时，`/utlidar/robot_pose` 才作为 `"lidar"` 初始化回退（没有固定过期阈值）。该规则只影响网页展示，不影响 search_manager 的规划起点。

## 维护注意

- 若生产代码新增/改动了 Node API、消息字段或 import 的 ROS 类型，需同步补充 `ros_stubs.py`；测试失败时先确认 stub 是否过时，再判断是否真实回归。
- 测试只读取生产模块，不修改生产逻辑；若发现生产代码 bug，应另行修复生产代码，不在 `tests/` 里绕过。
- 测试不依赖 `rclpy`/`go2_interfaces` 是否可 import（stub 兜底），但 detector 模块 import 依赖 `cv2`/`numpy`。
- 安全相关节点新增构造 kwargs（如 `start_parameter_services=False`）或订阅/发布新话题（`/search/abort`、`/search/reset`、`/search/estop`、`/search/options`）时，同步更新 `ros_stubs.py`（`FakeNodeBase` 记录 `init_kwargs`，已提供 `std_msgs/Bool` 与 `std_msgs/String`）与对应用例。
- bridge / servo 用例由 Jetson 侧并发任务维护；若 `test_bridge.py` / `test_servo.py` 失败，先确认是否为该并发任务未收口（例如生产节点尚未同步 `start_parameter_services=False`），重试或转交，不在本目录改生产逻辑。

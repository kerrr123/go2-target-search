# go2_detector

感知层：**图像话题 → 开放词汇检测 → `go2_interfaces/Target`**。

> **当前版本（2026-12-15）**：`distance_m` 已实现单目测距（`target_height_m` / `focal_py` /
> `distance_max_m` 等），不再是恒 0.0；激活词表来自 `/target_query`，冷启动为空
> （`_initial_classes` 只用于初始化后端）、`valid` 还要求词表非空，词表并持久化到
> `~/go2/target_query.txt`（`query_file` 可覆盖）。过滤默认值以部署参数
> （`wsl_detector.sh` / `wsl_stack.launch.py` 的 `DETECTOR_ARGS`）为准；下文表格是阶段 1 的
> 标定记录；当前链路参数以部署 launch 与配置文件为准。

下游（伺服 / 状态机 / 运动桥）只依赖 `Target`，不依赖 ultralytics、不依赖 YOLO-World、不依赖任何模型细节。

## 为什么要单独成包、单独成进程

1. **接口稳定、后端可换**：换 TensorRT / ONNX / 甚至把检测搬到笔记本，只需换 `backends.py`，下游一行不改。
2. **可独立测试**：喂 bag 或静态图就能跑，不需要相机、不需要狗。
3. **生命周期独立**：检测崩了不影响相机和推流。
4. **不抢执行器**：CPU 单帧 2–3 s，且长期占 GIL。实测把它和推流放同一个进程时，rclpy 执行器被饿死——`frames` 卡住不动、`age_ms` 一路涨到 26 s、画面冻结。**这就是必须分进程的直接证据。**

## 话题

| 方向 | 话题 | 类型 |
| --- | --- | --- |
| 订阅 | `/d435i/color/image_raw` | `sensor_msgs/Image`（BEST_EFFORT, depth 1） |
| 发布 | **`/target/state`** | **`go2_interfaces/Target`**（10 Hz） |

`Target` 里对控制有用的量（全部由本节点算好，下游不用再算）：

- `valid` — 本帧是否找到可信目标；false 时后面字段无效
- `label` / `score` / `x1 y1 x2 y2`
- `dx_px` — 框中心 − 画面中心，**正 = 目标偏右（该右转）**
- `dy_px`
- `distance_m` — 目标估计距离（单目测距，受目标高度假设影响）
- `img_width` / `img_height` — 用于把像素换算成角度
- `state` — 目前只填 `SEARCH` / `TRACK`

## 过滤与稳定判定

过滤规则基于真实场景数据标定：

| 规则 | 默认 | 依据 |
| --- | --- | --- |
| 置信度 | `conf_min = 0.35` | 真目标 0.49 / 错配最高 0.19 |
| 框高占比 | `0.06 – 0.60` | 真 33%；假的 68%、56%、2.9% |
| 长宽比 | `0.2 – 3.0` | 真 0.32–0.38 |
| 连续帧 | `stable_frames = 3`，`iou_min = 0.3` | 抑制偶发误检 |
| 丢失判定 | `lost_frames = 3` | 连续 3 帧没有候选才判丢失 |

只有 `hit >= stable_frames` 才把 `valid` 置 true。

## 编译与运行

```bash
source /opt/ros/foxy/setup.bash
source $HOME/unitree_ros2-master/setup.sh
cd ~/go2dev/ws

# go2_interfaces 必须先编（生成 msg）
colcon build --packages-select go2_interfaces go2_detector
source install/setup.bash

ros2 launch go2_detector detector.launch.py
```

容器里跑（推荐，和推流/控制同一个环境）：

```bash
docker run --rm --network host --ipc host -u unitree -e HOME=/home/unitree \
  -w /home/unitree/go2dev/ws/test \
  -v /home/unitree/go2dev/ws:/ws \
  -v /home/unitree/go2dev/ws:/home/unitree/go2dev/ws \
  -v /home/unitree/go2_docker:/etc/go2:ro \
  go2/dev:v4 bash -c 'source /etc/go2/env.sh 2>/dev/null; exec ros2 launch go2_detector detector.launch.py'
```

## 验证

```bash
# 看输出（Foxy 不支持 --once）
timeout 3 ros2 topic echo /target/state

# 关键字段
timeout 3 ros2 topic echo /target/state | grep -E "valid|label|score|dx_px"
```

期望：没有目标时 `valid: false`、`state: 1`；找到并稳定后 `valid: true`、`label` 是你的词、`dx_px` 有符号值。

## 常用参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `classes` | `black cup,white cup` | 词表，逗号分隔（**颜色词要一起放，argmax 才选得对**） |
| `conf` | `0.2` | 推理阈值，放宽给过滤器 |
| `conf_min` | `0.35` | 接受阈值 |
| `stable_frames` | `3` | 连续几帧同位置才认 |
| `imgsz` | `416` | 推理分辨率，降下来能明显提速 |
| `infer_period` | `0.0` | 0 = 全力跑；设 2.0 可省 CPU |
| `backend` | `ultralytics` | 预留 `onnx` |

## ⚠️ CLIP 权重路径

和推流包一样：ultralytics 按 **CWD 相对路径**找 `./weights/clip/ViT-B-32.pt`，
所以必须在 `/ws/test` 下启动（或把 `weights/` 放对位置），否则会联网下载并因时钟问题失败。

## 后面接什么

```
d435i_camera  →  /d435i/color/image_raw
                    ↓
go2_detector  →  /target/state        ← 这个包
                    ↓
go2_servo     →  /cmd_vel_servo
                    ↓
cmd_vel_mux   →  /cmd_vel_mux  →  go2_bridge  →  /api/sport/request
```

---

## 双相机扩展（2026-12，只加不改）

D435i 装在头部、俯角压得低，**0.5 m 看得清、1 m 以外看不清**；Go2 自带相机
装得高看得远，但只有 **4.8 Hz**、**没有 camera_info**、QoS 是 RELIABLE。
所以要「近距离用 D435i、远距离用 Go2 自带」，两边各起一个本节点：

```
/d435i/color/image_raw   → go2_detector (source=1) → /target/d435i ┐
                                                                   ├→ go2_perception/go2_fuser → /target/state
/camera/color/image_raw  → go2_detector (source=2) → /target/go2   ┘
```

本包只增加了三个参数和一个方法，**过滤 / 稳定 / 测距逻辑一行没动**：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `focal_px` | `0.0` | 水平焦距，用来算 `dx_rad = atan2(dx_px, focal_px)`。`0.0` = 没配，退回 `focal_py`（D435i 上两者差 0.1%，安全） |
| `source` | `0` | 这条流属于哪台相机：`1` = d435i，`2` = go2 自带。原样填进 `Target.source` |
| `yaw_offset_rad` | `0.0` | 本相机光轴相对 d435i 光轴的偏航角（弧度），标定得出 |

同时 `Target` 里新增的 `dx_rad` / `source` / `yaw_offset_rad` 会被填上，
**原有字段语义完全不变**，`go2_servo` / `go2_debug_stream` 不用改代码。

> ⚠️ `Target.msg` 变了，ROS 2 的类型哈希就变了。Jetson（Foxy）和 WSL（Humble）
> 两侧的 `go2_interfaces` **必须同时重编**，否则 `/target/state` 会「有 publisher、
> 收不到数据」，而且不报明显错误。

### 远距那一路的阈值必须重调

`h_min`（框高占画面高度的最小比例）直接决定**能看多远**：

```
d_max ≈ focal_py × H_real / (h_min × img_height)
```

以 `focal_py≈500`、`H=0.095 m`、480 行为例：

| `h_min` | 可达距离 |
| --- | --- |
| 0.06（近距那一路的默认） | **≈1.6 m** |
| 0.02 | **≈5 m** |

所以 Go2 那一路要是照抄 D435i 的 `h_min=0.06`，等于白装一台远距相机。
`go2_perception/launch/dual.launch.py` 里已经按 `far_h_min=0.02` 起，
另外 `far_stable_frames=2`（4.8 Hz 相机 3 帧就要 0.6 s）、`far_lost_frames=5`。

融合、标定、切换策略见 **`go2_perception/README.md`**。

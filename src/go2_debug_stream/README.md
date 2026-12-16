# go2_debug_stream

**调试专用**的 MJPEG 推流：把 D435i 画面（可叠加 YOLO-World 检测框）推到 `http://<Jetson-IP>:1314`。

> **当前部署（2026-12-15）**：仍非 systemd 常驻服务，但 `scripts/start_search.sh` 第 ③ 步会经
> `jetson_stream.sh` 自动拉起容器 `dbgstream`（`go2/dev:v4`，可重复执行、最多等 60 s `/status` 200），
> 网页前端 `scripts/web/index.html` 通过 `/stream` 显示检测画面（与 `/video` 等价）。

- **不常驻、不装 systemd**，手动 `ros2 launch` 起来，调完相机角度 `Ctrl-C` 关掉
- 用途只有一个：**调相机角度 / 高度 / 光照**，不是给下游用的
- 画面恒定叠加：**中心十字 + 三分线** + 分辨率 / 接收帧率 / 推理耗时 / 框数 / 帧龄

## 端点

| 路径 | 作用 |
| --- | --- |
| `/` | HTML 页面（内嵌 MJPEG + 状态行） |
| `/video` | MJPEG 流（可直接 `<img src>` 或 VLC 打开） |
| `/stream` | MJPEG 流，与 `/video` 同一生成器（网页前端 `scripts/web/index.html` 用的是这个） |
| `/snapshot` | 单帧 JPEG，用来存图量角度 |
| `/status` | JSON：`w/h/fps/infer_ms/boxes/age_ms/frames` |

## 依赖

容器 `go2/dev:v4` 里全都有，**不用装**：

```
flask 3.0.3   cv2 5.0.0   numpy 1.24.4   ultralytics 8.4.233   rclpy
```

## 编译与运行

```bash
# 宿主（编译）
source /opt/ros/foxy/setup.bash
source $HOME/unitree_ros2-master/setup.sh
cd ~/go2dev/ws && colcon build --packages-select go2_debug_stream
source install/setup.bash

# 相机节点在宿主
ros2 run d435i_camera d435i_node

# 推流节点在容器（必须 -w /ws/test，见下方警告）
docker run --rm --network host --ipc host -u unitree -e HOME=/home/unitree \
  -w /ws/test \
  -v /home/unitree/go2dev/ws:/ws \
  -v /home/unitree/go2_docker:/etc/go2:ro \
  go2/dev:v4 bash -c 'source /etc/go2/env.sh 2>/dev/null; exec ros2 launch go2_debug_stream stream.launch.py'
```

浏览器打开：**`http://192.168.123.18:1314`**

## 常用参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `port` | `1314` | 网页端口 |
| `topic` | `/d435i/color/image_raw` | 订阅的图像话题 |
| `enable_inference` | `true` | **调角度时建议设 false**，去掉 2.3 s 推理，画面满帧 |
| `classes` | `black cup,white cup` | 逗号分隔词表 |
| `stream_fps` | `15.0` | 推流帧率 |
| `jpeg_quality` | `75` | JPEG 质量 |

调角度时用这个（纯画面，30 fps）：

```bash
ros2 launch go2_debug_stream stream.launch.py enable_inference:=false
```

## ⚠️ 必须知道的坑

**1. CLIP 权重是相对 CWD 找的**

```
/home/unitree/go2dev/ws/test/weights/clip/ViT-B-32.pt
```

所以容器必须 `-w /ws/test`（或先 `cd /ws/test`）。不在这个目录会尝试联网下载，然后因 Jetson 时钟不对报 `certificate is not yet valid`。

**2. 推理很慢（CPU 2.3 s/帧）**

所以画面上的框是「**上一次推理的结果**」叠在**最新**画面上——机器人或目标在动的时候框会明显滞后。这不是 bug，是 CPU 推理的正常表现；调角度时建议关掉推理看纯画面。

**3. Flask 跑在守护线程里**

`Ctrl-C` 会同时停 ROS 和 Flask。如果端口被占用（比如上次没退干净），先 `pkill -f stream_node`。

**4. `bool('false')` 是 `True`（实测踩过）**

launch 传进来的参数可能是**字符串**，用 `bool()` 强转会让 `enable_inference:=false` 完全失效。
节点里用 `as_bool()` 显式解析；launch 里用
`ParameterValue(LaunchConfiguration(...), value_type=bool)` 做类型转换。两边都要。

**5. yaml 会盖掉 launch 参数**

`parameters=[params_file, {dict}]` 这个写法里，**yaml 的值会赢**，`ros2 launch ... enable_inference:=false`
不生效。所以 launch 里**不要**塞 `config/stream.yaml`，只用 `LaunchConfiguration` + `DeclareLaunchArgument`。

**6. `colcon build --packages-select` 不会更新改动过的 Python 文件**

实测：源码里改了 `as_bool`，安装目录还是旧副本（`grep -c as_bool` 源码 3 / 安装 0），
节点行为完全没变。改完代码必须：

```bash
rm -rf build/go2_debug_stream install/go2_debug_stream
colcon build --packages-select go2_debug_stream
```

或者一开始就用 `colcon build --symlink-install`（推荐，之后改源码立即生效）。

**7. 容器里的 `AMENT_PREFIX_PATH` 指向宿主路径**

宿主上编译出来的 install 记录的是 `/home/unitree/go2dev/ws/install`，容器里只有 `/ws`。
所以 docker run 要**按原路径再挂一次**：

```
-v /home/unitree/go2dev/ws:/ws
-v /home/unitree/go2dev/ws:/home/unitree/go2dev/ws
```

并且 `env.sh` 里要有 `[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash`。


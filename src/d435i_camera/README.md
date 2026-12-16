# d435i_camera

Intel RealSense **D435i** 的 ROS 2 **Foxy** 相机节点。直连 `pyrealsense2`，**不依赖 realsense-ros**。

## 为什么不用 realsense-ros

| | 情况 |
| --- | --- |
| Foxy 二进制包 | **不存在**（Foxy 已 EOL，官方 apt 只到 Humble） |
| 源码编译 | 需要 librealsense + 内核补丁（`patch-realsense-ubuntu-L4T.sh`），动的是 L4T 内核，风险高 |
| 本机现状 | `librealsense2 2.54.2` + `pyrealsense2` **已装好**，`rs-enumerate-devices` 可用 |

所以这个节点只做一件事：`pyrealsense2` 取帧 → 发标准 `sensor_msgs`。下游的检测 / 伺服节点不需要知道相机从哪来。

## 话题

`topic_prefix` 默认 `/d435i`。

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `<prefix>/color/image_raw` | `sensor_msgs/Image` | **bgr8**，默认 640×480@30 |
| `<prefix>/color/camera_info` | `sensor_msgs/CameraInfo` | 含真实内参与畸变系数 |
| `<prefix>/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG，`publish_compressed:=true` 时 |
| `<prefix>/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | 16UC1，`enable_depth:=true` 时 |

> ⚠️ **前缀故意不叫 `/camera`**：本机 `go2_camera.service` 已经占用了 `/camera/color/image_raw`（Go2 本体相机）。同名会变成两个 publisher，下游一定乱。

## 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `width` / `height` | 640 / 480 | 见下方「已验证模式」 |
| `fps` | 30 | 定时器周期 = 1/fps |
| `topic_prefix` | `/d435i` | 话题前缀 |
| `frame_id` | `camera_color_optical_frame` | |
| `serial` | `""` | 空 = 第一台；多机时填序列号 |
| `enable_depth` | `false` | 发 16UC1 深度 |
| `align_depth` | `true` | 深度对齐到彩色 |
| `publish_compressed` | `false` | 额外发 JPEG |
| `compressed_every_n` | 10 | 每 N 帧发一次 JPEG |
| `jpeg_quality` | 80 | |
| `log_every_s` | 10.0 | 帧率日志间隔 |

## 编译

```bash
source /opt/ros/foxy/setup.bash
cd ~/go2dev/ws
colcon build --packages-select d435i_camera --symlink-install
source install/setup.bash
```

## 运行

```bash
# 最快验证
ros2 run d435i_camera d435i_node

# 带 launch（推荐）
ros2 launch d435i_camera d435i.launch.py

# 改分辨率
ros2 launch d435i_camera d435i.launch.py width:=1280 height:=720 fps:=30
```

**要和 Go2 的其他节点通信时，必须用同一套 DDS 配置**（否则 FastDDS ↔ CycloneDDS 互不可见）：

```bash
source /opt/ros/foxy/setup.bash
source $HOME/unitree_ros2-master/setup.sh      # 设 RMW_IMPLEMENTATION + CYCLONEDDS_URI
```

## 自检

⚠️ **Foxy 的两个 CLI 坑**（实测）：

- `ros2 topic echo --once` **不被支持**（`unrecognized arguments: --once`），要用 `timeout` 代替
- `ros2 topic hz` 在本机**不报数**（同一个 topic，Python 订阅者能正常收帧），别用它判断相机有没有工作

```bash
timeout 3 ros2 topic echo /d435i/color/camera_info | head -20
timeout 3 ros2 topic echo /d435i/color/image_raw | head -5

# 最可靠：看节点自己打印的帧率
ros2 run d435i_camera d435i_node
# -> capture 29.9 fps  publish 30.0 fps
```

## 性能注意（重要，别「优化」掉）

rclpy 给 `sensor_msgs/Image.data`（`uint8[]`）赋值时，**不同容器类型差三个数量级**：

| 赋给 `msg.data` 的类型 | 赋值耗时 | publish 耗时 | 有效上限 |
| --- | --- | --- | --- |
| `bytes` | **181.2 ms** | 1.3 ms | **5.5 Hz** |
| `bytearray` | 187.6 ms | 1.3 ms | 5.3 Hz |
| **`array.array('B')`** | **≈0 ms** | 1.0 ms | **>1000 Hz** |
| `np.ndarray` | 不支持（断言失败） | — | — |

`bytes` 会触发逐元素类型校验（640×480×3 = 921600 次），所以实测卡在 ~5 Hz，**和定时器设成多少完全无关**。

因此节点里用的是 `msg.data = array.array('B', img.tobytes())`。而且 `bytes` **不能**切片赋给 `array`：

```
ValueError: can only assign array (not "bytes") to array slice
```

自检数据（640×480@30，USB 3.2）：

```
capture 29.9 fps  publish 30.0 fps
```

## 已验证模式（2026-12，Jetson Orin NX，USB 3.2 / 5000M）

| 模式 | 实测帧率 | 内参 |
| --- | --- | --- |
| **640×480@30** | **30.0 fps** | fx=606.06 fy=605.31 cx=329.31 cy=242.67 |
| 640×480@15 | 15.0 fps | 同上 |
| 1280×720@15 | 15.0 fps | fx=909.09 fy=907.97 cx=653.96 cy=364.01 |
| 848×480@30 | ✗ 不支持（那是深度流模式） | — |

**畸变系数全为 0**（`inverse_brown_conrady`），说明彩色流已预校正 → 下游单目测距**不需要再做去畸变，也不需要 A4 纸标定 `f_y`**，直接用 `camera_info` 里的 `fy` 即可。

> ⚠️ **USB 口必须插 USB 3**。插在 USB 2.0 口上时 `lsusb -t` 显示 `480M`，1280×720 会拿不到，`rs.camera_info.usb_type_descriptor` 会显示 `2.1`。本机 USB 3 口在 Bus 02。

## 已知问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `Couldn't resolve requests` | 请求了不存在的模式（如 848×480 彩色） | 换 640×480 或 1280×720 |
| `start` 报 device busy | 别的进程占着相机（如 `realsense-viewer`） | `pkill -f realsense-viewer` |
| 容器内起不来 | 容器没映射 `/dev/video*` 和 USB 设备 | **相机节点跑在宿主**，检测节点在容器 |
| `rs.camera_info.usb_type_descriptor` = `2.1` | 插在 USB 2.0 口 | 换 USB 3 口 |

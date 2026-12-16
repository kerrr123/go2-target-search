#!/bin/bash
# WSL 侧：启动检测节点（GPU）。前提：Jetson 上的相机节点已在发压缩流。
#
# 关键点：用 venv 的 site-packages（torch / ultralytics / clip），
# 但解释器仍是系统 python3.10 —— 这样 `ros2 launch` 能正常跑。
#
# ============================================================
# 当前目标：纸皮长方形盒子
#
# 换目标时要一起改 4 个参数，只改词表会出现「检出了但被过滤掉」或「测距全错」：
#   classes          词表（英文，YOLO-World 是开放词汇）
#   target_height_m  盒子的【竖直真实高度】——单目测距 d = fy*H/h_px 靠它
#   h_max            框高占画面比例上限（盒子大，近距离能占满画面）
#   ar_max           长宽比上限（长方形横放时比杯子扁得多）
#
# 如果换回杯子，把这四个改回：
#   classes:="black cup,white cup"  target_height_m:=0.095
#   h_max:=0.60  ar_max:=3.0
# ============================================================
. /opt/ros/humble/setup.bash
. "$HOME/go2/install/setup.bash"

VENV_SP="$HOME/go2/venv/lib/python3.10/site-packages"
export PYTHONPATH="$VENV_SP:$PYTHONPATH"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
export ROS_LOCALHOST_ONLY=0

cd "$HOME/go2" || exit 1

exec ros2 launch go2_detector detector.launch.py \
  compressed:=true \
  image_topic:=/d435i/color/image_raw/compressed \
  classes:="cardboard box,box,carton" \
  imgsz:=640 \
  conf:=0.20 \
  conf_min:=0.25 \
  h_min:=0.05 \
  h_max:=0.90 \
  ar_min:=0.15 \
  ar_max:=6.0 \
  target_height_m:=0.12 \
  stable_frames:=2 \
  iou_min:=0.2 \
  lost_frames:=5 \
  output_topic:=/target/state

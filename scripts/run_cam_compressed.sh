#!/bin/bash
# Jetson 侧：只跑相机，发布压缩流
# ⚠️ fps 只能取 6/15/30
# ⚠️ 这里 **不能** 加 <Peers>：Foxy 的 CycloneDDS 版本不认，会让节点创建失败
#    （报 "rcl node's rmw handle is invalid"）。Peers 只加在 WSL 侧。
source /opt/ros/foxy/setup.bash
source /home/unitree/unitree_ros2-master/setup.sh >/dev/null 2>&1

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General></Domain></CycloneDDS>'

cd /home/unitree/go2dev/ws || exit 1
source install/setup.bash

pkill -x d435i_node 2>/dev/null
sleep 1

exec ros2 run d435i_camera d435i_node --ros-args \
  -p publish_compressed:=true \
  -p compressed_every_n:=1 \
  -p jpeg_quality:=80 \
  -p qos_reliability:=best_effort \
  -p fps:=15 \
  -p publish_rate:=15.0

#!/bin/bash
# 宿主上启动 go2_servo。额外参数透传给 launch：
#   bash run_servo.sh enable:=true prime_gait:=false        # 只打印、不预热
#   bash run_servo.sh enable:=true dry_run:=false max_wz:=0.5
source /opt/ros/foxy/setup.bash
source /home/unitree/unitree_ros2-master/setup.sh >/dev/null 2>&1
# ⚠️ 必须放在 setup.sh 之后：统一绑 eth0(收 WSL 的 Target) + wlan0(通底盘)
source /home/unitree/go2_docker/dds_env.sh

cd /home/unitree/go2dev/ws || exit 1
source install/setup.bash

exec ros2 launch go2_servo servo.launch.py "$@"

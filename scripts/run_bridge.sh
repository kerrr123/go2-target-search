#!/bin/bash
# 宿主上启动 go2_bridge。额外参数会透传给 launch：
#   bash run_bridge.sh                                   # 默认：不发任何指令
#   bash run_bridge.sh enable_motion:=true               # 只打印（dry_run 仍为 true）
#   bash run_bridge.sh enable_motion:=true dry_run:=false max_runtime_sec:=10.0
source /opt/ros/foxy/setup.bash
source /home/unitree/unitree_ros2-master/setup.sh >/dev/null 2>&1
# ⚠️ 必须放在 setup.sh 之后：统一绑 eth0 + wlan0，否则看不到底盘
source /home/unitree/go2_docker/dds_env.sh

cd /home/unitree/go2dev/ws || exit 1
source install/setup.bash

exec ros2 launch go2_bridge bridge.launch.py "$@"

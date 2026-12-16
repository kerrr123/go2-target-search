#!/bin/bash
# WSL 侧：手动启动 go2_bringup 的 wsl_stack.launch.py（source 全套环境后 exec ros2 launch）
#
# 用法：
#   bash ~/go2/run_wsl_stack.sh [launch 参数...]
#   bash ~/go2/run_wsl_stack.sh enable_web:=false
#
# 注意：start_search.sh 不调用本脚本，它在子 shell 里内联同一套 source/env 后直接
# `ros2 launch go2_bringup wsl_stack.launch.py`；改环境时两处要同步。
set +e

cd "${GO2_HOME:-$HOME/go2}" || exit 1

. /opt/ros/humble/setup.bash
. "$HOME/unitree_ros2-master/cyclonedds_ws/install/setup.bash"
. "$HOME/go2slam/install/setup.bash"
. "$HOME/go2/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
export ROS_LOCALHOST_ONLY=0

exec ros2 launch go2_bringup wsl_stack.launch.py "$@"

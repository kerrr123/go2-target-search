#!/bin/bash
# 启动网页端后端（WSL）
. /opt/ros/humble/setup.bash
. "$HOME/go2/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
export ROS_LOCALHOST_ONLY=0
export GO2_WEB_PORT="${GO2_WEB_PORT:-8000}"
exec python3 "$HOME/go2/web/server.py"

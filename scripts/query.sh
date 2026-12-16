#!/bin/bash
# 在 WSL 上发中文指令 -> 动态词表（自动 source 环境）
# 用法：bash ~/go2/query.sh "找红色的杯子"
. /opt/ros/humble/setup.bash
. "$HOME/go2/install/setup.bash"
export PYTHONPATH="$HOME/go2/venv/lib/python3.10/site-packages:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
export ROS_LOCALHOST_ONLY=0

exec python3 "$HOME/go2/query_send.py" "$@"

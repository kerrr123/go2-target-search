#!/bin/bash
# 语音指令 wrapper：bash ~/go2/voice.sh <wav文件> [--model small]
. /opt/ros/humble/setup.bash
. "$HOME/go2/install/setup.bash"
export PYTHONPATH="$HOME/go2/venv/lib/python3.10/site-packages:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
export ROS_LOCALHOST_ONLY=0

exec python3 "$HOME/go2/voice.py" "$@"

#!/bin/bash
# WSL 侧：5 秒内统计 /target/state 收到多少条（CLI 在这个环境不可靠，用 Python）
. /opt/ros/humble/setup.bash
. "$HOME/go2/install/setup.bash"
export PYTHONPATH="$HOME/go2/venv/lib/python3.10/site-packages:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General><Discovery><Peers><Peer address="192.168.123.18"/></Peers></Discovery></Domain></CycloneDDS>'
export ROS_LOCALHOST_ONLY=0

exec python3 "$HOME/go2/verify_target.py"

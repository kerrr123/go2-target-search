#!/bin/bash
# sport_cmd 的 wrapper —— 自动 source 正确的 DDS 环境。
#
# ⚠️ 不要直接 `python3 ~/go2_docker/sport_cmd.py`：
#    那样会继承仓库 setup.sh 里硬编码的 192.168.100.80，
#    WiFi 一换网段就报 "does not match an available interface"。
#
# 用法：
#   bash ~/go2_docker/sport.sh 1007 '{"x":0,"y":0.15,"z":0}' --yes
#   bash ~/go2_docker/sport.sh 1005 '{}' --yes
source /opt/ros/foxy/setup.bash
source /home/unitree/unitree_ros2-master/setup.sh >/dev/null 2>&1
source /home/unitree/go2_docker/dds_env.sh
cd /home/unitree/go2dev/ws || exit 1
source install/setup.bash

exec python3 /home/unitree/go2_docker/sport_cmd.py "$@"

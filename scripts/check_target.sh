#!/bin/bash
# 看 /target/state 的内容（含测距 distance_m）。
# 自动 source 正确环境，不用自己先 source。
#
# 用法：
#   bash ~/go2_docker/check_target.sh        # 默认看 8 秒
#   bash ~/go2_docker/check_target.sh 6
source /opt/ros/foxy/setup.bash
source /home/unitree/unitree_ros2-master/setup.sh >/dev/null 2>&1
source /home/unitree/go2_docker/dds_env.sh
cd /home/unitree/go2dev/ws || exit 1
source install/setup.bash

exec python3 /home/unitree/go2_docker/verify_target.py "$@"

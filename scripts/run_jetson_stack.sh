#!/bin/bash
# Jetson 侧：手动启动 go2_bringup 的 jetson_stack.launch.py
#
# 用法：
#   bash /home/unitree/go2_docker/run_jetson_stack.sh [launch 参数...]
#
# ⚠️ 默认参数与 start_search.sh ⑤⑥ 一致：enable_motion:=true、dry_run:=false，会真正使能执行端！
#    只验证/调试请显式关闸，例如：
#      bash ~/go2_docker/run_jetson_stack.sh enable_bridge:=false enable_servo:=false   # 只相机
#      bash ~/go2_docker/run_jetson_stack.sh dry_run:=true                             # 只打印
#
# 环境顺序与 run_bridge.sh / run_servo.sh 保持一致：
#   dds_env.sh 必须在 unitree_ros2-master/setup.sh 之后 source（覆盖成 eth0、且不加 <Peers>，
#   Foxy 的 CycloneDDS 不认 Peers，加了节点会创建失败）。
source /opt/ros/foxy/setup.bash
source /home/unitree/unitree_ros2-master/setup.sh >/dev/null 2>&1
source /home/unitree/go2_docker/dds_env.sh

cd /home/unitree/go2dev/ws || exit 1
source install/setup.bash

exec ros2 launch go2_bringup jetson_stack.launch.py "$@"

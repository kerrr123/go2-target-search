#!/bin/bash
# 只读自检：sport 服务在不在、bridge 有没有发东西
source /opt/ros/foxy/setup.bash
source /home/unitree/unitree_ros2-master/setup.sh >/dev/null 2>&1

echo "=== /api/sport/request（运动指令入口）==="
timeout 10 ros2 topic info /api/sport/request 2>/dev/null | head -4
echo
echo "=== /sportmodestate（底盘状态，验证反馈通道）==="
timeout 10 ros2 topic info /sportmodestate 2>/dev/null | head -4
echo
echo "=== /cmd_vel 上有没有发布者（bridge 不发，这是伺服发）==="
timeout 10 ros2 topic info /cmd_vel 2>/dev/null | head -4
echo
echo "=== 姿态（确认狗是站着还是趴着）==="
timeout 5 ros2 topic echo /sportmodestate --once 2>/dev/null | head -12 || true

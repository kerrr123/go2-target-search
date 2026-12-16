#!/bin/bash
# WSL 侧：一起停掉两端
JETSON_HOST="${JETSON_HOST:-unitree@192.168.123.18}"
: "${JETSON_PASS:?请先设置环境变量 JETSON_PASS（Jetson 的 SSH 密码）}"
export SSHPASS="$JETSON_PASS"
SSH="sshpass -e ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR $JETSON_HOST"

echo "停 WSL 检测节点..."
pkill -f "go2_detector.detector_node" 2>/dev/null
pkill -f "ros2 launch go2_detector" 2>/dev/null

echo "停 Jetson 相机..."
$SSH "pkill -x d435i_node 2>/dev/null; echo camera stopped"

echo "done"

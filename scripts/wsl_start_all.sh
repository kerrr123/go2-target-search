#!/bin/bash
# WSL 侧一条命令起两端：Jetson 相机（压缩流）+ WSL 检测（GPU）
# 停：bash ~/go2/wsl_stop_all.sh
JETSON_HOST="${JETSON_HOST:-unitree@192.168.123.18}"
: "${JETSON_PASS:?请先设置环境变量 JETSON_PASS（Jetson 的 SSH 密码）}"
export SSHPASS="$JETSON_PASS"
SSH="sshpass -e ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR $JETSON_HOST"

echo "[1/2] 启动 Jetson 相机（压缩流 15 fps）..."
$SSH "pkill -x d435i_node 2>/dev/null; sleep 1; nohup /home/unitree/go2_docker/run_cam_compressed.sh > /tmp/cam_comp.log 2>&1 & sleep 8; grep -E 'ready' /tmp/cam_comp.log | tail -1"

echo "[2/2] 启动 WSL 检测节点（GPU）..."
echo "    Ctrl-C 只停检测；相机请用 bash ~/go2/wsl_stop_all.sh 一起停"
exec bash "$HOME/go2/wsl_detector.sh"

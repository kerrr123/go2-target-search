#!/bin/bash
# 停掉 WSL 侧的检测节点。
# ⚠️ 必须用脚本调用：如果在 bash -c 里直接写 pkill -f "go2_detector"，
#    那条命令行本身含匹配串，pkill 会先把自己杀掉。
pkill -f "go2_detector.detector_node" 2>/dev/null
pkill -f "ros2 launch go2_detector" 2>/dev/null
sleep 2
echo "剩余 detector 进程:"
pgrep -af "detector_node" | grep -v "pgrep\|bash -c" | head -3 || echo "  (无)"

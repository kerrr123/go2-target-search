#!/bin/bash
# 停掉 go2_bridge（独立脚本，避免 pkill -f 匹配到 ssh 自己的命令行而自杀）
pkill -x bridge_node 2>/dev/null
pkill -f "go2_bridge bridge.launch" 2>/dev/null
pkill -f "ros2 launch go2_bridge" 2>/dev/null
sleep 1
echo "bridge stopped; 残留:"
pgrep -af bridge_node | head -3 || echo "  (无)"

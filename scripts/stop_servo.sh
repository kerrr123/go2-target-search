#!/bin/bash
# 停掉 go2_servo（独立脚本，避免 pkill -f 匹配到 ssh 自己的命令行）
pkill -x servo_node 2>/dev/null
pkill -f "go2_servo servo.launch" 2>/dev/null
sleep 1
echo "servo stopped; 残留:"
pgrep -af servo_node | head -3 || echo "  (无)"

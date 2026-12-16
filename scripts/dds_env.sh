#!/bin/bash
# 统一 DDS 环境 —— 所有 Jetson 节点都必须 source 本文件。
#
# ⚠️ 必须在 `source unitree_ros2-master/setup.sh` 之后 source：
#    那个脚本会把 CYCLONEDDS_URI 硬编码成 192.168.100.80(wlan0)。
#    Go2 一换 WiFi 网段，这个地址就不存在，直接
#    "does not match an available interface" 拒绝创建节点。
#
# ⭐ 结论：只绑 eth0 就够了（2026-12-11 实测，用 Python 订阅器验证）
#
#   只绑 eth0  → /sportmodestate 有数据 ✅，/api/sport/request 订阅者 1 ✅
#   只绑 wlan0 → /sportmodestate 收不到 ❌
#   双网卡     → 会把 wlan0 的 192.168.100.80 locator 广告出去，
#                WSL(192.168.123.x) 往那儿发包全部失败，刷
#                "ddsi_udp_conn_write to udp/192.168.100.80:xxxxx failed"
#
# 为什么 eth0 就能到底盘：机器人上有 ddsrouter 在 192.168.123.18:7400 监听，
# 它把机器人内部的 sport API / 状态 topic 桥接到 eth0 网段。
# 所以【不要再绑 wlan0】，那是多余且有害的。
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General></Domain></CycloneDDS>'

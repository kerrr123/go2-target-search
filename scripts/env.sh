source /opt/ros/foxy/setup.bash
source "/home/unitree/unitree_ros2-master/setup.sh"

# ⚠️ 仓库 setup.sh 把 CYCLONEDDS_URI 硬编码成 192.168.100.80(wlan0)，
# Go2 换 WiFi 网段就报 "does not match an available interface" 拒绝建节点。
#
# ⭐ 只绑 eth0（2026-12-11 实测）：机器人上有 ddsrouter 在 192.168.123.18:7400
# 把内部 sport API / 状态 topic 桥到 eth0。绑 wlan0 反而会把 192.168.100.80
# 的 locator 广告出去，让 WSL(192.168.123.x) 往那儿发包全部失败。
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General></Domain></CycloneDDS>'

export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH
export PATH=/usr/local/cuda-11.4/bin:$PATH
export LD_LIBRARY_PATH=/usr/local/cuda-11.4/lib64:$LD_LIBRARY_PATH
export PATH="$HOME/.local/bin:$PATH"
unset ROS_LOCALHOST_ONLY 2>/dev/null

[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash

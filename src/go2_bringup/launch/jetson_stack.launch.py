"""Jetson 侧全栈 bringup：d435i 相机压缩流 + go2_bridge + go2_servo。

对应原 start_search.sh 的 ② 中 Jetson 相机（原 run_cam_compressed.sh）+
⑤ bridge（run_bridge.sh）+ ⑥ servo（run_servo.sh）。一个 launch 只负责一台机器（Jetson），
跨机（WSL↔Jetson）+ 双 ROS 版本（Humble/Foxy）不能合进一个 launch。

⚠️ 运行前必须由 run_jetson_stack.sh（或 start_search.sh 的 ssh 调用）先 source：
     /opt/ros/foxy/setup.bash
     /home/unitree/unitree_ros2-master/setup.sh
     /home/unitree/go2_docker/dds_env.sh     ← 必须在 unitree setup.sh 之后，覆盖 CYCLONEDDS_URI 为 eth0、且不带 Peers
     /home/unitree/go2dev/ws/install/setup.bash
   （dds_env.sh 只绑 eth0、不加 <Peers>：Foxy 的 CycloneDDS 不认 Peers，加了节点会创建失败。）

⚠️ 默认安全：enable_motion=false、dry_run=true（与 bridge.launch.py / servo.launch.py
   自身默认一致）。直接 `ros2 launch go2_bringup jetson_stack.launch.py` 只会启动
   相机/bridge/servo，其中 bridge/servo 处于只打印、不使能运动的状态（dry_run 只打印；
   bridge 还默认 disarmed）。真正使能执行端必须显式传
   `enable_motion:=true dry_run:=false`——start_search.sh ⑤⑥ 正是显式这样传。
   只验证/调试时保持默认即可；例如只看相机：
     ros2 launch go2_bringup jetson_stack.launch.py enable_bridge:=false enable_servo:=false
   不要在机器人旁边意外使能；当前 bridge 还要求 /search/mode 合法授权心跳且
   Agile state_code==100，servo 仅 /search/mode=servo 授权，不满足不会运动。

参数（默认安全）：
  enable_camera  true    d435i 相机压缩流（/d435i/color/image_raw/compressed）
  enable_bridge  true    go2_bridge（include bridge.launch.py；默认不使能运动）
  enable_servo   true    go2_servo（include servo.launch.py；默认只打印）
  enable_motion  false   bridge 的 enable_motion 闸（真正使能需显式 true）
  dry_run        true    bridge 与 servo 共用的 dry_run 闸（真正使能需显式 false）

日志：launch 往 stdout 打；start_search.sh 按步骤重定向到
  /tmp/cam_comp.log（相机）、/tmp/bridge.log（bridge）、/tmp/servo.log（servo）。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    bridge_share = get_package_share_directory('go2_bridge')
    servo_share = get_package_share_directory('go2_servo')

    enable_camera = LaunchConfiguration('enable_camera')
    enable_bridge = LaunchConfiguration('enable_bridge')
    enable_servo = LaunchConfiguration('enable_servo')
    enable_motion = LaunchConfiguration('enable_motion')
    dry_run = LaunchConfiguration('dry_run')

    # 相机：与 run_cam_compressed.sh 完全相同的参数/压缩流配置。
    # 说明：d435i_camera 自带的 d435i.launch.py 只暴露 width/height/fps/topic_prefix/
    # enable_depth/publish_compressed，没有 compressed_every_n/jpeg_quality/
    # qos_reliability/publish_rate；为了与 run_cam_compressed.sh 行为逐项一致
    # （compressed_every_n=1、qos=best_effort、publish_rate=15.0 等），这里直接起同一个
    # d435i_node 可执行文件并传同样的参数，而不是 include d435i.launch.py 丢掉这四项。
    camera = Node(
        package='d435i_camera',
        executable='d435i_node',
        name='d435i_camera',
        output='screen',
        parameters=[{
            'publish_compressed': True,
            'compressed_every_n': 1,
            'jpeg_quality': 80,
            'qos_reliability': 'best_effort',
            'fps': 15,
            'publish_rate': 15.0,
        }],
        condition=IfCondition(enable_camera),
    )

    # bridge：与 start_search.sh ⑤ 一致的参数
    # （cmd_vel_topic:=/cmd_vel_mux max_vyaw:=1.2 soft_start_sec:=0.1；
    #  start_search.sh ⑤ 显式传 enable_motion:=true dry_run:=false；本 launch 默认安全
    #  enable_motion=false dry_run=true，即默认不使能运动）
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bridge_share, 'launch', 'bridge.launch.py')),
        launch_arguments=[
            ('enable_motion', enable_motion),
            ('dry_run', dry_run),
            ('cmd_vel_topic', '/cmd_vel_mux'),
            ('max_vyaw', '1.2'),
            ('soft_start_sec', '0.1'),
        ],
        condition=IfCondition(enable_bridge),
    )

    # servo：与 start_search.sh ⑥ 一致的参数
    # （enable:=true enable_approach:=true prime_gait:=false
    #   cmd_topic:=/cmd_vel_servo kp_v:=0.8 max_vx:=0.32 min_vx:=0.28
    #   standoff_m:=0.6 arrive_band:=0.1 min_distance_m:=0.55；
    #  start_search.sh ⑥ 显式传 dry_run:=false；本 launch 默认 dry_run=true，即默认只打印）
    # H-06：min_distance_m 从 0.45 收紧到 0.55（= 节点默认，仍 < standoff_m 0.6）。
    # 理由：0.45 比节点默认更宽松；单目测距 d=focal_py*target_height_m/box_h_px
    # 受目标高度假设影响（0.12 vs 杯子真实约 0.095 → 高度高估 26% → 估计距离偏大
    # 约 26%），再叠加约 ±15% 单目误差，估计 0.45m 时真实距离可能低至约 0.31m。
    # 取 0.55 留出安全余量；standoff/arrive_band 保持 0.6/0.1（0.5–0.7 到位窗）。
    # 这是软件保守值，实际停距仍需真机现场标定验证。
    servo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(servo_share, 'launch', 'servo.launch.py')),
        launch_arguments=[
            ('enable', 'true'),
            ('dry_run', dry_run),
            ('enable_approach', 'true'),
            ('prime_gait', 'false'),
            ('cmd_topic', '/cmd_vel_servo'),
            ('kp_v', '0.8'),
            ('max_vx', '0.32'),
            ('min_vx', '0.28'),
            ('standoff_m', '0.6'),
            ('arrive_band', '0.1'),
            ('min_distance_m', '0.55'),
        ],
        condition=IfCondition(enable_servo),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_camera', default_value='true',
            description='启动 d435i 相机压缩流（同 run_cam_compressed.sh 参数）'),
        DeclareLaunchArgument(
            'enable_bridge', default_value='true',
            description='启动 go2_bridge（include bridge.launch.py）'),
        DeclareLaunchArgument(
            'enable_servo', default_value='true',
            description='启动 go2_servo（include servo.launch.py）'),
        DeclareLaunchArgument(
            'enable_motion', default_value='false',
            description='bridge enable_motion 闸；默认 false（安全，不使能运动）。真正使能需显式 enable_motion:=true dry_run:=false（start_search.sh ⑤ 显式传）'),
        DeclareLaunchArgument(
            'dry_run', default_value='true',
            description='bridge/servo 的 dry_run 闸；默认 true（只打印、不使能运动，与两节点自身默认一致）。真正使能需显式 dry_run:=false（start_search.sh ⑤⑥ 显式传）'),
        camera,
        bridge,
        servo,
    ])

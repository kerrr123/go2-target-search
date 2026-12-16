"""WSL 侧全栈 bringup：detector + Nav2 + cmd_vel_mux + search_manager + web。

对应原 start_search.sh 的 ② 中 WSL 检测 + ④ Nav2 + ⑦ mux/search + ⑧ web。
一个 launch 只负责一台机器（WSL）；Jetson 侧见 jetson_stack.launch.py。

前置条件（由 start_search.sh 或 run_wsl_stack.sh 在 launch 之前设置）：
  * source /opt/ros/humble/setup.bash
  * source ~/unitree_ros2-master/cyclonedds_ws/install/setup.bash   （Nav2 驱动用）
  * source ~/go2slam/install/setup.bash                              （go2_navigation2）
  * source ~/go2/install/setup.bash                                  （go2_detector / go2_bringup）
  * RMW_IMPLEMENTATION=rmw_cyclonedds_cpp、CYCLONEDDS_URI（带 Jetson Peer）、ROS_LOCALHOST_ONLY=0
  * 当前目录为 ~/go2（detector 权重 yolov8s-worldv2.pt 是相对路径；run_* 脚本自身会再 source 环境）

日志（前端 /api/logs 约定，保持 /tmp 下同名文件）：
  /tmp/det.log        由本 launch 的 log_router 分流 detector_node 输出
  /tmp/nav2.log       默认路由：Nav2（含 driver/core/perception）各节点输出
  /tmp/mux.log        cmd_vel_mux
  /tmp/search.log     search_manager
  /tmp/web.log        web/server.py
  /tmp/bringup.log    launch 总控输出（由 start_search.sh 的 shell 重定向写入）
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from go2_bringup.log_router import install_log_router

# 与 scripts/wsl_detector.sh 里的 detector.launch.py 参数保持完全一致
# （改检测目标/阈值时两边要同步；README 有说明）
# 注意：本文件新增的 lost_hold_sec/conf_hyst 只在 wsl_stack 生效（主栈）；
# scripts/wsl_detector.sh 未在本次改动范围，单独用它调试时仍是旧默认
# （lost_hold_sec=0、conf_hyst=0），需要时手动传 lost_hold_sec:=1.0 conf_hyst:=0.05。
# H-06：target_height_m 由 launch arg `detector_target_height_m` 提供（默认 0.12，
# 与当前纸箱任务一致；换算目标为杯子时约 0.095）。单目测距公式
#   d = focal_py * target_height_m / box_h_px
# 目标高度假设直接决定距离估计；单目测距本身约有 ±15% 误差，换目标必须同步
# target_height_m，并注意 min_distance_m / standoff_m 是“原始估计停距”，真实
# 停距会随高度假设偏差而偏移；现场标定后再调。
DETECTOR_ARGS = [
    ('compressed', 'true'),
    ('image_topic', '/d435i/color/image_raw/compressed'),
    ('classes', 'cardboard box,box,carton'),
    ('imgsz', '640'),
    ('conf', '0.20'),
    ('conf_min', '0.25'),
    ('h_min', '0.05'),
    ('h_max', '0.90'),
    ('ar_min', '0.15'),
    ('ar_max', '6.0'),
    ('target_height_m', LaunchConfiguration('detector_target_height_m')),
    ('stable_frames', '2'),
    ('iou_min', '0.2'),
    # 现场抖动修复（2026-12-15 日志）：目标在视野内时分数在 0.25–0.36 抖动，
    # 实测 ~14.8 帧/s；lost_frames=5 仅 ~0.34s，而 LOST→FOUND 中位 0.20–0.30s，
    # 导致 target LOST/FOUND 每 ~2–3s 频闪。保持 lost_frames=5 不变（tests/
    # test_servo.py 静态锁定该默认），新增 lost_hold_sec=1.0：还要距最近一次
    # 命中 >=1s 才清候选，即约 1s 无命中才 LOST（不随帧率/推理卡顿波动），
    # 期间沿用最后候选保持 valid。并配合 conf_hyst=0.05：已锁定候选（同类且
    # IoU>=iou_min=0.2）可用 0.25-0.05=0.20 续检（与后端 conf=0.20 一致），
    # 吸收贴近 conf_min 的分数抖动；新候选仍须 >= conf_min=0.25，
    # h_min/h_max/ar_min/ar_max 几何过滤不变。conf_min 不降低。
    ('lost_frames', '5'),
    ('lost_hold_sec', '1.0'),
    ('conf_hyst', '0.05'),
    ('output_topic', '/target/state'),
]


def _bool(context, name):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    return value in ('true', '1', 'yes', 'on')


def _launch_setup(context, *args, **kwargs):
    go2_home = os.path.expanduser(
        LaunchConfiguration('go2_home').perform(context))
    detector_log = LaunchConfiguration('detector_log').perform(context)
    nav2_log = LaunchConfiguration('nav2_log').perform(context)
    mux_log = LaunchConfiguration('mux_log').perform(context)
    search_log = LaunchConfiguration('search_log').perform(context)
    web_log = LaunchConfiguration('web_log').perform(context)

    enable_detector = _bool(context, 'enable_detector')
    enable_nav2 = _bool(context, 'enable_nav2')
    enable_mux = _bool(context, 'enable_mux')
    enable_search = _bool(context, 'enable_search')
    enable_web = _bool(context, 'enable_web')

    # ---- 日志路由：恢复每个服务一个 /tmp/*.log 的约定 ----
    # 进程名 = Node 的 executable basename / ExecuteProcess 的 name（launch 内部命名规则）
    routes = {}
    if enable_detector:
        routes['detector_node'] = detector_log
    if enable_mux:
        routes['cmd_vel_mux'] = mux_log
    if enable_search:
        routes['search_manager'] = search_log
    if enable_web:
        routes['web_server'] = web_log
    install_log_router(routes=routes, default_log=nav2_log)

    actions = []

    # ---- 检测节点：include 已安装的 go2_detector/detector.launch.py ----
    # 与 wsl_detector.sh 一致：把 venv 的 site-packages 塞进 PYTHONPATH（torch/ultralytics/clip），
    # 解释器仍是系统 python3.10，这样 ros2 launch / rclpy 能跑。
    # 用 scoped GroupAction 让 PYTHONPATH 只影响 detector，不污染其他服务（run_*.sh 会自己 source 环境）。
    if enable_detector:
        detector_launch = os.path.join(
            get_package_share_directory('go2_detector'),
            'launch', 'detector.launch.py')
        py_ver = 'python{}.{}'.format(sys.version_info[0], sys.version_info[1])
        venv_site = os.path.join(
            go2_home, 'venv', 'lib', py_ver, 'site-packages')
        detector_pythonpath = venv_site
        if os.environ.get('PYTHONPATH'):
            detector_pythonpath += ':' + os.environ['PYTHONPATH']
        actions.append(GroupAction(
            scoped=True,
            actions=[
                SetEnvironmentVariable('PYTHONPATH', detector_pythonpath),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(detector_launch),
                    launch_arguments=DETECTOR_ARGS,
                ),
            ],
        ))

    # ---- Nav2：include 已安装的 go2_navigation2/go2_nav2.launch.py ----
    # 与原 ④ 完全相同的参数（安全闸保持关闭）。
    if enable_nav2:
        nav2_launch = os.path.join(
            get_package_share_directory('go2_navigation2'),
            'launch', 'go2_nav2.launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments=[
                ('enable_twist_bridge', 'false'),
                ('use_nav2_rviz', 'false'),
            ],
        ))

    # ---- mux / search_manager / web：调用原有 wrapper（内部 source 环境 + exec python3）----
    # output='screen' 让 launch 捕获输出，再经 log_router 写到各自的 /tmp/*.log。
    # wrapper 里的 exec 保证 SIGINT 直接送到 python 进程，launch 退出时能优雅收尾。
    if enable_mux:
        actions.append(ExecuteProcess(
            cmd=['bash', os.path.join(go2_home, 'run_mux.sh')],
            name='cmd_vel_mux',
            output='screen',
            output_format='{line}',
            emulate_tty=False,
        ))
    if enable_search:
        actions.append(ExecuteProcess(
            cmd=['bash', os.path.join(go2_home, 'run_search.sh')],
            name='search_manager',
            output='screen',
            output_format='{line}',
            emulate_tty=False,
        ))
    if enable_web:
        actions.append(ExecuteProcess(
            cmd=['bash', os.path.join(go2_home, 'run_web.sh')],
            name='web_server',
            output='screen',
            output_format='{line}',
            emulate_tty=False,
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'go2_home', default_value=os.path.expanduser('~/go2'),
            description='部署目录（run_mux.sh/run_search.sh/run_web.sh/venv 所在）'),
        DeclareLaunchArgument(
            'enable_detector', default_value='true',
            description='启动 go2_detector 检测节点（include detector.launch.py）'),
        DeclareLaunchArgument(
            'enable_nav2', default_value='true',
            description='启动 Nav2（include go2_nav2.launch.py，enable_twist_bridge=false）'),
        DeclareLaunchArgument(
            'enable_mux', default_value='true',
            description='启动 cmd_vel_mux（run_mux.sh）'),
        DeclareLaunchArgument(
            'enable_search', default_value='true',
            description='启动 search_manager（run_search.sh）'),
        DeclareLaunchArgument(
            'enable_web', default_value='true',
            description='启动网页后端 web/server.py（run_web.sh）'),
        DeclareLaunchArgument(
            'detector_log', default_value='/tmp/det.log',
            description='检测节点日志文件'),
        DeclareLaunchArgument(
            'detector_target_height_m', default_value='0.12',
            description='单目测距假设的目标真实高度（m，默认 0.12 保持当前纸箱任务行为；'
                        '杯子约 0.095）。d=focal_py*target_height_m/box_h_px，'
                        '换目标必须同步此项；单目测距约 ±15% 误差，'
                        '真实停距受高度假设影响，现场标定后再调'),
        DeclareLaunchArgument(
            'nav2_log', default_value='/tmp/nav2.log',
            description='Nav2 日志文件（同时是未命中路由的默认日志）'),
        DeclareLaunchArgument(
            'mux_log', default_value='/tmp/mux.log',
            description='cmd_vel_mux 日志文件'),
        DeclareLaunchArgument(
            'search_log', default_value='/tmp/search.log',
            description='search_manager 日志文件'),
        DeclareLaunchArgument(
            'web_log', default_value='/tmp/web.log',
            description='网页后端日志文件'),
        OpaqueFunction(function=_launch_setup),
    ])

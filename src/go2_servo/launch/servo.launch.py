from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def p(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    return LaunchDescription([
        DeclareLaunchArgument('target_topic', default_value='/target/state'),
        DeclareLaunchArgument('cmd_topic', default_value='/cmd_vel_servo'),

        # 两道闸，默认全关
        DeclareLaunchArgument('enable', default_value='false'),
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('max_runtime_sec', default_value='0.0'),

        # 运动授权门控（跨机心跳）：只有最近 arm_timeout_sec 内收到
        # /search/mode=servo 才允许非零输出；stop/nav/scan/超时立即撤销
        DeclareLaunchArgument('arm_topic', default_value='/search/mode'),
        DeclareLaunchArgument('arm_timeout_sec', default_value='1.5'),

        DeclareLaunchArgument('kp', default_value='0.003'),
        DeclareLaunchArgument('sign', default_value='-1.0'),
        DeclareLaunchArgument('max_wz', default_value='0.40'),
        DeclareLaunchArgument('deadband_px', default_value='30.0'),
        DeclareLaunchArgument('lowpass_tau', default_value='0.15'),
        DeclareLaunchArgument('min_wz', default_value='0.0'),

        DeclareLaunchArgument('target_timeout', default_value='1.5'),
        DeclareLaunchArgument('lost_hold_sec', default_value='0.30'),
        DeclareLaunchArgument('publish_rate', default_value='15.0'),

        DeclareLaunchArgument('enable_approach', default_value='false'),
        DeclareLaunchArgument('kp_v', default_value='0.40'),
        DeclareLaunchArgument('max_vx', default_value='0.25'),
        DeclareLaunchArgument('min_vx', default_value='0.16'),
        DeclareLaunchArgument('standoff_m', default_value='0.70'),
        DeclareLaunchArgument('arrive_band', default_value='0.10'),
        DeclareLaunchArgument('min_distance_m', default_value='0.55'),

        # 前进避障门控（H-05）：只约束 vx>0；/scan 缺失/过期/前方障碍 → vx=0
        DeclareLaunchArgument('obstacle_topic', default_value='/scan'),
        DeclareLaunchArgument('require_clear_scan', default_value='true'),
        DeclareLaunchArgument('obstacle_stop_distance', default_value='0.55'),
        DeclareLaunchArgument('obstacle_fov_deg', default_value='60.0'),
        DeclareLaunchArgument('obstacle_timeout_sec', default_value='1.0'),

        DeclareLaunchArgument('prime_gait', default_value='false'),
        DeclareLaunchArgument('prime_vx', default_value='0.15'),
        DeclareLaunchArgument('prime_wz', default_value='0.30'),
        DeclareLaunchArgument('prime_duration', default_value='0.50'),
        DeclareLaunchArgument('prime_settle', default_value='2.00'),

        Node(
            package='go2_servo',
            executable='servo_node',
            name='go2_servo',
            output='screen',
            parameters=[{
                'target_topic': p('target_topic', str),
                'cmd_topic': p('cmd_topic', str),
                'enable': p('enable', bool),
                'dry_run': p('dry_run', bool),
                'max_runtime_sec': p('max_runtime_sec', float),
                'arm_topic': p('arm_topic', str),
                'arm_timeout_sec': p('arm_timeout_sec', float),
                'kp': p('kp', float),
                'sign': p('sign', float),
                'max_wz': p('max_wz', float),
                'deadband_px': p('deadband_px', float),
                'lowpass_tau': p('lowpass_tau', float),
                'min_wz': p('min_wz', float),
                'target_timeout': p('target_timeout', float),
                'lost_hold_sec': p('lost_hold_sec', float),
                'publish_rate': p('publish_rate', float),
                'enable_approach': p('enable_approach', bool),
                'kp_v': p('kp_v', float),
                'max_vx': p('max_vx', float),
                'min_vx': p('min_vx', float),
                'standoff_m': p('standoff_m', float),
                'arrive_band': p('arrive_band', float),
                'min_distance_m': p('min_distance_m', float),
                'obstacle_topic': p('obstacle_topic', str),
                'require_clear_scan': p('require_clear_scan', bool),
                'obstacle_stop_distance': p('obstacle_stop_distance', float),
                'obstacle_fov_deg': p('obstacle_fov_deg', float),
                'obstacle_timeout_sec': p('obstacle_timeout_sec', float),
                'prime_gait': p('prime_gait', bool),
                'prime_vx': p('prime_vx', float),
                'prime_wz': p('prime_wz', float),
                'prime_duration': p('prime_duration', float),
                'prime_settle': p('prime_settle', float),
            }],
        ),
    ])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# ⚠️ 必须用 ParameterValue(..., value_type=...) 声明类型。
# launch 传进来的都是字符串，bool('false') 是 True —— 这个坑踩过。


def generate_launch_description():
    def p(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    return LaunchDescription([
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel_mux'),
        DeclareLaunchArgument('sport_request_topic', default_value='/api/sport/request'),

        # 两道安全闸：默认都不开
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('max_runtime_sec', default_value='0.0'),

        # 运动授权门控（跨机心跳）：默认 disarmed；仅 /search/mode=nav/scan/servo
        # 且心跳新鲜才 armed，stop/超时即解除并 StopMove+归还控制权
        DeclareLaunchArgument('arm_topic', default_value='/search/mode'),
        DeclareLaunchArgument('arm_timeout_sec', default_value='1.5'),

        # 机器人状态校验：要求 /sportmodestate 的 error_code==100(Agile)
        DeclareLaunchArgument('require_agile_state', default_value='true'),
        DeclareLaunchArgument('state_topic', default_value='/sportmodestate'),
        DeclareLaunchArgument('state_timeout_sec', default_value='1.0'),
        # stand_down 在 armed->disarmed 后仍放行的宽限窗口（兼容 search_manager 顺序）
        DeclareLaunchArgument('pose_grace_sec', default_value='2.0'),

        # 健康门（H-07）：实测 /lf/lowstate（unitree_go/LowState）提供
        # bms_state.soc / bq_ntc,mcu_ntc / motor_state[].temperature / imu_state.rpy
        DeclareLaunchArgument('require_health_state', default_value='true'),
        DeclareLaunchArgument('health_topic', default_value='/lf/lowstate'),
        DeclareLaunchArgument('health_timeout_sec', default_value='2.0'),
        DeclareLaunchArgument('battery_min_soc', default_value='20.0'),
        DeclareLaunchArgument('battery_max_temp_c', default_value='55.0'),
        DeclareLaunchArgument('motor_max_temp_c', default_value='75.0'),
        DeclareLaunchArgument('fall_pitch_deg', default_value='45.0'),
        DeclareLaunchArgument('fall_roll_deg', default_value='45.0'),
        DeclareLaunchArgument('fall_confirm_sec', default_value='0.5'),

        # C-08：armed 且已夺权时，连续这么久无非零新 cmd 就归还控制权
        DeclareLaunchArgument('idle_release_sec', default_value='1.0'),

        DeclareLaunchArgument('max_vx', default_value='0.30'),
        DeclareLaunchArgument('max_vy', default_value='0.0'),
        DeclareLaunchArgument('max_vyaw', default_value='0.60'),
        DeclareLaunchArgument('deadband', default_value='0.02'),
        DeclareLaunchArgument('min_turn_vyaw', default_value='0.0'),

        DeclareLaunchArgument('command_timeout', default_value='0.50'),
        DeclareLaunchArgument('soft_start_sec', default_value='0.30'),
        DeclareLaunchArgument('retrigger_interval', default_value='0.50'),

        DeclareLaunchArgument('claim_joystick', default_value='true'),
        DeclareLaunchArgument('claim_retry_sec', default_value='3.0'),

        Node(
            package='go2_bridge',
            executable='bridge_node',
            name='go2_bridge',
            output='screen',
            parameters=[{
                'cmd_vel_topic': p('cmd_vel_topic', str),
                'sport_request_topic': p('sport_request_topic', str),
                'enable_motion': p('enable_motion', bool),
                'dry_run': p('dry_run', bool),
                'max_runtime_sec': p('max_runtime_sec', float),
                'arm_topic': p('arm_topic', str),
                'arm_timeout_sec': p('arm_timeout_sec', float),
                'require_agile_state': p('require_agile_state', bool),
                'state_topic': p('state_topic', str),
                'state_timeout_sec': p('state_timeout_sec', float),
                'pose_grace_sec': p('pose_grace_sec', float),
                'require_health_state': p('require_health_state', bool),
                'health_topic': p('health_topic', str),
                'health_timeout_sec': p('health_timeout_sec', float),
                'battery_min_soc': p('battery_min_soc', float),
                'battery_max_temp_c': p('battery_max_temp_c', float),
                'motor_max_temp_c': p('motor_max_temp_c', float),
                'fall_pitch_deg': p('fall_pitch_deg', float),
                'fall_roll_deg': p('fall_roll_deg', float),
                'fall_confirm_sec': p('fall_confirm_sec', float),
                'idle_release_sec': p('idle_release_sec', float),
                'max_vx': p('max_vx', float),
                'max_vy': p('max_vy', float),
                'max_vyaw': p('max_vyaw', float),
                'deadband': p('deadband', float),
                'min_turn_vyaw': p('min_turn_vyaw', float),
                'command_timeout': p('command_timeout', float),
                'soft_start_sec': p('soft_start_sec', float),
                'retrigger_interval': p('retrigger_interval', float),
                'claim_joystick': p('claim_joystick', bool),
                'claim_retry_sec': p('claim_retry_sec', float),
            }],
        ),
    ])

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 注意：不要把 config/stream.yaml 塞进 parameters 列表——
    # 实测 yaml 里的值会盖掉 launch 参数（enable_inference:=false 会失效）。
    # yaml 只作为文档 / `--params-file` 参考保留。
    _ = get_package_share_directory('go2_debug_stream')

    def p(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='1314'),
        DeclareLaunchArgument('host', default_value='0.0.0.0'),
        DeclareLaunchArgument('topic', default_value='/d435i/color/image_raw'),
        DeclareLaunchArgument('target_topic', default_value='/target/state'),
        DeclareLaunchArgument('draw_target', default_value='true'),
        DeclareLaunchArgument('enable_inference', default_value='false'),
        DeclareLaunchArgument('classes', default_value='black cup,white cup'),
        DeclareLaunchArgument('weights', default_value='yolov8s-worldv2.pt'),
        DeclareLaunchArgument('conf', default_value='0.2'),
        DeclareLaunchArgument('stream_fps', default_value='15.0'),
        DeclareLaunchArgument('jpeg_quality', default_value='75'),
        DeclareLaunchArgument('overlay', default_value='true'),

        Node(
            package='go2_debug_stream',
            executable='stream_node',
            name='debug_stream',
            output='screen',
            parameters=[{
                'port': p('port', int),
                'host': p('host', str),
                'topic': p('topic', str),
                'target_topic': p('target_topic', str),
                'draw_target': p('draw_target', bool),
                'enable_inference': p('enable_inference', bool),
                'classes': p('classes', str),
                'weights': p('weights', str),
                'conf': p('conf', float),
                'stream_fps': p('stream_fps', float),
                'jpeg_quality': p('jpeg_quality', int),
                'overlay': p('overlay', bool),
            }],
        ),
    ])


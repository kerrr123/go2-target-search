import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('d435i_camera'), 'config', 'd435i.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('fps', default_value='30'),
        DeclareLaunchArgument('topic_prefix', default_value='/d435i'),
        DeclareLaunchArgument('enable_depth', default_value='false'),
        DeclareLaunchArgument('publish_compressed', default_value='false'),

        Node(
            package='d435i_camera',
            executable='d435i_node',
            name='d435i_camera',
            output='screen',
            parameters=[params, {
                'width': LaunchConfiguration('width'),
                'height': LaunchConfiguration('height'),
                'fps': LaunchConfiguration('fps'),
                'topic_prefix': LaunchConfiguration('topic_prefix'),
                'enable_depth': LaunchConfiguration('enable_depth'),
                'publish_compressed': LaunchConfiguration('publish_compressed'),
            }],
        ),
    ])

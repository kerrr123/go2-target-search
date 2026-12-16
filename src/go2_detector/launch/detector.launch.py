from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# 注意：不要把 config/detector.yaml 塞进 parameters —— 实测 yaml 会盖掉 launch 参数。


def generate_launch_description():
    def p(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    return LaunchDescription([
        DeclareLaunchArgument('image_topic', default_value='/d435i/color/image_raw'),
        DeclareLaunchArgument('compressed', default_value='false'),
        DeclareLaunchArgument('output_topic', default_value='/target/state'),
        DeclareLaunchArgument('backend', default_value='ultralytics'),
        DeclareLaunchArgument('weights', default_value='yolov8s-worldv2.pt'),
        DeclareLaunchArgument('classes', default_value='black cup,white cup'),
        DeclareLaunchArgument('conf', default_value='0.2'),
        DeclareLaunchArgument('conf_min', default_value='0.35'),
        # 续检迟滞回差（默认 0.0 关闭）：已锁定候选的同位同类框可用
        # conf_min-conf_hyst 续检；新候选门槛仍是 conf_min。
        DeclareLaunchArgument('conf_hyst', default_value='0.0'),
        DeclareLaunchArgument('imgsz', default_value='416'),
        DeclareLaunchArgument('stable_frames', default_value='3'),
        DeclareLaunchArgument('iou_min', default_value='0.3'),
        DeclareLaunchArgument('lost_frames', default_value='3'),
        # 丢失确认时间下限（秒，默认 0.0=仅按 lost_frames）；>0 时两者都满足
        # 才清候选（wsl_stack 用 1.0 使 LOST 需约 1s 无命中，不随帧率波动）。
        DeclareLaunchArgument('lost_hold_sec', default_value='0.0'),
        DeclareLaunchArgument('h_min', default_value='0.06'),
        DeclareLaunchArgument('h_max', default_value='0.60'),
        DeclareLaunchArgument('ar_min', default_value='0.2'),
        DeclareLaunchArgument('ar_max', default_value='3.0'),
        DeclareLaunchArgument('focal_py', default_value='605.31'),
        DeclareLaunchArgument('target_height_m', default_value='0.095'),
        DeclareLaunchArgument('distance_max_m', default_value='5.0'),
        DeclareLaunchArgument('infer_period', default_value='0.0'),

        Node(
            package='go2_detector',
            executable='detector_node',
            name='go2_detector',
            output='screen',
            parameters=[{
                'image_topic': p('image_topic', str),
                'compressed': p('compressed', bool),
                'output_topic': p('output_topic', str),
                'backend': p('backend', str),
                'weights': p('weights', str),
                'classes': p('classes', str),
                'conf': p('conf', float),
                'conf_min': p('conf_min', float),
                'conf_hyst': p('conf_hyst', float),
                'imgsz': p('imgsz', int),
                'stable_frames': p('stable_frames', int),
                'iou_min': p('iou_min', float),
                'lost_frames': p('lost_frames', int),
                'lost_hold_sec': p('lost_hold_sec', float),
                'h_min': p('h_min', float),
                'h_max': p('h_max', float),
                'ar_min': p('ar_min', float),
                'ar_max': p('ar_max', float),
                'focal_py': p('focal_py', float),
                'target_height_m': p('target_height_m', float),
                'distance_max_m': p('distance_max_m', float),
                'infer_period': p('infer_period', float),
            }],
        ),
    ])

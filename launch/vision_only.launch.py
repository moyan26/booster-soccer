import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    """Launch only vision nodes for testing and calibration."""

    config_file = LaunchConfiguration('config_file', default=os.path.join(
        get_package_share_directory('booster_vision'),
        '..', '..', '..', 'config', 'robot_params.yaml'))

    declare_config = DeclareLaunchArgument(
        'config_file', default_value=config_file,
        description='Path to config file')

    ball_detector = Node(
        package='booster_vision',
        executable='ball_detector',
        name='ball_detector',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
    )

    field_detector = Node(
        package='booster_vision',
        executable='field_detector',
        name='field_detector',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
    )

    robot_detector = Node(
        package='booster_vision',
        executable='robot_detector',
        name='robot_detector',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
    )

    vision_fusion = Node(
        package='booster_vision',
        executable='vision_fusion',
        name='vision_fusion',
        parameters=[config_file],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        declare_config,
        ball_detector,
        field_detector,
        robot_detector,
        vision_fusion,
    ])

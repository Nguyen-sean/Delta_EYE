import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('delta_eye_bridge'),
                       'config', 'eye_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/delta_eye'),
        Node(
            package='delta_eye_bridge',
            executable='eye_bridge_node',
            name='eye_bridge',
            output='screen',
            parameters=[cfg, {'port': LaunchConfiguration('port')}],
        ),
    ])

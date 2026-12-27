import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('delta_eye_v3'), 'config', 'vor.yaml')
    return LaunchDescription([Node(package='delta_eye_v3', executable='vor_node',
                                   output='screen', parameters=[cfg])])

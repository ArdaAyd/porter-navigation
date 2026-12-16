"""Run the delivery mission against an already running navigation.launch.py."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    navigation_share = Path(get_package_share_directory('porter_navigation'))
    return LaunchDescription([
        Node(
            package='porter_navigation', executable='delivery_mission.py',
            parameters=[str(navigation_share / 'config/stations.yaml')],
            output='screen', emulate_tty=True),
    ])

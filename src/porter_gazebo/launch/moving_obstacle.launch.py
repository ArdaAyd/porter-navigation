"""Add the optional loading-area crossing to an already running depot."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('porter_gazebo'))
    return LaunchDescription([
        Node(
            package='ros_gz_sim', executable='create',
            arguments=['-world', 'depot', '-file', str(gazebo_share / 'models/forklift/model.sdf'),
                       '-name', 'forklift', '-allow_renaming', 'false',
                       '-x', '-1.2', '-y', '-2.0', '-z', '0.37'],
            parameters=[{'use_sim_time': True}], output='screen'),
    ])

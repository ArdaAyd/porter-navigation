"""Add the unmapped pallet to an already running depot."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('porter_gazebo'))
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='2.5', description='Pallet world x in metres'),
        DeclareLaunchArgument('y', default_value='0.0', description='Pallet world y in metres'),
        Node(
            package='ros_gz_sim', executable='create',
            arguments=['-world', 'depot', '-file', str(gazebo_share / 'models/pallet/model.sdf'),
                       '-name', 'pallet', '-allow_renaming', 'false',
                       '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y')],
            parameters=[{'use_sim_time': True}], output='screen'),
    ])

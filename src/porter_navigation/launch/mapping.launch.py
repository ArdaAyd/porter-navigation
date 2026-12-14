"""Mapping mode: simulation, SLAM and RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('porter_gazebo'))
    navigation_share = Path(get_package_share_directory('porter_navigation'))

    simulation = IncludeLaunchDescription(
        str(gazebo_share / 'launch/sim.launch.py'),
        launch_arguments={'gui': LaunchConfiguration('gui')}.items())
    slam = IncludeLaunchDescription(
        str(Path(get_package_share_directory('slam_toolbox')) / 'launch/online_async_launch.py'),
        launch_arguments={
            'slam_params_file': str(navigation_share / 'config/slam_toolbox.yaml'),
            'use_sim_time': 'true',
        }.items())
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', str(navigation_share / 'rviz/mapping.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')), output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        simulation,
        slam,
        rviz,
    ])

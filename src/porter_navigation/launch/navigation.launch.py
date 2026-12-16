"""Navigation mode: simulation, saved map, localization, Nav2 and RViz."""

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
    params = str(navigation_share / 'config/nav2_params.yaml')

    simulation = IncludeLaunchDescription(
        str(gazebo_share / 'launch/sim.launch.py'),
        launch_arguments={'gui': LaunchConfiguration('gui')}.items())
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        parameters=[params, {'yaml_filename': str(navigation_share / 'maps/depot.yaml')}],
        output='screen')
    amcl = Node(
        package='nav2_amcl', executable='amcl', name='amcl',
        parameters=[params], output='screen')
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['map_server', 'amcl']}],
        output='screen')
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', str(navigation_share / 'rviz/navigation.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')), output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        simulation,
        map_server,
        amcl,
        lifecycle_manager,
        rviz,
    ])

"""Navigation mode: simulation, saved map, localization, Nav2 and RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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
    planner_server = Node(
        package='nav2_planner', executable='planner_server', name='planner_server',
        parameters=[params], output='screen')
    controller_server = Node(
        package='nav2_controller', executable='controller_server', name='controller_server',
        parameters=[params], output='screen')
    behavior_server = Node(
        package='nav2_behaviors', executable='behavior_server', name='behavior_server',
        parameters=[params], output='screen')
    bt_navigator = Node(
        package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
        parameters=[params], output='screen')
    wait_for_odometry = ExecuteProcess(
        name='wait_for_odometry',
        cmd=['ros2', 'topic', 'echo', '--once', '/odom', 'nav_msgs/msg/Odometry'],
        output='log')
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['map_server', 'amcl', 'planner_server',
                                    'controller_server', 'behavior_server', 'bt_navigator']}],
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
        planner_server,
        controller_server,
        behavior_server,
        bt_navigator,
        wait_for_odometry,
        # Configuring Nav2 while Gazebo was still loading occasionally lost a lifecycle reply.
        RegisterEventHandler(OnProcessExit(
            target_action=wait_for_odometry, on_exit=[lifecycle_manager])),
        rviz,
    ])

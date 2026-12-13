"""Start Gazebo with the depot world and spawn Porter in it."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent,
                            ExecuteProcess, RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('porter_gazebo'))
    description_share = Path(get_package_share_directory('porter_description'))

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')

    server = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', world],
        condition=IfCondition(gui), output='screen')
    headless_server = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', world],
        condition=UnlessCondition(gui), output='screen')
    client = ExecuteProcess(
        cmd=['gz', 'sim', '-g'],
        condition=IfCondition(gui), output='screen')

    robot_description = ParameterValue(
        Command(['xacro ', str(description_share / 'urdf/porter.urdf.xacro')]), value_type=str)
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-world', 'depot', '-topic', '/robot_description', '-name', 'porter',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.01', '-Y', LaunchConfiguration('yaw')],
        output='screen')
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': str(gazebo_share / 'config/bridge.yaml'),
                     'use_sim_time': True}],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(gazebo_share / 'worlds/depot.sdf'),
                              description='SDF world file to load'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn x in metres'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn y in metres'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw in radians'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(gazebo_share / 'models')),
        server, headless_server, client,
        RegisterEventHandler(OnProcessExit(target_action=server,
                                           on_exit=[EmitEvent(event=Shutdown())])),
        RegisterEventHandler(OnProcessExit(target_action=headless_server,
                                           on_exit=[EmitEvent(event=Shutdown())])),
        state_publisher, spawn, bridge,
    ])

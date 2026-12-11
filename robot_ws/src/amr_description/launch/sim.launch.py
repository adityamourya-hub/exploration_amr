"""Bring up Gazebo Harmonic, spawn the AMR, start robot_state_publisher and the ROS<->GZ bridge.

Used by both amr_exploration (Project 1) and amr_fusion (Project 2); they pass a different
bridge config so that only one node owns the odom -> base_footprint transform.

    ros2 launch amr_description sim.launch.py bridge_config:=<path> world:=<path>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('amr_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = LaunchConfiguration('world')
    bridge_config = LaunchConfiguration('bridge_config')
    headless = LaunchConfiguration('headless')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    declare = [
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(pkg, 'worlds', 'cluttered_warehouse.sdf')),
        DeclareLaunchArgument(
            'bridge_config',
            default_value=os.path.join(pkg, 'config', 'gz_bridge_exploration.yaml')),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = server only (-s), useful on CI or a laptop without GPU'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg, 'urdf', 'amr.urdf.xacro'])]),
        value_type=str)

    # -r: start running immediately. -v 3: warnings + info. -s: server only (no GUI).
    gz_launch = os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r -v 3 ', world], 'on_exit_shutdown': 'true'}.items(),
        condition=UnlessCondition(headless),
    )
    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r -s -v 3 ', world], 'on_exit_shutdown': 'true'}.items(),
        condition=IfCondition(headless),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'amr',
                   '-x', x, '-y', y, '-z', '0.02', '-Y', yaw],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
    )

    return LaunchDescription(declare + [gz, gz_headless, rsp, spawn, bridge])

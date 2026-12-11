"""Project 1: fully autonomous frontier exploration and mapping.

    ros2 launch amr_exploration exploration.launch.py            # GUI + RViz
    ros2 launch amr_exploration exploration.launch.py headless:=true rviz:=false
    ros2 launch amr_exploration exploration.launch.py explore:=false   # Nav2 only, click goals

Startup order (and why):
  t=0   Gazebo + robot + bridge + robot_state_publisher
  t=0   slam_toolbox         (needs /scan and odom->base_footprint; publishes map->odom and /map)
  t=0   Nav2 servers         (lifecycle manager waits for TF map->base_footprint before activating)
  t=15  explore_lite         (delayed: needs a first /map and an ACTIVE Nav2 action server,
                              otherwise its first goal is rejected)
  t=0   exploration_monitor  (declares completion, stops explore_lite, saves the map)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('amr_exploration')
    desc_pkg = get_package_share_directory('amr_description')
    slam_pkg = get_package_share_directory('slam_toolbox')

    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    slam_params = os.path.join(pkg, 'config', 'slam_toolbox.yaml')
    explore_params = os.path.join(pkg, 'config', 'explore.yaml')
    rviz_config = os.path.join(pkg, 'rviz', 'exploration.rviz')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    map_dir = LaunchConfiguration('map_dir')
    sim_time = {'use_sim_time': True}

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'bridge_config': os.path.join(desc_pkg, 'config', 'gz_bridge_exploration.yaml'),
            'headless': headless,
        }.items(),
    )

    # Include the upstream launch file: in Jazzy slam_toolbox is a lifecycle node and this
    # launch file handles configure/activate for us.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': slam_params, 'use_sim_time': 'true'}.items(),
    )

    # ---- Nav2: only the servers exploration needs ----
    # cmd_vel chain:  controller -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel -> Gazebo
    nav2_nodes = [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[nav2_params, sim_time], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[nav2_params, sim_time]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[nav2_params, sim_time]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[nav2_params, sim_time]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[nav2_params, sim_time],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[nav2_params, sim_time]),
    ]

    explore = TimerAction(period=15.0, condition=IfCondition(LaunchConfiguration('explore')), actions=[
        Node(package='explore_lite', executable='explore', name='explore_node',
             output='screen', parameters=[explore_params, sim_time]),
    ])

    monitor = Node(
        package='amr_exploration', executable='exploration_monitor', output='screen',
        parameters=[sim_time, {
            'output_dir': map_dir,
            'map_name': 'warehouse',
            'min_frontier_size_m': 0.5,   # keep equal to explore.yaml min_frontier_size
            'warmup_s': 30.0,
            'stall_timeout_s': 90.0,
            'min_area_gain_m2': 0.5,
        }],
    )

    rviz_node = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
                     parameters=[sim_time], condition=IfCondition(rviz), output='log')

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('explore', default_value='true',
                              description='false = SLAM + Nav2 only; send goals by hand from RViz'),
        DeclareLaunchArgument('map_dir', default_value=os.path.expanduser('~/maps')),
        sim, slam, *nav2_nodes, explore, monitor, rviz_node,
    ])

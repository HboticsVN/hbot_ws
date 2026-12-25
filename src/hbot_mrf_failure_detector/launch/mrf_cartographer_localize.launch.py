#!/usr/bin/env python3
"""Cartographer Pure Localization + MRF-FCLV Failure Detector launch.

Works for:
  - Gazebo simulation (start_sim:=true use_sim_time:=true)
  - Real robot (start_sim:=false use_sim_time:=false)
  - Recorded rosbag replay (start_sim:=false use_sim_time:=true, optional synthesize_tf:=true)

CRITICAL: uses cartographer_pbstream_map_publisher to serve the FROZEN static map on /map
(instead of cartographer_occupancy_grid_node, which would paint dynamic clutter into /map).
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_mrf = get_package_share_directory('hbot_mrf_failure_detector')
    config_dir = os.path.join(pkg_mrf, 'config')
    default_mrf_params = os.path.join(config_dir, 'mrf_detector_params.yaml')
    default_rviz = os.path.join(pkg_mrf, 'rviz', 'mrf_monitor.rviz')

    try:
        pkg_sim = get_package_share_directory('hbot_simulation')
        default_world = os.path.join(pkg_sim, 'worlds', 'hbot_house.world')
        has_sim = True
    except PackageNotFoundError:
        pkg_sim = ''
        default_world = ''
        has_sim = False

    pbstream = LaunchConfiguration('pbstream')
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_sim = LaunchConfiguration('start_sim')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')
    synthesize_tf = LaunchConfiguration('synthesize_tf')
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_yaw = LaunchConfiguration('laser_yaw')
    run_rviz = LaunchConfiguration('run_rviz')
    mrf_params_file = LaunchConfiguration('mrf_params_file')
    resolution = LaunchConfiguration('resolution')

    actions = [
        DeclareLaunchArgument(
            'pbstream', description='Full path to saved Cartographer .pbstream map file'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='True for Gazebo simulation or rosbag --clock replay'),
        DeclareLaunchArgument(
            'start_sim', default_value='false',
            description='If true, launch Gazebo Sim 8 hbot_house.launch.py'),
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('x_pose', default_value='-1.0'),
        DeclareLaunchArgument('y_pose', default_value='-4.5'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0'),
        DeclareLaunchArgument(
            'synthesize_tf', default_value='false',
            description='Enable for legacy bags that lack /tf and /tf_static'),
        DeclareLaunchArgument('laser_x', default_value='0.0425'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.1368'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0'),
        DeclareLaunchArgument('run_rviz', default_value='true'),
        DeclareLaunchArgument('mrf_params_file', default_value=default_mrf_params),
        DeclareLaunchArgument('resolution', default_value='0.05'),
    ]

    if has_sim:
        actions.append(
            GroupAction(
                condition=IfCondition(start_sim),
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_sim, 'launch', 'hbot_house.launch.py')),
                        launch_arguments={
                            'world': world,
                            'headless': headless,
                            'use_sim_time': 'true',
                            'x_pose': x_pose,
                            'y_pose': y_pose,
                            'yaw_pose': yaw_pose,
                        }.items(),
                    ),
                ],
            )
        )

    actions.extend([
        GroupAction(
            condition=IfCondition(synthesize_tf),
            actions=[
                Node(
                    package='hbot_mrf_failure_detector',
                    executable='odom_to_tf_bridge.py',
                    name='odom_to_tf_bridge',
                    parameters=[{'use_sim_time': use_sim_time}],
                    output='screen',
                ),
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='static_base_footprint_to_base_link',
                    arguments=['--x', '0', '--y', '0', '--z', '0',
                               '--roll', '0', '--pitch', '0', '--yaw', '0',
                               '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'],
                    parameters=[{'use_sim_time': use_sim_time}],
                ),
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='static_base_link_to_laser',
                    arguments=['--x', laser_x, '--y', laser_y, '--z', laser_z,
                               '--roll', '0', '--pitch', '0', '--yaw', laser_yaw,
                               '--frame-id', 'base_link', '--child-frame-id', 'laser'],
                    parameters=[{'use_sim_time': use_sim_time}],
                ),
            ],
        ),

        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-configuration_directory', config_dir,
                '-configuration_basename', 'carto_localize.lua',
                '-load_state_filename', pbstream,
                '-load_frozen_state', 'true',
            ],
        ),

        Node(
            package='cartographer_ros',
            executable='cartographer_pbstream_map_publisher',
            name='cartographer_pbstream_map_publisher',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-pbstream_filename', pbstream,
                '-resolution', resolution,
                '-map_frame_id', 'map',
                '-map_topic', '/map',
            ],
        ),

        Node(
            package='hbot_mrf_failure_detector',
            executable='mrf_failure_detector_node',
            name='mrf_failure_detector_node',
            output='screen',
            parameters=[mrf_params_file, {'use_sim_time': use_sim_time}],
        ),

        Node(
            condition=IfCondition(run_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2_mrf',
            arguments=['-d', default_rviz],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ])

    return LaunchDescription(actions)

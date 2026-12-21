#!/usr/bin/env python3
"""Offline real-robot rosbag replay evaluation against a previously saved map."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_mrf = get_package_share_directory('hbot_mrf_failure_detector')

    default_mrf_params = os.path.join(pkg_mrf, 'config', 'mrf_detector_params.yaml')
    default_amcl_params = os.path.join(pkg_mrf, 'config', 'amcl_phase3_params.yaml')
    default_rviz = os.path.join(pkg_mrf, 'rviz', 'mrf_monitor.rviz')

    map_yaml = LaunchConfiguration('map')
    run_rviz = LaunchConfiguration('run_rviz')
    synthesize_tf = LaunchConfiguration('synthesize_tf')
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_yaw = LaunchConfiguration('laser_yaw')
    mrf_params_file = LaunchConfiguration('mrf_params_file')
    amcl_params_file = LaunchConfiguration('amcl_params_file')

    synth_tf_group = GroupAction(
        condition=IfCondition(synthesize_tf),
        actions=[
            Node(
                package='hbot_mrf_failure_detector',
                executable='odom_to_tf_bridge.py',
                name='odom_to_tf_bridge',
                parameters=[{'use_sim_time': True}],
                output='screen',
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='static_base_footprint_to_base_link',
                arguments=['--x', '0', '--y', '0', '--z', '0',
                           '--roll', '0', '--pitch', '0', '--yaw', '0',
                           '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'],
                parameters=[{'use_sim_time': True}],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='static_base_link_to_laser',
                arguments=['--x', laser_x, '--y', laser_y, '--z', laser_z,
                           '--roll', '0', '--pitch', '0', '--yaw', laser_yaw,
                           '--frame-id', 'base_link', '--child-frame-id', 'laser'],
                parameters=[{'use_sim_time': True}],
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', description='Full path to saved map YAML'),
        DeclareLaunchArgument('run_rviz', default_value='true'),
        DeclareLaunchArgument(
            'synthesize_tf', default_value='false',
            description='Enable for legacy bags that recorded /odom + /scan without /tf or /tf_static'),
        DeclareLaunchArgument('laser_x', default_value='0.0425'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.1368'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0'),
        DeclareLaunchArgument('mrf_params_file', default_value=default_mrf_params),
        DeclareLaunchArgument('amcl_params_file', default_value=default_amcl_params),

        synth_tf_group,

        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'use_sim_time': True, 'yaml_filename': map_yaml}],
        ),

        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[amcl_params_file, {'use_sim_time': True}],
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': ['map_server', 'amcl'],
            }],
        ),

        Node(
            package='hbot_mrf_failure_detector',
            executable='mrf_failure_detector_node',
            name='mrf_failure_detector_node',
            output='screen',
            parameters=[mrf_params_file, {'use_sim_time': True}],
        ),

        Node(
            condition=IfCondition(run_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2_mrf',
            arguments=['-d', default_rviz],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])

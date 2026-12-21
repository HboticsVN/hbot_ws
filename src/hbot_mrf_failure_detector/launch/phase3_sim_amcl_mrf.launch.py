#!/usr/bin/env python3
"""One-command Phase 3 simulation launch: Gazebo Sim 8 + map_server + nav2_amcl + MRF-FCLV + optional RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_mrf = get_package_share_directory('hbot_mrf_failure_detector')
    pkg_sim = get_package_share_directory('hbot_simulation')

    default_world = os.path.join(pkg_sim, 'worlds', 'hbot_house.world')
    default_map = os.path.join(pkg_mrf, 'maps', 'hbot_house_gt_map.yaml')
    default_mrf_params = os.path.join(pkg_mrf, 'config', 'mrf_detector_params.yaml')
    default_amcl_params = os.path.join(pkg_mrf, 'config', 'amcl_phase3_params.yaml')
    default_rviz = os.path.join(pkg_mrf, 'rviz', 'mrf_monitor.rviz')

    world = LaunchConfiguration('world')
    map_yaml = LaunchConfiguration('map')
    headless = LaunchConfiguration('headless')
    run_rviz = LaunchConfiguration('run_rviz')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')
    mrf_params_file = LaunchConfiguration('mrf_params_file')
    amcl_params_file = LaunchConfiguration('amcl_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Full path to Gazebo SDF world file'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Full path to map YAML for map_server/AMCL'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server headless (no GUI)'),
        DeclareLaunchArgument('run_rviz', default_value='true',
                              description='Launch RViz2 with MRF-FCLV monitor config'),
        DeclareLaunchArgument('x_pose', default_value='-1.0', description='Spawn X (m)'),
        DeclareLaunchArgument('y_pose', default_value='-4.5', description='Spawn Y (m)'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0', description='Spawn yaw (rad)'),
        DeclareLaunchArgument('mrf_params_file', default_value=default_mrf_params,
                              description='MRF-FCLV + temporal filter parameter YAML'),
        DeclareLaunchArgument('amcl_params_file', default_value=default_amcl_params,
                              description='AMCL parameter YAML'),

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

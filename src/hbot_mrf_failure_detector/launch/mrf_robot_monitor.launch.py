#!/usr/bin/env python3
"""Real-robot MRF-FCLV monitor launch (attaches to existing localization OR loads a saved map)."""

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

    start_localization = LaunchConfiguration('start_localization')
    map_yaml = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    run_rviz = LaunchConfiguration('run_rviz')
    mrf_params_file = LaunchConfiguration('mrf_params_file')
    amcl_params_file = LaunchConfiguration('amcl_params_file')

    localization_group = GroupAction(
        condition=IfCondition(start_localization),
        actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time, 'yaml_filename': map_yaml}],
            ),
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[amcl_params_file, {'use_sim_time': use_sim_time}],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'node_names': ['map_server', 'amcl'],
                }],
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_localization', default_value='false',
            description='If true, also start nav2 map_server + AMCL using the provided map YAML'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Full path to saved map YAML (required when start_localization:=true)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock if replaying a bag; keep false on live robot'),
        DeclareLaunchArgument(
            'run_rviz', default_value='false',
            description='Launch RViz2 (set true on laptop, false on headless Pi)'),
        DeclareLaunchArgument('mrf_params_file', default_value=default_mrf_params),
        DeclareLaunchArgument('amcl_params_file', default_value=default_amcl_params),

        localization_group,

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

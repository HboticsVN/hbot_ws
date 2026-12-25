import json
import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


NOISE_PROFILES = {
    'none': {
        'passthrough_clean': True,
        'scale_vx': 1.0,
        'scale_wz': 1.0,
        'alpha_v': 0.0,
        'sigma_v0': 0.0,
        'alpha_w': 0.0,
        'sigma_w0': 0.0,
        'slip_windows_json': '[]',
    },
    # S1: Moderate calibration bias + velocity-proportional Gaussian noise (no slip bursts)
    's1_moderate': {
        'passthrough_clean': False,
        'scale_vx': 1.04,
        'scale_wz': 0.95,
        'alpha_v': 0.06,
        'sigma_v0': 0.005,
        'alpha_w': 0.08,
        'sigma_w0': 0.01,
        'slip_windows_json': '[]',
    },
    # S2 (time-based): Moderate noise + 3 intermittent wheel-slip bursts
    's2_slip': {
        'passthrough_clean': False,
        'scale_vx': 1.04,
        'scale_wz': 0.95,
        'alpha_v': 0.06,
        'sigma_v0': 0.005,
        'alpha_w': 0.08,
        'sigma_w0': 0.01,
        'slip_windows_json': json.dumps([
            [15.0, 18.0, 1.60,  0.00],  # longitudinal wheel spin on straight
            [35.0, 38.0, 0.50,  0.25],  # slip + yaw perturbation on corner
            [60.0, 63.0, 1.55, -0.22],  # second slip burst
        ]),
        'slip_zones_json': '[]',
    },
    # S2 (spatial): Matches the 3 visual amber Slip Zones in icisn_benchmark.world
    's2_spatial_slip': {
        'passthrough_clean': False,
        'scale_vx': 1.04,
        'scale_wz': 0.95,
        'alpha_v': 0.06,
        'sigma_v0': 0.005,
        'alpha_w': 0.08,
        'sigma_w0': 0.01,
        'slip_windows_json': '[]',
        'slip_zones_json': json.dumps([
            [ 4.5,  8.0, -1.9,  0.1, 1.65,  0.00],  # Slip Zone 1: corridor entry wheel spin
            [17.7, 19.9, -1.9,  1.5, 0.55,  0.22],  # Slip Zone 2: east 90-deg corner slip + yaw kick
            [ 9.0, 12.5,  5.7,  8.2, 0.50, -0.15],  # Slip Zone 3: wide hall wheel drag + yaw drift
        ]),
    },
    # S2-v3 (decoupled 2x2 factorial): separates pure Corridor degeneracy (t=17-61s) from
    # non-degenerate longitudinal wheel spin (SZ2 in Zone C northbound, rho=0.29-0.76) while
    # retaining non-degenerate corner slip (SZ1) and co-occurring slip+degeneracy (SZ3).
    's2_spatial_slip_v3': {
        'passthrough_clean': False,
        'scale_vx': 1.04,
        'scale_wz': 0.95,
        'alpha_v': 0.06,
        'sigma_v0': 0.005,
        'alpha_w': 0.08,
        'sigma_w0': 0.01,
        'slip_windows_json': '[]',
        'slip_zones_json': json.dumps([
            [17.7, 19.9, -1.9,  1.5, 0.55,  0.22],  # SZ1: east 90-deg corner slip + yaw kick (rho > 0.22)
            [17.7, 19.9,  2.8,  6.3, 1.65,  0.00],  # SZ2: Zone C northbound pure wheel spin 1.65x (rho > 0.29)
            [ 9.0, 12.5,  5.7,  8.2, 0.50, -0.15],  # SZ3: wide hall co-occurring drag + degeneracy (rho < 0.22)
        ]),
    },
}


def launch_setup(context, *args, **kwargs):
    pkg_fusion = get_package_share_directory('hbot_odometry_fusion')
    pkg_bringup = get_package_share_directory('hbot_bringup')
    pkg_desc = get_package_share_directory('hbot_description')

    mode = LaunchConfiguration('mode').perform(context).lower()
    noise_profile = LaunchConfiguration('noise_profile').perform(context).lower()
    laser_matcher = LaunchConfiguration('laser_matcher').perform(context).lower()
    seed = int(LaunchConfiguration('seed').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    real_robot = LaunchConfiguration('real_robot').perform(context).lower() in ('true', '1')
    run_cartographer = LaunchConfiguration('run_cartographer').perform(context).lower() in ('true', '1')
    wheel_input_topic = LaunchConfiguration('wheel_input_topic').perform(context)
    output_dir = LaunchConfiguration('output_dir').perform(context)

    if mode not in ('c0_clean', 'c1_wheel', 'c2_wheel_imu', 'c3_wheel_laser', 'c4_full', 'c5_adaptive', 'c_laser_only'):
        raise RuntimeError(f'Unsupported mode: {mode}')
    if noise_profile not in NOISE_PROFILES:
        raise RuntimeError(f'Unsupported noise_profile: {noise_profile}')
    if laser_matcher not in ('scan_matcher', 'rf2o'):
        raise RuntimeError(f'Unsupported laser_matcher: {laser_matcher}')

    actions = []

    # 0. Static robot frames (base_footprint -> base_link -> laser, imu_link)
    #    Guarantees /tf_static is always latched during rosbag2 replay.
    #    Note: hbot.urdf sets imu_joint roll=pi for real Rosmaster Z-down IMU;
    #    canonical simulation bags (icisn_sim_loop) were recorded with Z-up IMU (rpy=0 0 0).
    urdf_path = os.path.join(pkg_desc, 'urdf', 'hbot.urdf')
    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()
    if not real_robot:
        robot_desc = re.sub(
            r'(<joint name="imu_joint"[^>]*>.*?<origin[^>]*?)rpy="[^"]*"',
            r'\1rpy="0.0 0.0 0.0"',
            robot_desc,
            count=1,
            flags=re.S,
        )
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'robot_description': robot_desc}],
    ))

    use_ekf = mode in ('c2_wheel_imu', 'c3_wheel_laser', 'c4_full', 'c5_adaptive')
    use_laser = mode in ('c3_wheel_laser', 'c4_full', 'c5_adaptive', 'c_laser_only')
    use_adaptive_gate = (mode == 'c5_adaptive')
    laser_only = (mode == 'c_laser_only')

    # 1. Wheel odometry preprocessing / noise injection
    if not laser_only:
        if not real_robot:
            prof = dict(NOISE_PROFILES['none'] if mode == 'c0_clean' else NOISE_PROFILES[noise_profile])
            injector_params = {
                'use_sim_time': use_sim_time,
                'input_topic': wheel_input_topic,
                'output_topic': '/odom_wheel_input' if use_ekf else '/odom',
                'publish_tf': not use_ekf,
                'seed': seed,
                **prof,
            }
            actions.append(Node(
                package='hbot_odometry_fusion',
                executable='odom_noise_injector',
                name='odom_noise_injector',
                output='screen',
                parameters=[injector_params],
            ))
        else:
            # On real-robot rosbag replay: sanitize IMU (-1 -> valid cov) & wheel twist cov
            if use_ekf:
                actions.append(Node(
                    package='hbot_odometry_fusion',
                    executable='real_sensor_sanitizer',
                    name='real_sensor_sanitizer',
                    output='screen',
                    parameters=[{
                        'use_sim_time': use_sim_time,
                        'imu_in_topic': '/imu_raw',
                        'imu_out_topic': '/imu',
                        'odom_in_topic': wheel_input_topic,
                        'odom_out_topic': '/odom_wheel_input',
                    }],
                ))
            else:
                # For C1 (wheel-only): integrate clean raw wheel velocity -> /odom + TF from (0,0,0)
                actions.append(Node(
                    package='hbot_odometry_fusion',
                    executable='odom_noise_injector',
                    name='odom_wheel_relay',
                    output='screen',
                    parameters=[{
                        'use_sim_time': use_sim_time,
                        'input_topic': wheel_input_topic,
                        'output_topic': '/odom',
                        'publish_tf': True,
                        'passthrough_clean': True,
                    }],
                ))

    # 2. 2D Laser Scan Matcher (PL-ICP / CSM default, or RF2O fallback) for C3, C4, C5, and c_laser_only
    laser_raw_topic = '/odom' if laser_only else ('/odom_laser_raw' if use_adaptive_gate else '/odom_laser')
    if use_laser:
        if laser_matcher == 'scan_matcher':
            actions.append(Node(
                package='ros2_laser_scan_matcher',
                executable='laser_scan_matcher',
                name='laser_scan_matcher',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'base_frame': 'base_footprint',
                    'odom_frame': 'odom',
                    'map_frame': 'map',
                    'laser_frame': 'laser',
                    'publish_odom': laser_raw_topic,
                    'publish_tf': laser_only,
                    'use_point_to_line_distance': 1,
                    'max_iterations': 20,
                    'max_correspondence_dist': 0.35,
                    'max_angular_correction_deg': 45.0,
                    'max_linear_correction': 0.5,
                    'kf_dist_linear': 0.08,
                    'kf_dist_angular': 0.12,
                    'kf_max_age_sec': 0.5 if use_adaptive_gate else 0.0,
                    'sigma': 0.01,
                    'outliers_maxPerc': 0.90,
                    'pose_cov_xy': 0.01,
                    'pose_cov_yaw': 0.02,
                    'twist_cov_xy': 0.02,
                    'twist_cov_yaw': 0.04,
                }],
            ))
        else:
            actions.append(Node(
                package='rf2o_laser_odometry',
                executable='rf2o_laser_odometry_node',
                name='rf2o_laser_odometry',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'laser_scan_topic': '/scan',
                    'odom_topic': laser_raw_topic,
                    'base_frame_id': 'base_footprint',
                    'odom_frame_id': 'odom',
                    'publish_tf': laser_only,
                    'init_pose_from_topic': '',
                    'freq': 20.0,
                    'pose_cov_xy': 0.01,
                    'pose_cov_yaw': 0.02,
                    'twist_cov_xy': 0.02,
                    'twist_cov_yaw': 0.04,
                }],
            ))

    # 2b. Degeneracy-Aware Adaptive Covariance Gate (for C5)
    if use_adaptive_gate:
        actions.append(Node(
            package='hbot_odometry_fusion',
            executable='degeneracy_adaptive_gate',
            name='degeneracy_adaptive_gate',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'scan_topic': '/scan',
                'input_odom_topic': '/odom_laser_raw',
                'output_odom_topic': '/odom_laser',
                'rho_threshold': 0.22,
                'inflation_power': 4.0,
                'max_inflation': 1.0e4,
                'nominal_twist_var_xy': 0.004,
                'nominal_twist_var_yaw': 0.015,
            }],
        ))

    # 3. EKF node (robot_localization) for C2, C3, C4, C5
    if use_ekf:
        ekf_yaml_map = {
            'c2_wheel_imu': 'ekf_c2_wheel_imu.yaml',
            'c3_wheel_laser': 'ekf_c3_wheel_laser.yaml',
            'c4_full': 'ekf_c4_full.yaml',
            'c5_adaptive': 'ekf_c5_adaptive.yaml',
        }
        ekf_config = os.path.join(pkg_fusion, 'config', ekf_yaml_map[mode])
        ekf_remaps = [('odometry/filtered', '/odom')]
        actions.append(Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config, {'use_sim_time': use_sim_time}],
            remappings=ekf_remaps,
        ))

    # 4. Cartographer 2D SLAM
    if run_cartographer:
        carto_cfg_dir = os.path.join(pkg_bringup, 'config')
        actions.append(Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-configuration_directory', carto_cfg_dir,
                '-configuration_basename', 'carto_mapping.lua',
            ],
        ))
        actions.append(Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
        ))

    # 5. Trajectory Logger (TUM format)
    actions.append(Node(
        package='hbot_odometry_fusion',
        executable='trajectory_logger',
        name='trajectory_logger',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'output_dir': output_dir,
        }],
    ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='c4_full',
                              description='Experiment case: c0_clean, c1_wheel, c2_wheel_imu, c3_wheel_laser, c4_full'),
        DeclareLaunchArgument('noise_profile', default_value='s2_slip',
                              description='Simulation noise profile: none, s1_moderate, s2_slip'),
        DeclareLaunchArgument('laser_matcher', default_value='scan_matcher',
                              description='2D laser odometry backend: scan_matcher (PL-ICP/CSM) or rf2o'),
        DeclareLaunchArgument('seed', default_value='42',
                              description='Random seed for odom_noise_injector'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('real_robot', default_value='false',
                              description='Set true when replaying real HBOT rosbags'),
        DeclareLaunchArgument('run_cartographer', default_value='true'),
        DeclareLaunchArgument('wheel_input_topic', default_value='/ground_truth/odom',
                              description='Clean wheel velocity source (sim: /ground_truth/odom; real: /odom_wheel)'),
        DeclareLaunchArgument('output_dir', default_value='/tmp/hbot_fusion_eval'),
        OpaqueFunction(function=launch_setup),
    ])

from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'hbot_odometry_fusion'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='huy',
    maintainer_email='huyhust13@gmail.com',
    description='Multi-source odometry fusion experiment pipeline for HBOT.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'odom_noise_injector = hbot_odometry_fusion.odom_noise_injector:main',
            'trajectory_logger = hbot_odometry_fusion.trajectory_logger:main',
            'evaluate_fusion = hbot_odometry_fusion.evaluate_fusion:main',
            'waypoint_driver = hbot_odometry_fusion.waypoint_driver:main',
            'plot_benchmark = hbot_odometry_fusion.plot_benchmark:main',
            'degeneracy_adaptive_gate = hbot_odometry_fusion.degeneracy_adaptive_gate:main',
            'aggregate_seeds = hbot_odometry_fusion.aggregate_seeds:main',
            'real_sensor_sanitizer = hbot_odometry_fusion.real_sensor_sanitizer:main',
        ],
    },
)

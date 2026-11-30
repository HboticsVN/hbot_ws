#!/usr/bin/env python3
"""Sanitizes real-robot rosbag2 sensor streams for 2D EKF fusion replay.

Handles two hardware driver quirks observed in recorded HBOT rosbags without
altering the physical sensor measurements or requiring re-recording:
  1. IMU covariance repair: replaces invalid -1.0 / zero diagonal entries on
     /imu_raw -> /imu with physically calibrated positive covariances so
     robot_localization EKF fuses angular_velocity.z properly (while frame
     orientation is handled cleanly by URDF imu_joint TF).
  2. Wheel odometry covariance normalization & topic bridging: relays raw wheel
     odometry (/odom_wheel_raw -> /odom_wheel_input) with realistic twist
     covariances (cov_vx=0.02, cov_vyaw=0.04) so EKF properly balances wheel
     encoders against IMU and adaptive PL-ICP laser odometry.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class RealSensorSanitizer(Node):
    def __init__(self):
        super().__init__('real_sensor_sanitizer')

        self.declare_parameter('imu_in_topic', '/imu_raw')
        self.declare_parameter('imu_out_topic', '/imu')
        self.declare_parameter('odom_in_topic', '/odom_wheel_raw')
        self.declare_parameter('odom_out_topic', '/odom_wheel_input')

        # Measured stationary gyro std ≈ 0.0055 rad/s (var ≈ 3e-5) -> 1e-4 conservative
        self.declare_parameter('imu_ori_var', 0.01)
        self.declare_parameter('imu_gyro_var', 1.0e-4)
        self.declare_parameter('imu_accel_var', 0.04)

        # Realistic differential-drive wheel twist covariances (matching sim EKF tuning)
        self.declare_parameter('wheel_cov_x', 0.05)
        self.declare_parameter('wheel_cov_y', 0.05)
        self.declare_parameter('wheel_cov_yaw', 0.05)
        self.declare_parameter('wheel_cov_vx', 0.02)
        self.declare_parameter('wheel_cov_vy', 0.001)
        self.declare_parameter('wheel_cov_vyaw', 0.04)

        self.imu_ori_var = float(self.get_parameter('imu_ori_var').value)
        self.imu_gyro_var = float(self.get_parameter('imu_gyro_var').value)
        self.imu_accel_var = float(self.get_parameter('imu_accel_var').value)

        self.wheel_cov_x = float(self.get_parameter('wheel_cov_x').value)
        self.wheel_cov_y = float(self.get_parameter('wheel_cov_y').value)
        self.wheel_cov_yaw = float(self.get_parameter('wheel_cov_yaw').value)
        self.wheel_cov_vx = float(self.get_parameter('wheel_cov_vx').value)
        self.wheel_cov_vy = float(self.get_parameter('wheel_cov_vy').value)
        self.wheel_cov_vyaw = float(self.get_parameter('wheel_cov_vyaw').value)

        imu_in = self.get_parameter('imu_in_topic').value
        imu_out = self.get_parameter('imu_out_topic').value
        odom_in = self.get_parameter('odom_in_topic').value
        odom_out = self.get_parameter('odom_out_topic').value

        self.pub_imu = self.create_publisher(Imu, imu_out, 50)
        self.pub_odom = self.create_publisher(Odometry, odom_out, 50)

        self.create_subscription(Imu, imu_in, self._cb_imu, 50)
        self.create_subscription(Odometry, odom_in, self._cb_odom, 50)

        self.get_logger().info(
            f'RealSensorSanitizer active: IMU {imu_in} -> {imu_out} (gyro_var={self.imu_gyro_var}), '
            f'Odom {odom_in} -> {odom_out} (cov_vx={self.wheel_cov_vx}, cov_vyaw={self.wheel_cov_vyaw})'
        )

    def _cb_imu(self, msg: Imu):
        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.angular_velocity = msg.angular_velocity
        out.linear_acceleration = msg.linear_acceleration

        if msg.orientation_covariance[0] <= 0.0:
            v = self.imu_ori_var
            out.orientation_covariance = [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v]
        else:
            out.orientation_covariance = list(msg.orientation_covariance)

        if msg.angular_velocity_covariance[0] <= 0.0:
            v = self.imu_gyro_var
            out.angular_velocity_covariance = [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v]
        else:
            out.angular_velocity_covariance = list(msg.angular_velocity_covariance)

        if msg.linear_acceleration_covariance[0] <= 0.0:
            v = self.imu_accel_var
            out.linear_acceleration_covariance = [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v]
        else:
            out.linear_acceleration_covariance = list(msg.linear_acceleration_covariance)

        self.pub_imu.publish(out)

    def _cb_odom(self, msg: Odometry):
        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose = msg.pose.pose
        out.twist.twist = msg.twist.twist

        pcov = [0.0] * 36
        pcov[0] = self.wheel_cov_x
        pcov[7] = self.wheel_cov_y
        pcov[14] = 1e6
        pcov[21] = 1e6
        pcov[28] = 1e6
        pcov[35] = self.wheel_cov_yaw
        out.pose.covariance = pcov

        tcov = [0.0] * 36
        tcov[0] = self.wheel_cov_vx
        tcov[7] = self.wheel_cov_vy
        tcov[14] = 1e6
        tcov[21] = 1e6
        tcov[28] = 1e6
        tcov[35] = self.wheel_cov_vyaw
        out.twist.covariance = tcov

        self.pub_odom.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = RealSensorSanitizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

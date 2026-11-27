#!/usr/bin/env python3
"""Physical wheel-odometry noise & slip-burst injector for controlled fusion experiments.

Subscribes to a clean wheel-odometry stream (e.g. /odom_wheel_clean), perturbs the
linear and angular velocities using a 3-component physical error model:
  1. Systematic calibration bias (scale_vx, scale_wz)
  2. Velocity-proportional Gaussian noise (Thrun-style alpha_v, alpha_w + floor)
  3. Intermittent wheel-slip burst windows (longitudinal slip factor + yaw-rate bias)
and integrates the perturbed velocities via RK2 (midpoint integration) to produce
a realistic drifting nav_msgs/Odometry stream (and optional odom -> base_footprint TF).
"""

import json
import math
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


def quat_from_yaw(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class OdomNoiseInjector(Node):
    def __init__(self):
        super().__init__('odom_noise_injector')

        self.declare_parameter('input_topic', '/odom_wheel_clean')
        self.declare_parameter('output_topic', '/odom_wheel_noisy')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('seed', 42)
        self.declare_parameter('passthrough_clean', False)

        # Systematic bias
        self.declare_parameter('scale_vx', 1.03)
        self.declare_parameter('scale_wz', 0.96)

        # Velocity-proportional stochastic noise
        self.declare_parameter('alpha_v', 0.05)
        self.declare_parameter('sigma_v0', 0.005)
        self.declare_parameter('alpha_w', 0.08)
        self.declare_parameter('sigma_w0', 0.01)
        self.declare_parameter('motion_eps', 1e-3)

        # Slip windows as JSON list of [t_start_s, t_end_s, vx_slip_scale, wz_slip_bias]
        # where t is elapsed sim seconds since first received odometry message.
        self.declare_parameter('slip_windows_json', '[]')
        # Spatial slip zones as JSON list of [x_min, x_max, y_min, y_max, vx_slip_scale, wz_slip_bias]
        # evaluated against the input (ground-truth) world position (x, y).
        self.declare_parameter('slip_zones_json', '[]')

        # Reported twist/pose covariance diagonals
        self.declare_parameter('cov_x', 0.05)
        self.declare_parameter('cov_y', 0.05)
        self.declare_parameter('cov_yaw', 0.05)
        self.declare_parameter('cov_vx', 0.02)
        self.declare_parameter('cov_vy', 0.001)
        self.declare_parameter('cov_vyaw', 0.04)

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.seed = int(self.get_parameter('seed').value)
        self.passthrough_clean = bool(self.get_parameter('passthrough_clean').value)

        self.scale_vx = float(self.get_parameter('scale_vx').value)
        self.scale_wz = float(self.get_parameter('scale_wz').value)
        self.alpha_v = float(self.get_parameter('alpha_v').value)
        self.sigma_v0 = float(self.get_parameter('sigma_v0').value)
        self.alpha_w = float(self.get_parameter('alpha_w').value)
        self.sigma_w0 = float(self.get_parameter('sigma_w0').value)
        self.motion_eps = float(self.get_parameter('motion_eps').value)

        raw_windows = self.get_parameter('slip_windows_json').value
        self.slip_windows = json.loads(raw_windows) if raw_windows else []
        raw_zones = self.get_parameter('slip_zones_json').value
        self.slip_zones = json.loads(raw_zones) if raw_zones else []

        self.cov_x = float(self.get_parameter('cov_x').value)
        self.cov_y = float(self.get_parameter('cov_y').value)
        self.cov_yaw = float(self.get_parameter('cov_yaw').value)
        self.cov_vx = float(self.get_parameter('cov_vx').value)
        self.cov_vy = float(self.get_parameter('cov_vy').value)
        self.cov_vyaw = float(self.get_parameter('cov_vyaw').value)

        self.rng = np.random.default_rng(self.seed)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.t0 = None
        self.last_t = None

        self.pub = self.create_publisher(Odometry, self.output_topic, 20)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.sub = self.create_subscription(Odometry, self.input_topic, self.odom_cb, 20)

        self.get_logger().info(
            f'OdomNoiseInjector started: {self.input_topic} -> {self.output_topic} '
            f'(seed={self.seed}, passthrough={self.passthrough_clean}, '
            f'scale_vx={self.scale_vx}, scale_wz={self.scale_wz}, '
            f'slip_windows={len(self.slip_windows)}, slip_zones={len(self.slip_zones)}, '
            f'publish_tf={self.publish_tf})'
        )

    def _stamp_sec(self, stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _apply_noise(self, vx: float, wz: float, t_rel: float, gt_x: float, gt_y: float):
        if self.passthrough_clean:
            return vx, wz

        moving = (abs(vx) > self.motion_eps) or (abs(wz) > self.motion_eps)
        if not moving:
            return 0.0, 0.0

        # 1. Systematic bias + 2. Velocity-proportional stochastic noise
        std_v = self.alpha_v * abs(vx) + self.sigma_v0
        std_w = self.alpha_w * abs(wz) + self.sigma_w0
        noisy_vx = self.scale_vx * vx + float(self.rng.normal(0.0, std_v))
        noisy_wz = self.scale_wz * wz + float(self.rng.normal(0.0, std_w))

        # 3a. Spatial wheel-slip zones (evaluated on GT world coordinates)
        slip_applied = False
        for zone in self.slip_zones:
            x_min, x_max, y_min, y_max, slip_v_scale, slip_w_bias = zone
            if x_min <= gt_x <= x_max and y_min <= gt_y <= y_max:
                noisy_vx *= float(slip_v_scale)
                noisy_wz += float(slip_w_bias)
                slip_applied = True
                break

        # 3b. Time-based slip windows (fallback if no spatial zone matched)
        if not slip_applied:
            for win in self.slip_windows:
                t_start, t_end, slip_v_scale, slip_w_bias = win
                if t_start <= t_rel <= t_end:
                    noisy_vx *= float(slip_v_scale)
                    noisy_wz += float(slip_w_bias)
                    break

        return noisy_vx, noisy_wz

    def odom_cb(self, msg: Odometry):
        t = self._stamp_sec(msg.header.stamp)
        if self.t0 is None:
            self.t0 = t
            self.last_t = t
            # Initialize integrated pose at (0, 0, 0) in odom frame
            self._publish(msg.header.stamp, 0.0, 0.0)
            return

        dt = t - self.last_t
        if dt < 0.0 or dt > 1.0:
            # Bag loop or clock jump: reset dt gracefully
            self.last_t = t
            return
        self.last_t = t

        vx_raw = float(msg.twist.twist.linear.x)
        wz_raw = float(msg.twist.twist.angular.z)
        gt_x = float(msg.pose.pose.position.x)
        gt_y = float(msg.pose.pose.position.y)
        t_rel = t - self.t0

        vx, wz = self._apply_noise(vx_raw, wz_raw, t_rel, gt_x, gt_y)

        # Midpoint (RK2) integration on SE(2)
        mid_yaw = self.yaw + 0.5 * wz * dt
        self.x += vx * math.cos(mid_yaw) * dt
        self.y += vx * math.sin(mid_yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))

        self._publish(msg.header.stamp, vx, wz)

    def _publish(self, stamp, vx: float, wz: float):
        qx, qy, qz, qw = quat_from_yaw(self.yaw)

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame

        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.x = qx
        out.pose.pose.orientation.y = qy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw

        out.pose.covariance = [0.0] * 36
        out.pose.covariance[0] = self.cov_x
        out.pose.covariance[7] = self.cov_y
        out.pose.covariance[14] = 1e6
        out.pose.covariance[21] = 1e6
        out.pose.covariance[28] = 1e6
        out.pose.covariance[35] = self.cov_yaw

        out.twist.twist.linear.x = vx
        out.twist.twist.linear.y = 0.0
        out.twist.twist.angular.z = wz

        out.twist.covariance = [0.0] * 36
        out.twist.covariance[0] = self.cov_vx
        out.twist.covariance[7] = self.cov_vy
        out.twist.covariance[14] = 1e6
        out.twist.covariance[21] = 1e6
        out.twist.covariance[28] = 1e6
        out.twist.covariance[35] = self.cov_vyaw

        self.pub.publish(out)

        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomNoiseInjector()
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

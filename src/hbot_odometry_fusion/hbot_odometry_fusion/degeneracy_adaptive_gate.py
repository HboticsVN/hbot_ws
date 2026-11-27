#!/usr/bin/env python3
"""Degeneracy-Aware Adaptive Covariance Gate for 2D Laser Scan-Matching Odometry.

Computes the 2x2 scan-normal Hessian H = (1/M) * sum(n_i n_i^T) in the robot
body frame from each incoming 2D LaserScan (5-point window tangents to suppress
range-noise floor). The eigenvalue ratio rho = lambda_min / lambda_max quantifies
geometric observability:
  - Feature-rich room/corner: rho ~ 0.30 - 0.95 -> tight nominal covariance
    (strongly trusts PL-ICP to reject wheel slip).
  - Long parallel-wall corridor (> LiDAR range): rho ~ 0.01 - 0.10, with u_min
    aligned along the corridor axis -> anisotropically inflates covariance along
    u_min so robot_localization EKF smoothly falls back to Wheel + IMU along the
    degenerate axis while retaining lateral & angular laser constraints.
"""

import math
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class DegeneracyAdaptiveGate(Node):
    def __init__(self):
        super().__init__('degeneracy_adaptive_gate')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('input_odom_topic', '/odom_laser_raw')
        self.declare_parameter('output_odom_topic', '/odom_laser')
        self.declare_parameter('degeneracy_topic', '/laser_degeneracy')

        # Geometric observability thresholds & covariance model
        self.declare_parameter('rho_threshold', 0.22)
        self.declare_parameter('inflation_power', 4.0)
        self.declare_parameter('max_inflation', 1.0e4)
        self.declare_parameter('nominal_twist_var_xy', 0.004)
        self.declare_parameter('nominal_twist_var_yaw', 0.015)
        self.declare_parameter('nominal_pose_var_xy', 0.005)
        self.declare_parameter('nominal_pose_var_yaw', 0.015)
        self.declare_parameter('normal_window', 2)        # half-window k (uses i-k .. i+k)
        self.declare_parameter('max_seg_dist', 0.60)      # skip jumps across corners/occlusions
        self.declare_parameter('ema_alpha', 0.5)          # light smoothing on rho

        self.rho_thresh = float(self.get_parameter('rho_threshold').value)
        self.infl_pow = float(self.get_parameter('inflation_power').value)
        self.max_infl = float(self.get_parameter('max_inflation').value)
        self.var_v0 = float(self.get_parameter('nominal_twist_var_xy').value)
        self.var_w0 = float(self.get_parameter('nominal_twist_var_yaw').value)
        self.var_p0 = float(self.get_parameter('nominal_pose_var_xy').value)
        self.var_pyaw0 = float(self.get_parameter('nominal_pose_var_yaw').value)
        self.win = int(self.get_parameter('normal_window').value)
        self.max_seg = float(self.get_parameter('max_seg_dist').value)
        self.ema_alpha = float(self.get_parameter('ema_alpha').value)

        # Latest geometric observability state in robot body frame
        self.rho = 1.0
        self.u_min = np.array([1.0, 0.0])  # least observable unit axis
        self.u_max = np.array([0.0, 1.0])  # most observable unit axis

        self.pub_odom = self.create_publisher(
            Odometry, self.get_parameter('output_odom_topic').value, 20)
        self.pub_rho = self.create_publisher(
            Float32, self.get_parameter('degeneracy_topic').value, 20)

        self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value,
            self._cb_scan, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, self.get_parameter('input_odom_topic').value,
            self._cb_odom, 20)

        self.get_logger().info(
            f'DegeneracyAdaptiveGate started: rho_th={self.rho_thresh}, '
            f'var_v0={self.var_v0}, max_infl={self.max_infl}'
        )

    def _cb_scan(self, msg: LaserScan):
        r = np.asarray(msg.ranges, dtype=np.float64)
        n = len(r)
        k = self.win
        if n < 2 * k + 5:
            return

        ang = msg.angle_min + np.arange(n) * msg.angle_increment
        valid = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max - 0.05)
        xs = r * np.cos(ang)
        ys = r * np.sin(ang)

        v_mask = valid[:-2 * k] & valid[k:-k] & valid[2 * k:]
        dx = xs[2 * k:] - xs[:-2 * k]
        dy = ys[2 * k:] - ys[:-2 * k]
        dist = np.hypot(dx, dy)
        good = v_mask & (dist > 1e-3) & (dist < self.max_seg)

        cnt = int(np.sum(good))
        if cnt < 10:
            # Extremely sparse scan -> mark fully degenerate
            self.rho = 0.01
            self.u_min = np.array([1.0, 0.0])
            self.u_max = np.array([0.0, 1.0])
        else:
            nx = -dy[good] / dist[good]
            ny = dx[good] / dist[good]
            h00 = float(np.mean(nx * nx))
            h01 = float(np.mean(nx * ny))
            h11 = float(np.mean(ny * ny))
            H = np.array([[h00, h01], [h01, h11]], dtype=np.float64)
            vals, vecs = np.linalg.eigh(H)  # ascending: vals[0] <= vals[1]
            raw_rho = float(vals[0] / max(vals[1], 1e-9))
            self.rho = self.ema_alpha * raw_rho + (1.0 - self.ema_alpha) * self.rho
            self.u_min = vecs[:, 0]
            self.u_max = vecs[:, 1]

        rho_msg = Float32()
        rho_msg.data = float(self.rho)
        self.pub_rho.publish(rho_msg)

    def _inflation_factor(self) -> float:
        if self.rho >= self.rho_thresh:
            return 1.0
        ratio = self.rho_thresh / max(self.rho, 1e-3)
        return float(min(ratio ** self.infl_pow, self.max_infl))

    def _cb_odom(self, msg: Odometry):
        gamma = self._inflation_factor()

        # Anisotropic 2x2 covariance in body frame:
        # Sigma = var_0 * (u_max u_max^T) + (gamma * var_0) * (u_min u_min^T)
        S_v = (self.var_v0 * np.outer(self.u_max, self.u_max) +
               (gamma * self.var_v0) * np.outer(self.u_min, self.u_min))
        S_p = (self.var_p0 * np.outer(self.u_max, self.u_max) +
               (gamma * self.var_p0) * np.outer(self.u_min, self.u_min))

        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose = msg.pose.pose
        out.twist.twist = msg.twist.twist

        # Fill pose covariance (rotated into odom frame using current yaw)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, -s], [s, c]])
        S_p_odom = R @ S_p @ R.T

        pcov = [0.0] * 36
        pcov[0] = float(S_p_odom[0, 0])
        pcov[1] = float(S_p_odom[0, 1])
        pcov[6] = float(S_p_odom[1, 0])
        pcov[7] = float(S_p_odom[1, 1])
        pcov[14] = 1e6
        pcov[21] = 1e6
        pcov[28] = 1e6
        pcov[35] = self.var_pyaw0
        out.pose.covariance = pcov

        # Twist covariance is in child_frame_id (base_footprint) -> directly S_v
        tcov = [0.0] * 36
        tcov[0] = float(S_v[0, 0])
        tcov[1] = float(S_v[0, 1])
        tcov[6] = float(S_v[1, 0])
        tcov[7] = float(S_v[1, 1])
        tcov[14] = 1e6
        tcov[21] = 1e6
        tcov[28] = 1e6
        tcov[35] = self.var_w0
        out.twist.covariance = tcov

        self.pub_odom.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DegeneracyAdaptiveGate()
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

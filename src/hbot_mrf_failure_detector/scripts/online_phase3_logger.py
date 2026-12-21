#!/usr/bin/env python3
"""Logs online MRF-FCLV + TemporalReliabilityFilter + AMCL (and optional GT) to CSV."""

import csv
import math
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32
from tf2_ros import Buffer, TransformListener


def yaw_from_q(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_deg(rad: float) -> float:
    return math.degrees(math.atan2(math.sin(rad), math.cos(rad)))


class OnlinePhase3Logger(Node):
    def __init__(self):
        super().__init__('online_phase3_logger')
        self.declare_parameter('out_csv', 'eval/mrf_fclv_phase3/live_log.csv')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('gt_offset_x', 0.0)
        self.declare_parameter('gt_offset_y', 0.0)
        self.declare_parameter('gt_offset_yaw', 0.0)

        self.out_csv = str(self.get_parameter('out_csv').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.gt_ox = float(self.get_parameter('gt_offset_x').value)
        self.gt_oy = float(self.get_parameter('gt_offset_y').value)
        self.gt_oyaw = float(self.get_parameter('gt_offset_yaw').value)

        os.makedirs(os.path.dirname(os.path.abspath(self.out_csv)), exist_ok=True)
        self.fh = open(self.out_csv, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.fh)
        self.writer.writerow([
            'sim_time_s', 'amcl_x', 'amcl_y', 'amcl_yaw',
            'gt_x', 'gt_y', 'gt_yaw', 'pos_err_m', 'yaw_err_deg',
            'single_p_fail', 'single_is_failed', 'reliability', 'temporal_is_failed',
            'mis_ratio', 'mean_residual',
        ])

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.amcl_pose = None
        self.gt_pose = None
        self.single_p_fail = float('nan')
        self.single_is_failed = 0
        self.reliability = float('nan')
        self.temporal_is_failed = 0
        self.mis_ratio = float('nan')
        self.mean_res = float('nan')
        self.row_count = 0

        self.create_subscription(Float32, '/mrf/failure_prob', self._cb_pfail, 20)
        self.create_subscription(Bool, '/mrf/is_failed', self._cb_sfail, 20)
        self.create_subscription(Float32, '/mrf/reliability', self._cb_rel, 20)
        self.create_subscription(Bool, '/mrf/temporal_is_failed', self._cb_tfail, 20)
        self.create_subscription(Float32, '/mrf/misalignment_ratio', self._cb_mis, 20)
        self.create_subscription(Float32, '/mrf/mean_residual', self._cb_mean_res, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._cb_amcl, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._cb_gt, 20)
        self.get_logger().info(f'Logging online MRF-FCLV metrics to {self.out_csv}')

    def _cb_pfail(self, msg: Float32):
        self.single_p_fail = float(msg.data)
        self._write_row()

    def _cb_sfail(self, msg: Bool):
        self.single_is_failed = 1 if msg.data else 0

    def _cb_rel(self, msg: Float32):
        self.reliability = float(msg.data)

    def _cb_tfail(self, msg: Bool):
        self.temporal_is_failed = 1 if msg.data else 0

    def _cb_mis(self, msg: Float32):
        self.mis_ratio = float(msg.data)

    def _cb_mean_res(self, msg: Float32):
        self.mean_res = float(msg.data)

    def _cb_amcl(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        self.amcl_pose = (float(p.x), float(p.y), yaw_from_q(msg.pose.pose.orientation))

    def _cb_gt(self, msg: Odometry):
        p = msg.pose.pose.position
        wx, wy, wyaw = float(p.x), float(p.y), yaw_from_q(msg.pose.pose.orientation)
        c, s = math.cos(self.gt_oyaw), math.sin(self.gt_oyaw)
        gx = self.gt_ox + c * wx - s * wy
        gy = self.gt_oy + s * wx + c * wy
        gyaw = math.atan2(math.sin(wyaw + self.gt_oyaw), math.cos(wyaw + self.gt_oyaw))
        self.gt_pose = (gx, gy, gyaw)

    def _get_map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
            t = tf.transform.translation
            return (float(t.x), float(t.y), yaw_from_q(tf.transform.rotation))
        except Exception:
            return self.amcl_pose

    def _write_row(self):
        now_s = self.get_clock().now().nanoseconds * 1e-9
        mp = self._get_map_pose()
        if mp is not None:
            ax, ay, ayaw = mp
        else:
            ax = ay = ayaw = float('nan')

        if self.gt_pose is not None:
            gx, gy, gyaw = self.gt_pose
            pos_err = math.hypot(ax - gx, ay - gy) if math.isfinite(ax) else float('nan')
            yaw_err = abs(wrap_deg(ayaw - gyaw)) if math.isfinite(ayaw) else float('nan')
        else:
            gx = gy = gyaw = pos_err = yaw_err = float('nan')

        self.writer.writerow([
            f'{now_s:.4f}',
            f'{ax:.4f}', f'{ay:.4f}', f'{ayaw:.4f}',
            f'{gx:.4f}', f'{gy:.4f}', f'{gyaw:.4f}',
            f'{pos_err:.4f}', f'{yaw_err:.2f}',
            f'{self.single_p_fail:.4f}', self.single_is_failed,
            f'{self.reliability:.4f}', self.temporal_is_failed,
            f'{self.mis_ratio:.4f}', f'{self.mean_res:.4f}',
        ])
        self.row_count += 1
        if self.row_count % 20 == 0:
            self.fh.flush()

    def close(self):
        self.fh.flush()
        self.fh.close()


def main(args=None):
    rclpy.init(args=args)
    node = OnlinePhase3Logger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

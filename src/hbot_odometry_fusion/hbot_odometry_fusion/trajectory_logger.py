#!/usr/bin/env python3
"""Records GT, odometry, laser-odom, and Cartographer SLAM trajectories in TUM format.

Output files inside output_dir:
  - gt.tum        (from /ground_truth/odom, if present)
  - odom.tum      (from /odom — EKF or wheel odom depending on mode)
  - laser.tum     (from /odom_laser, if present)
  - slam.tum      (from TF map -> base_footprint, polled at slam_rate_hz)

TUM format per line: timestamp tx ty tz qx qy qz qw
Compatible directly with `evo_ape` / `evo_rpe` and offline Python evaluation scripts.
"""

import json
import os
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Odometry
import tf2_ros


def stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def fmt_tum(t: float, x: float, y: float, z: float, qx: float, qy: float, qz: float, qw: float) -> str:
    return f'{t:.6f} {x:.6f} {y:.6f} {z:.6f} {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n'


class TrajectoryLogger(Node):
    def __init__(self):
        super().__init__('trajectory_logger')
        self.declare_parameter('output_dir', '/tmp/hbot_fusion_eval')
        self.declare_parameter('gt_topic', '/ground_truth/odom')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('laser_topic', '/odom_laser')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('slam_rate_hz', 20.0)

        self.output_dir = self.get_parameter('output_dir').value
        os.makedirs(self.output_dir, exist_ok=True)

        self.f_gt = open(os.path.join(self.output_dir, 'gt.tum'), 'w')
        self.f_odom = open(os.path.join(self.output_dir, 'odom.tum'), 'w')
        self.f_laser = open(os.path.join(self.output_dir, 'laser.tum'), 'w')
        self.f_slam = open(os.path.join(self.output_dir, 'slam.tum'), 'w')

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.last_slam_stamp = -1.0

        self.create_subscription(Odometry, self.get_parameter('gt_topic').value, self._cb_gt, 50)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self._cb_odom, 50)
        self.create_subscription(Odometry, self.get_parameter('laser_topic').value, self._cb_laser, 50)
        self.create_subscription(OccupancyGrid, '/map', self._cb_map, 5)
        self.latest_map = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        rate = float(self.get_parameter('slam_rate_hz').value)
        self.create_timer(1.0 / max(rate, 1.0), self._poll_slam_tf)

        self.counts = {'gt': 0, 'odom': 0, 'laser': 0, 'slam': 0}
        self.get_logger().info(f'TrajectoryLogger writing TUM files to {self.output_dir}')

    def _write_odom(self, fh, key: str, msg: Odometry):
        t = stamp_sec(msg.header.stamp)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        fh.write(fmt_tum(t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        self.counts[key] += 1

    def _cb_gt(self, msg: Odometry):
        self._write_odom(self.f_gt, 'gt', msg)

    def _cb_odom(self, msg: Odometry):
        self._write_odom(self.f_odom, 'odom', msg)
        self._poll_slam_tf()

    def _cb_laser(self, msg: Odometry):
        self._write_odom(self.f_laser, 'laser', msg)

    def _cb_map(self, msg: OccupancyGrid):
        self.latest_map = msg

    def _poll_slam_tf(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
        except Exception:
            return
        t = stamp_sec(tf.header.stamp)
        if t <= self.last_slam_stamp:
            return
        self.last_slam_stamp = t
        tr = tf.transform.translation
        q = tf.transform.rotation
        self.f_slam.write(fmt_tum(t, tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w))
        self.counts['slam'] += 1

    def close_files(self):
        if self.latest_map is not None:
            try:
                m = self.latest_map
                grid = np.array(m.data, dtype=np.int8).reshape((m.info.height, m.info.width))
                np.save(os.path.join(self.output_dir, 'carto_map.npy'), grid)
                meta = {
                    'resolution': float(m.info.resolution),
                    'width': int(m.info.width),
                    'height': int(m.info.height),
                    'origin_x': float(m.info.origin.position.x),
                    'origin_y': float(m.info.origin.position.y),
                }
                with open(os.path.join(self.output_dir, 'carto_map_meta.json'), 'w') as mf:
                    json.dump(meta, mf, indent=2)
            except Exception as exc:
                self.get_logger().warning(f'Failed to save /map: {exc}')
        for fh in (self.f_gt, self.f_odom, self.f_laser, self.f_slam):
            try:
                fh.flush()
                fh.close()
            except Exception:
                pass
        self.get_logger().info(f'TrajectoryLogger saved counts: {self.counts}')


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close_files()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

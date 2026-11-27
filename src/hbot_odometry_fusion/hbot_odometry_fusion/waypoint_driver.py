#!/usr/bin/env python3
"""Closed-loop GT waypoint driver to record clean, repeatable benchmark rosbags in Gazebo.

Uses /ground_truth/odom solely to steer /cmd_vel accurately along the closed-loop path
through icisn_benchmark.world without colliding with walls or drifting open-loop.
"""

import math
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_from_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# Closed-loop path through icisn_benchmark.world (~52 m, passes all 4 zones & 3 slip zones)
DEFAULT_WAYPOINTS = [
    (6.25, -0.90),   # Through Slip Zone 1 (corridor entry)
    (12.50, -0.90),  # Mid featureless 16.5m corridor (>8m both ends)
    (18.80, -0.90),  # East corner (inside Slip Zone 2)
    (18.80,  7.00),  # North along East connector -> Corner 2
    (10.75,  7.00),  # West through Wide Hall + Slip Zone 3
    ( 0.75,  7.00),  # West past sparse pillars -> Corner 3
    ( 0.75,  3.50),  # South through 2.5m doorway
    ( 0.75, -0.90),  # Into Start/Lab Room -> Corner 4
    ( 2.00, -0.90),  # Short overlap on start corridor for Cartographer loop closure
]


class WaypointDriver(Node):
    def __init__(self):
        super().__init__('benchmark_waypoint_driver')
        self.declare_parameter('cruise_speed', 0.30)
        self.declare_parameter('turn_speed', 0.55)
        self.declare_parameter('pos_tol', 0.18)
        self.declare_parameter('start_pause_s', 3.0)
        self.declare_parameter('end_pause_s', 3.0)

        self.cruise_speed = float(self.get_parameter('cruise_speed').value)
        self.turn_speed = float(self.get_parameter('turn_speed').value)
        self.pos_tol = float(self.get_parameter('pos_tol').value)
        self.start_pause_s = float(self.get_parameter('start_pause_s').value)
        self.end_pause_s = float(self.get_parameter('end_pause_s').value)

        self.pose = None
        self.sim_t = None
        self.phase = 'WAIT_GT'
        self.phase_t0 = None
        self.wp_idx = 0
        self.done = False

        self.create_subscription(Odometry, '/ground_truth/odom', self._cb_gt, 20)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.05, self._step)

    def _cb_gt(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (float(p.x), float(p.y), yaw_from_q(msg.pose.pose.orientation))
        self.sim_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9

    def _publish(self, vx: float, wz: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.pub.publish(msg)

    def _step(self):
        if self.pose is None or self.sim_t is None or self.done:
            return

        if self.phase == 'WAIT_GT':
            self.phase = 'START_PAUSE'
            self.phase_t0 = self.sim_t
            self.get_logger().info(
                f'GT locked at ({self.pose[0]:.2f}, {self.pose[1]:.2f}, '
                f'{math.degrees(self.pose[2]):.1f} deg). Pausing {self.start_pause_s}s...'
            )
            return

        if self.phase == 'START_PAUSE':
            self._publish(0.0, 0.0)
            if self.sim_t - self.phase_t0 >= self.start_pause_s:
                self.phase = 'DRIVE'
                self.get_logger().info('Starting closed-loop patrol...')
            return

        if self.phase == 'END_PAUSE':
            self._publish(0.0, 0.0)
            if self.sim_t - self.phase_t0 >= self.end_pause_s:
                self.get_logger().info('Patrol complete!')
                self.done = True
            return

        # DRIVE phase
        tx, ty = DEFAULT_WAYPOINTS[self.wp_idx]
        x, y, yaw = self.pose
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)

        if dist < self.pos_tol:
            self.get_logger().info(
                f'Reached waypoint {self.wp_idx + 1}/{len(DEFAULT_WAYPOINTS)}: '
                f'({tx:.2f}, {ty:.2f}) at t={self.sim_t:.1f}s'
            )
            self.wp_idx += 1
            if self.wp_idx >= len(DEFAULT_WAYPOINTS):
                self.phase = 'END_PAUSE'
                self.phase_t0 = self.sim_t
                self._publish(0.0, 0.0)
                return
            tx, ty = DEFAULT_WAYPOINTS[self.wp_idx]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)

        target_yaw = math.atan2(dy, dx)
        err_yaw = wrap(target_yaw - yaw)

        # Rotate in place on sharp corners (>25 deg), otherwise smooth cruise + heading P-control
        if abs(err_yaw) > math.radians(25.0):
            vx = 0.0
            wz = max(-self.turn_speed, min(self.turn_speed, 1.5 * err_yaw))
        else:
            vx = min(self.cruise_speed, max(0.08, 0.8 * dist))
            wz = max(-self.turn_speed, min(self.turn_speed, 1.8 * err_yaw))

        self._publish(vx, wz)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._publish(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Closed-loop GT waypoint driver to patrol hbot_house.world cleanly for MRF-FCLV testing."""

import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_from_q(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# Patrol covers all 4 rooms, narrow doorway at (6.55, -4.0), and cylinder area in hbot_house.world
DEFAULT_WAYPOINTS = [
    (-1.00, -6.50),
    (-1.50, -4.50),
    (-1.50, -2.00),
    ( 1.80, -2.00),
    ( 1.80, -4.50),
    ( 4.50, -4.80),
    ( 6.55, -4.80),
    ( 6.55, -2.20),
    ( 4.20, -2.20),
    ( 6.55, -2.20),
    ( 6.55, -6.50),
    ( 4.50, -6.50),
    ( 4.50, -5.20),
    ( 1.50, -5.20),
    ( 1.50, -6.50),
    ( 1.50, -4.50),
    (-1.00, -4.50),
]


class HousePatrolDriver(Node):
    def __init__(self):
        super().__init__('mrf_house_patrol_driver')
        self.declare_parameter('cruise_speed', 0.28)
        self.declare_parameter('turn_speed', 0.55)
        self.declare_parameter('pos_tol', 0.16)
        self.declare_parameter('start_pause_s', 2.0)
        self.declare_parameter('end_pause_s', 2.0)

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
                self.get_logger().info('Starting hbot_house patrol...')
            return

        if self.phase == 'END_PAUSE':
            self._publish(0.0, 0.0)
            if self.sim_t - self.phase_t0 >= self.end_pause_s:
                self.get_logger().info('Patrol complete!')
                self.done = True
            return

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

        if abs(err_yaw) > math.radians(25.0):
            vx = 0.0
            wz = max(-self.turn_speed, min(self.turn_speed, 1.5 * err_yaw))
        else:
            vx = min(self.cruise_speed, max(0.08, 0.8 * dist))
            wz = max(-self.turn_speed, min(self.turn_speed, 1.8 * err_yaw))

        self._publish(vx, wz)


def main(args=None):
    rclpy.init(args=args)
    node = HousePatrolDriver()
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

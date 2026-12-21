#!/usr/bin/env python3
"""Automated online Phase 3 scenario driver (Gazebo Sim 8 + nav2_amcl + MRF-FCLV)."""

import argparse
import json
import math
import subprocess
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry


def yaw_from_q(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def gz_set_pose(model_name: str, x: float, y: float, yaw: float, z: float = 0.01) -> bool:
    qx, qy, qz, qw = quat_from_yaw(yaw)
    req = (
        f'name: "{model_name}", '
        f'position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
        f'orientation: {{x: {qx:.6f}, y: {qy:.6f}, z: {qz:.6f}, w: {qw:.6f}}}'
    )
    cmd = [
        'gz', 'service', '-s', '/world/default/set_pose',
        '--reqtype', 'gz.msgs.Pose',
        '--reptype', 'gz.msgs.Boolean',
        '--timeout', '3000',
        '--req', req,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=6)
    return (res.returncode == 0) and ('true' in res.stdout.lower())


class ScenarioDriver(Node):
    def __init__(self, scenario: str, events_out: str):
        super().__init__('phase3_scenario_driver')
        self.scenario = scenario
        self.events_out = events_out
        self.gt_pose = None
        self.sim_t = None
        self.events = []

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._cb_gt, 20)

    def _cb_gt(self, msg: Odometry):
        p = msg.pose.pose.position
        self.gt_pose = (float(p.x), float(p.y), yaw_from_q(msg.pose.pose.orientation))
        self.sim_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9

    def spin_for_sim(self, dur_s: float, vx: float = 0.0, wz: float = 0.0):
        while self.sim_t is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        t_end = self.sim_t + dur_s
        while rclpy.ok() and self.sim_t < t_end:
            tw = Twist()
            tw.linear.x = float(vx)
            tw.angular.z = float(wz)
            self.cmd_pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop_robot(self):
        tw = Twist()
        self.cmd_pub.publish(tw)

    def pub_initialpose(self, x: float, y: float, yaw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quat_from_yaw(yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = 0.05
        cov[7] = 0.05
        cov[35] = 0.02
        msg.pose.covariance = cov
        for _ in range(3):
            self.init_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def log_event(self, name: str, extra=None):
        t = float(self.sim_t) if self.sim_t is not None else -1.0
        ev = {'scenario': self.scenario, 'event': name, 'sim_time_s': round(t, 4)}
        if self.gt_pose is not None:
            ev['gt_pose'] = [round(v, 4) for v in self.gt_pose]
        if extra:
            ev.update(extra)
        self.events.append(ev)
        self.get_logger().info(f'[EVENT] {name} @ t={t:.2f}s {extra or ""}')

    def drive_to(self, tx: float, ty: float, speed: float = 0.25, timeout_s: float = 20.0):
        t_start = self.sim_t
        while rclpy.ok() and (self.sim_t - t_start) < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            x, y, yaw = self.gt_pose
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist < 0.16:
                self.stop_robot()
                return
            err = wrap(math.atan2(dy, dx) - yaw)
            tw = Twist()
            if abs(err) > math.radians(25.0):
                tw.linear.x = 0.0
                tw.angular.z = max(-0.55, min(0.55, 1.5 * err))
            else:
                tw.linear.x = min(speed, max(0.08, 0.8 * dist))
                tw.angular.z = max(-0.55, min(0.55, 1.8 * err))
            self.cmd_pub.publish(tw)
        self.stop_robot()

    def run_p3a(self):
        self.spin_for_sim(1.5)
        self.pub_initialpose(-1.0, -4.5, 0.0)
        self.log_event('init_pose_set', {'map_pose': [-1.0, -4.5, 0.0]})
        self.spin_for_sim(3.0)

        # Normal tracking patrol in West/Central hall
        self.log_event('normal_start')
        self.drive_to(0.2, -4.5, speed=0.26, timeout_s=12.0)
        self.drive_to(1.5, -4.5, speed=0.26, timeout_s=12.0)
        self.drive_to(1.5, -2.5, speed=0.26, timeout_s=15.0)
        self.spin_for_sim(1.5)
        self.log_event('normal_end')

        # Event 1: Kidnapped robot #1 (moderate physical shift + yaw in open Central hall)
        x, y, yaw = self.gt_pose
        nx, ny, nyaw = x - 0.65, y + 0.10, wrap(yaw + math.radians(28.0))
        ok = gz_set_pose('hbot', nx, ny, nyaw)
        self.log_event('kidnap_1_start', {'ok': ok, 'target': [round(nx, 3), round(ny, 3), round(nyaw, 3)]})
        self.spin_for_sim(5.0, vx=0.05, wz=0.05)
        self.spin_for_sim(5.0, vx=-0.05, wz=-0.05)

        # Relocalize #1
        gx, gy, gyaw = self.gt_pose
        self.pub_initialpose(gx, gy, gyaw)
        self.log_event('relocalize_1', {'pose': [round(gx, 3), round(gy, 3), round(gyaw, 3)]})
        self.spin_for_sim(6.0, vx=0.04, wz=0.0)
        self.spin_for_sim(4.0)

        # Event 2: Kidnapped robot #2 (large cross-room teleport to West room)
        ok2 = gz_set_pose('hbot', -1.5, -2.2, -0.4)
        self.log_event('kidnap_2_start', {'ok': ok2, 'target': [-1.5, -2.2, -0.4]})
        self.spin_for_sim(5.0, vx=0.05, wz=0.05)
        self.spin_for_sim(5.0, vx=0.0, wz=-0.08)

        # Relocalize #2
        gx, gy, gyaw = self.gt_pose
        self.pub_initialpose(gx, gy, gyaw)
        self.log_event('relocalize_2', {'pose': [round(gx, 3), round(gy, 3), round(gyaw, 3)]})
        self.spin_for_sim(6.0, vx=0.04, wz=0.0)
        self.spin_for_sim(4.0)
        self.stop_robot()

    def run_p3b(self):
        self.spin_for_sim(1.5)
        self.pub_initialpose(-1.0, -4.5, 0.0)
        self.log_event('init_pose_set', {'map_pose': [-1.0, -4.5, 0.0]})
        self.spin_for_sim(3.0)

        # Normal tracking under real moderate clutter (~18.2% unmapped obstacles)
        self.log_event('normal_start')
        self.drive_to(1.5, -4.5, speed=0.25, timeout_s=18.0)
        self.drive_to(4.2, -4.7, speed=0.25, timeout_s=18.0)
        self.spin_for_sim(1.5)
        self.log_event('normal_end')

        # Gradual wheel-slip injection via small micro-teleports every 1.0 s while driving gently
        self.log_event('slip_start')
        for step in range(12):
            rclpy.spin_once(self, timeout_sec=0.05)
            x, y, yaw = self.gt_pose
            # Micro-slip sideways/forward + slight yaw drift (keeps robot in open South-Central corridor)
            sx = x + 0.03
            sy = y - 0.03
            syaw = wrap(yaw + math.radians(2.2))
            gz_set_pose('hbot', sx, sy, syaw)
            self.spin_for_sim(1.1, vx=0.04, wz=0.0)
        self.log_event('slip_end')
        self.spin_for_sim(5.0, vx=0.0, wz=0.0)

        # Relocalize
        gx, gy, gyaw = self.gt_pose
        self.pub_initialpose(gx, gy, gyaw)
        self.log_event('relocalize', {'pose': [round(gx, 3), round(gy, 3), round(gyaw, 3)]})
        self.spin_for_sim(6.0, vx=0.03, wz=0.0)
        self.spin_for_sim(4.0)
        self.stop_robot()

    def run_p3c(self):
        # hbot_house_sim.yaml was created with robot starting at (0, 0, 0) in map frame
        # (corresponding to Gazebo world spawn (-1.0, -4.5, 0.0)).
        self.spin_for_sim(1.5)
        self.pub_initialpose(0.0, 0.0, 0.0)
        self.log_event('init_pose_set', {'map_pose': [0.0, 0.0, 0.0]})
        self.spin_for_sim(3.5)

        # Drive gently inside mapped region
        self.log_event('normal_start')
        self.spin_for_sim(6.0, vx=0.16, wz=0.0)
        self.spin_for_sim(4.0, vx=0.0, wz=0.35)
        self.spin_for_sim(5.0, vx=0.14, wz=0.0)
        self.spin_for_sim(3.0, vx=0.0, wz=0.0)
        self.log_event('normal_end')

        # Inject bad /initialpose (+0.45 m, +0.25 m, +20 deg) to verify online detection on real SLAM map
        # Approximate current map pose from GT offset: map_x ≈ gt_x + 1.0, map_y ≈ gt_y + 4.5
        gx, gy, gyaw = self.gt_pose
        bx, by, byaw = (gx + 1.0) + 0.45, (gy + 4.5) + 0.25, wrap(gyaw + math.radians(20.0))
        self.pub_initialpose(bx, by, byaw)
        self.log_event('bad_init_pose', {'pose': [round(bx, 3), round(by, 3), round(byaw, 3)]})
        self.spin_for_sim(8.0, vx=0.0, wz=0.0)

        # Recover with true pose
        self.pub_initialpose(gx + 1.0, gy + 4.5, gyaw)
        self.log_event('relocalize', {'pose': [round(gx + 1.0, 3), round(gy + 4.5, 3), round(gyaw, 3)]})
        self.spin_for_sim(7.0, vx=0.0, wz=0.0)
        self.stop_robot()

    def save_events(self):
        with open(self.events_out, 'w', encoding='utf-8') as f:
            json.dump(self.events, f, indent=2)
        self.get_logger().info(f'Saved {len(self.events)} events to {self.events_out}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', required=True, choices=['p3a', 'p3b', 'p3c'])
    parser.add_argument('--events-out', required=True)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = ScenarioDriver(args.scenario, args.events_out)
    try:
        if args.scenario == 'p3a':
            node.run_p3a()
        elif args.scenario == 'p3b':
            node.run_p3b()
        elif args.scenario == 'p3c':
            node.run_p3c()
        node.save_events()
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

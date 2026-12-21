#!/usr/bin/env python3
"""Broadcasts odom -> base_footprint TF from /odom for legacy rosbags missing /tf."""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class OdomToTFBridge(Node):
    def __init__(self):
        super().__init__('odom_to_tf_bridge')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.br = TransformBroadcaster(self)
        topic = str(self.get_parameter('odom_topic').value)
        self.create_subscription(Odometry, topic, self._cb, 20)
        self.get_logger().info(f'Broadcasting {self.odom_frame} -> {self.base_frame} from {topic}')

    def _cb(self, msg: Odometry):
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = msg.header.frame_id or self.odom_frame
        tf.child_frame_id = msg.child_frame_id or self.base_frame
        tf.transform.translation.x = msg.pose.pose.position.x
        tf.transform.translation.y = msg.pose.pose.position.y
        tf.transform.translation.z = msg.pose.pose.position.z
        tf.transform.rotation = msg.pose.pose.orientation
        self.br.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTFBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

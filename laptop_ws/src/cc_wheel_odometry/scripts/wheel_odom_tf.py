#!/usr/bin/env python3
"""Broadcast the wheel encoder odometry TF without IMU input or EKF fusion.

Requires /diff_cont/odom from the Raspberry Pi. The Raspberry Pi must not
broadcast odom -> base_link itself (enable_odom_tf: false) to avoid two
competing TF authorities.
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class WheelOdomTF(Node):
    def __init__(self):
        super().__init__('wheel_odom_tf')
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry, '/diff_cont/odom', self.on_odom, 20)
        self.get_logger().info('Broadcasting odom -> base_link directly from /diff_cont/odom (no IMU, no EKF)')

    def on_odom(self, odom):
        parent = odom.header.frame_id.lstrip('/') or 'odom'
        child = odom.child_frame_id.lstrip('/') or 'base_link'
        if parent == child:
            self.get_logger().error('Odometry parent and child frames are equal; ignoring message')
            return
        transform = TransformStamped()
        transform.header = odom.header
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = odom.pose.pose.position.x
        transform.transform.translation.y = odom.pose.pose.position.y
        transform.transform.translation.z = odom.pose.pose.position.z
        transform.transform.rotation = odom.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = WheelOdomTF()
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

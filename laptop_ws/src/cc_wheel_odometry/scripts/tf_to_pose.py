#!/usr/bin/env python3
"""Publish fresh global poses at up to the configured output frequency."""

import math

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PoseStamped


class Pose(Node):
    def __init__(self):
        super().__init__('tf_to_pose')
        publish_rate = self.declare_parameter('publish_rate', 30.0).value
        max_pose_age = self.declare_parameter('max_pose_age', 0.5).value
        if not math.isfinite(publish_rate) or publish_rate <= 0:
            raise ValueError('publish_rate must be finite and positive')
        if not math.isfinite(max_pose_age) or max_pose_age <= 0:
            raise ValueError('max_pose_age must be finite and positive')
        self.max_pose_age_ns = int(max_pose_age * 1e9)
        self.last_stamp_ns = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        # Consumers need the current pose, not a backlog of older poses.
        self.pub = self.create_publisher(PoseStamped, '/robot_pose', 1)
        self.create_timer(1.0 / publish_rate, self.tick)

    def tick(self):
        try:
            transform = self.buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return
        stamp = transform.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ns = self.get_clock().now().nanoseconds - stamp_ns
        if age_ns > self.max_pose_age_ns:
            self.get_logger().warning(
                'Global pose TF is stale; check odometry, SLAM and clock synchronization.',
                throttle_duration_sec=5.0)
            return
        if age_ns < -self.max_pose_age_ns:
            self.get_logger().warning(
                'Global pose TF is too far in the future; check robot/laptop clock synchronization.',
                throttle_duration_sec=5.0)
            return
        if stamp_ns == self.last_stamp_ns:
            return
        message = PoseStamped()
        message.header = transform.header
        message.pose.position.x = transform.transform.translation.x
        message.pose.position.y = transform.transform.translation.y
        message.pose.position.z = transform.transform.translation.z
        message.pose.orientation = transform.transform.rotation
        self.pub.publish(message)
        self.last_stamp_ns = stamp_ns


def main():
    rclpy.init()
    node = Pose()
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

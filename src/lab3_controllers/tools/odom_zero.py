#!/usr/bin/env python3
"""Exit 0 only if the robot's wheel odometry reads zero (just reset): within 1 cm and 1 deg, and standing still.
Read only. Used by  robot.sh reset."""
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init()
    node = rclpy.create_node('odom_zero')
    got = []
    node.create_subscription(Odometry, '/diff_cont/odom', got.append, qos_profile_sensor_data)
    end = time.time() + 60.0
    while time.time() < end and len(got) < 30:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if len(got) < 30:
        print('odometry reset check: NO odometry received')
        return 2
    m = got[-1]
    p, q = m.pose.pose.position, m.pose.pose.orientation
    yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    zero = (math.hypot(p.x, p.y) <= 0.01 and abs(yaw) <= 1.0
            and abs(m.twist.twist.linear.x) < 0.005 and abs(m.twist.twist.angular.z) < 0.02)
    print(f'odometry now: x {100 * p.x:+.2f} cm, y {100 * p.y:+.2f} cm, heading {yaw:+.2f} deg -> '
          + ('ZERO (reset done)' if zero else 'NOT zero'))
    return 0 if zero else 1


if __name__ == '__main__':
    sys.exit(main())

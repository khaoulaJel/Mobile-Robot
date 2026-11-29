#!/usr/bin/env python3
"""READ ONLY (publishes nothing): how far did the robot turn according to each source?

    python3 compare_turn.py [seconds]      start it with the robot STILL, wait for "TURN NOW", then command ONE turn

  wheel odometry   /diff_cont/odom          computed from the encoders and the configured wheel separation
  filtered (EKF)   /odometry/filtered       if somebody runs the filter
  gyro             /imu/data_raw            its own turn rate summed up; its resting offset is measured first
  map              /robot_pose              the SLAM position, if received
Also lists who publishes these, so that two stacks running at once are visible."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

STILL = 5.0


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Turn:
    """Heading followed without the +-180 deg jump."""

    def __init__(self):
        self.last = None
        self.total = 0.0
        self.count = 0

    def add(self, angle):
        if self.last is not None:
            self.total += math.atan2(math.sin(angle - self.last), math.cos(angle - self.last))
        self.last = angle
        self.count += 1


class Gyro:
    """Integrates the turn rate with the sensor's own time stamps; the offset is the mean while the robot is still."""

    def __init__(self):
        self.rest = []
        self.bias = None
        self.last_t = None
        self.total = 0.0
        self.count = 0
        self.worst_gap = 0.0

    def add(self, t, rate, still):
        self.count += 1
        if still:
            self.rest.append(rate)
        else:
            if self.bias is None:
                self.bias = sum(self.rest) / len(self.rest) if self.rest else 0.0
            if self.last_t is not None and t > self.last_t:
                self.worst_gap = max(self.worst_gap, t - self.last_t)
                self.total += (rate - self.bias) * (t - self.last_t)
        self.last_t = t


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 45.0
    rclpy.init()
    node = rclpy.create_node('compare_turn_readonly')
    turns = {'wheel odometry': Turn(), 'filtered (EKF)': Turn(), 'map (/robot_pose)': Turn()}
    gyro = Gyro()
    marks = {}
    begin = time.time()
    node.create_subscription(Odometry, '/diff_cont/odom', lambda m: turns['wheel odometry'].add(yaw(m.pose.pose.orientation)),
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odometry/filtered', lambda m: turns['filtered (EKF)'].add(yaw(m.pose.pose.orientation)),
                             qos_profile_sensor_data)
    node.create_subscription(PoseStamped, '/robot_pose', lambda m: turns['map (/robot_pose)'].add(yaw(m.pose.orientation)),
                             qos_profile_sensor_data)
    node.create_subscription(Imu, '/imu/data_raw', lambda m: gyro.add(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                             m.angular_velocity.z, time.time() - begin < STILL), qos_profile_sensor_data)
    print(f'keep the robot STILL for {STILL:.0f} s ...', flush=True)
    announced = False
    while time.time() - begin < duration:
        rclpy.spin_once(node, timeout_sec=0.05)
        if not announced and time.time() - begin >= STILL:
            announced = True
            marks = {k: t.total for k, t in turns.items()}
            print(f'TURN NOW (command one turn). Reading for another {duration - STILL:.0f} s ...', flush=True)
    print('\nturned since "TURN NOW" (+ = left):')
    result = {}
    for name, t in turns.items():
        if t.count:
            result[name] = math.degrees(t.total - marks.get(name, 0.0))
            print(f'  {name:18} {result[name]:+8.2f} deg   (final heading {math.degrees(t.last):+.2f}, {t.count} messages)')
        else:
            print(f'  {name:18}   not received')
    if gyro.count:
        result['gyro'] = math.degrees(gyro.total)
        print(f'  {"gyro":18} {result["gyro"]:+8.2f} deg   (resting offset {math.degrees(gyro.bias or 0.0):+.3f} deg/s, '
              f'longest gap {gyro.worst_gap:.2f} s, {gyro.count} messages)')
    else:
        print(f'  {"gyro":18}   not received')
    wheel = result.get('wheel odometry')
    if wheel is not None and abs(wheel) > 20:
        for name, value in result.items():
            if name != 'wheel odometry':
                print(f'  {name} minus wheel odometry: {value - wheel:+.2f} deg')
    for topic in ('/tf', '/robot_pose', '/odometry/filtered', '/cmd_vel_tracker', '/diff_cont/cmd_vel_unstamped'):
        print(f'publishers of {topic}: {sorted(i.node_name for i in node.get_publishers_info_by_topic(topic))}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

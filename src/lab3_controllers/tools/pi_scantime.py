"""Runs ON THE ROBOT (sent through ssh by  robot.sh scantime), read only. How old are the time stamps of the laser scan and
of the wheel odometry when judged by the SAME clock that made them? A healthy stamp is a little in the past (positive age)."""
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node('scantime_check')
    ages = {'scan': [], 'odom': []}
    last = {}

    def add(name, msg):
        ages[name].append(time.time() - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9))
        last[name] = msg

    node.create_subscription(LaserScan, '/scan', lambda m: add('scan', m), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/diff_cont/odom', lambda m: add('odom', m), qos_profile_sensor_data)
    end = time.time() + 40.0
    while time.time() < end and (len(ages['scan']) < 80 or len(ages['odom']) < 80):
        rclpy.spin_once(node, timeout_sec=0.2)
    for name in ('odom', 'scan'):
        a = sorted(ages[name])
        if not a:
            print(f'on the robot, {name}: nothing received')
            continue
        print(f'on the robot, {name:4}: stamp age median {1000 * a[len(a) // 2]:+.0f} ms  (from {1000 * a[0]:+.0f} to '
              f'{1000 * a[-1]:+.0f} ms, {len(a)} messages)')
    if 'scan' in last:
        s = last['scan']
        print(f'one scan takes {1000 * (s.scan_time or s.time_increment * len(s.ranges)):.0f} ms, {len(s.ranges)} points')
    if ages['scan'] and ages['odom']:
        a, b = sorted(ages['scan']), sorted(ages['odom'])
        gap = a[len(a) // 2] - b[len(b) // 2]
        print(f'scan age minus odometry age: {1000 * gap:+.0f} ms' +
              ('  -> the SCAN STAMPS are wrong: this is not a clock difference' if a[len(a) // 2] < -0.3 else
               '  -> the scan stamps are fine on the robot'))
    node.destroy_node()
    rclpy.shutdown()


main()

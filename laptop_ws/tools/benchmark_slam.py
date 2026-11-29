#!/usr/bin/env python3
"""Exercise SLAM with a synthetic room; never publish motor commands.

Run after sourcing ROS and this workspace. Each run uses loopback DDS and a
separate ROS domain, and stops only the SLAM child process it started. The room
is noiseless and the scans are instantaneous: reported errors are regression
checks, not estimates of accuracy on physical hardware.
"""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np


# Outer walls plus an off-centre pillar make scan matching unambiguous.
SEGMENTS = [
    (-4., -3., 4., -3.), (4., -3., 4., 3.),
    (4., 3., -4., 3.), (-4., 3., -4., -3.),
    (-2., 1., -1.5, 1.), (-1.5, 1., -1.5, 1.5),
    (-1.5, 1.5, -2., 1.5), (-2., 1.5, -2., 1.),
]


def truth(elapsed):
    """4 s dwell, 9 s translation, 8 s rotation in place, then dwell."""
    return (0.15 * min(9., max(0., elapsed - 4.)), 0.,
            0.25 * min(8., max(0., elapsed - 13.)))


def ranges_at(pose, angles):
    x, y, yaw = pose
    dx, dy = np.cos(angles + yaw), np.sin(angles + yaw)
    distances = np.full(len(angles), 12.)
    for ax, ay, bx, by in SEGMENTS:
        vx, vy = bx - ax, by - ay
        denom = dx * vy - dy * vx
        valid = np.abs(denom) > 1.e-10
        distance = np.divide((ax - x) * vy - (ay - y) * vx, denom,
                             out=np.full_like(dx, np.inf), where=valid)
        along = np.divide((ax - x) * dy - (ay - y) * dx, denom,
                          out=np.full_like(dx, np.inf), where=valid)
        valid &= (distance > 0.) & (along >= 0.) & (along <= 1.)
        distances = np.minimum(distances, np.where(valid, distance, np.inf))
    return distances.tolist()


def wall_errors(grid):
    indices = np.flatnonzero(np.asarray(grid.data) >= 65)
    if not len(indices):
        return {"occupied_cells": 0}
    x = (indices % grid.info.width + .5) * grid.info.resolution + grid.info.origin.position.x
    y = (indices // grid.info.width + .5) * grid.info.resolution + grid.info.origin.position.y
    distances = np.full(len(indices), np.inf)
    for ax, ay, bx, by in SEGMENTS:
        vx, vy = bx - ax, by - ay
        t = np.clip(((x - ax) * vx + (y - ay) * vy) / (vx * vx + vy * vy), 0., 1.)
        distances = np.minimum(distances, np.hypot(x - ax - t * vx, y - ay - t * vy))
    return {"occupied_cells": len(indices),
            "mean_occupied_cell_wall_distance_m": float(np.mean(distances)),
            "p95_occupied_cell_wall_distance_m": float(np.percentile(distances, 95))}


def process_usage(pid, duration):
    """Linux process counters, sampled before shutdown; CPU excludes fixture."""
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    cpu_seconds = (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')
    status = dict(line.split(':', 1) for line in Path(f'/proc/{pid}/status').read_text().splitlines())
    return {'slam_cpu_seconds': cpu_seconds,
            'slam_average_cpu_percent_of_one_core': 100. * cpu_seconds / duration,
            'slam_peak_rss_mib': int(status['VmHWM'].split()[0]) / 1024.}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--params', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=25.)
    parser.add_argument('--domain', type=int, default=182)
    parser.add_argument('--executable-path', type=Path,
                        default=Path('/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node'))
    parser.add_argument('--require-rotation-updates', action='store_true')
    args = parser.parse_args()
    if args.duration < 24. or not 1 <= args.domain <= 232:
        parser.error('Use duration >= 24 seconds and domain in [1, 232].')
    if not args.params.is_file() or not args.executable_path.is_file():
        parser.error('Parameters and SLAM executable must exist.')

    log_dir = Path(tempfile.mkdtemp(prefix='cc_slam_benchmark_'))
    os.environ.update({
        'ROS_DOMAIN_ID': str(args.domain), 'ROS_LOCALHOST_ONLY': '1',
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp', 'ROS_LOG_DIR': str(log_dir),
        'CYCLONEDDS_URI': '<CycloneDDS><Domain><General>'
                         '<AllowMulticast>false</AllowMulticast></General>'
                         '<Discovery><ParticipantIndex>auto</ParticipantIndex>'
                         '<Peers><Peer Address="127.0.0.1"/></Peers></Discovery>'
                         '</Domain></CycloneDDS>',
    })
    # Set isolation before creating any DDS context, including in the child.
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from tf2_ros import (Buffer, StaticTransformBroadcaster, TransformBroadcaster,
                         TransformException, TransformListener)

    class Fixture(Node):
        def __init__(self):
            super().__init__('cc_slam_benchmark')
            self.start_ns = self.get_clock().now().nanoseconds
            self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
            self.tf = TransformBroadcaster(self)
            self.static_tf = StaticTransformBroadcaster(self)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            static = TransformStamped()
            static.header.stamp = self.get_clock().now().to_msg()
            static.header.frame_id, static.child_frame_id = 'base_link', 'base_laser'
            static.transform.translation.z = .18975
            static.transform.rotation.w = 1.
            self.static_tf.sendTransform(static)
            self.create_subscription(PoseWithCovarianceStamped, '/pose', self.pose, 20)
            self.create_subscription(OccupancyGrid, '/map', self.map,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.angles = np.arange(360) * (2. * math.pi / 360.) - math.pi
            self.poses, self.maps, self.latest_map = [], [], None
            self.global_poses = []
            self.scans = 0
            self.create_timer(.02, self.publish_tf)
            self.create_timer(.1, self.publish_scan)
            self.create_timer(1. / 30., self.observe_global_pose)

        def elapsed(self):
            return (self.get_clock().now().nanoseconds - self.start_ns) * 1.e-9

        def publish_tf(self):
            now = self.get_clock().now()
            x, y, yaw = truth((now.nanoseconds - self.start_ns) * 1.e-9)
            message = TransformStamped()
            message.header.stamp = now.to_msg()
            message.header.frame_id, message.child_frame_id = 'odom', 'base_link'
            # Small deterministic odometry scale error tests scan corrections.
            message.transform.translation.x = x * 1.02
            message.transform.translation.y = y
            message.transform.rotation.z = math.sin(yaw * 1.02 / 2.)
            message.transform.rotation.w = math.cos(yaw * 1.02 / 2.)
            self.tf.sendTransform(message)

        def publish_scan(self):
            # Supply TF spanning each scan timestamp without future dating TF.
            stamp_ns = self.get_clock().now().nanoseconds - 40_000_000
            elapsed = (stamp_ns - self.start_ns) * 1.e-9
            message = LaserScan()
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            message.header.frame_id = 'base_laser'
            message.angle_min = -math.pi
            message.angle_increment = 2. * math.pi / 360.
            message.angle_max = message.angle_min + 359 * message.angle_increment
            message.range_min, message.range_max, message.scan_time = .02, 12., .1
            message.ranges = ranges_at(truth(elapsed), self.angles)
            self.scan_pub.publish(message)
            self.scans += 1

        def pose(self, message):
            stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            elapsed = (stamp_ns - self.start_ns) * 1.e-9
            x, y, yaw = truth(elapsed)
            q = message.pose.pose.orientation
            measured_yaw = math.atan2(2. * (q.w * q.z + q.x * q.y),
                                      1. - 2. * (q.y * q.y + q.z * q.z))
            error = math.atan2(math.sin(measured_yaw - yaw), math.cos(measured_yaw - yaw))
            self.poses.append({
                't': elapsed, 'latency_s': self.elapsed() - elapsed,
                'position_error_m': math.hypot(message.pose.pose.position.x - x,
                                               message.pose.pose.position.y - y),
                'heading_error_rad': error,
            })

        def map(self, message):
            self.maps.append(self.elapsed())
            self.latest_map = message

        def observe_global_pose(self):
            try:
                transform = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            except TransformException:
                return
            stamp = transform.header.stamp
            elapsed = (stamp.sec * 1_000_000_000 + stamp.nanosec - self.start_ns) * 1.e-9
            if not 4. <= elapsed <= 24.:
                return
            x, y, yaw = truth(elapsed)
            q = transform.transform.rotation
            measured_yaw = math.atan2(2. * (q.w * q.z + q.x * q.y),
                                      1. - 2. * (q.y * q.y + q.z * q.z))
            error = math.atan2(math.sin(measured_yaw - yaw), math.cos(measured_yaw - yaw))
            self.global_poses.append((math.hypot(transform.transform.translation.x - x,
                                                transform.transform.translation.y - y), error))

    rclpy.init()
    node, child = None, None
    child_log = log_dir / 'slam.log'
    try:
        node = Fixture()
        with child_log.open('w') as log:
            child = subprocess.Popen([
                str(args.executable_path.resolve()), '--ros-args',
                '-r', '__node:=slam_toolbox', '--params-file', str(args.params.resolve()),
            ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + args.duration
            while time.monotonic() < deadline:
                if child.poll() is not None:
                    raise RuntimeError(f'SLAM exited with {child.returncode}; see {child_log}')
                rclpy.spin_once(node, timeout_sec=.02)
            intervals = np.diff(node.maps)
            position_errors = [p['position_error_m'] for p in node.poses]
            heading_errors = [p['heading_error_rad'] for p in node.poses]
            latencies = [p['latency_s'] for p in node.poses]
            rotation_count = sum(14. < p['t'] < 20. for p in node.poses)
            dwell_count = sum(22. < p['t'] < 24. for p in node.poses)
            result = {
                'params': str(args.params.resolve()),
                'executable': str(args.executable_path.resolve()),
                'duration_s': args.duration, 'domain': args.domain,
                'synthetic_only': True, 'scan_messages': node.scans,
                'scan_match_pose_messages': len(node.poses), 'map_messages': len(node.maps),
                'rotation_scan_match_messages': rotation_count,
                'final_stationary_scan_match_messages': dwell_count,
                'median_map_interval_s': float(np.median(intervals)) if len(intervals) else None,
                'p95_map_interval_s': float(np.percentile(intervals, 95)) if len(intervals) else None,
                'position_rmse_m': float(np.sqrt(np.mean(np.square(position_errors)))) if position_errors else None,
                'heading_rmse_rad': float(np.sqrt(np.mean(np.square(heading_errors)))) if heading_errors else None,
                'global_tf_samples': len(node.global_poses),
                'global_position_rmse_m': float(np.sqrt(np.mean(np.square([p[0] for p in node.global_poses])))) if node.global_poses else None,
                'global_heading_rmse_rad': float(np.sqrt(np.mean(np.square([p[1] for p in node.global_poses])))) if node.global_poses else None,
                'p95_scan_match_latency_s': float(np.percentile(latencies, 95)) if latencies else None,
                'map_quality': wall_errors(node.latest_map) if node.latest_map else None,
                'log': str(child_log),
                **process_usage(child.pid, args.duration),
            }
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(result, indent=2) + '\n')
            print(json.dumps(result, indent=2))
            if not node.poses or not node.maps:
                raise RuntimeError('SLAM produced no poses or maps.')
            if args.require_rotation_updates and (rotation_count < 3 or dwell_count > 1):
                raise RuntimeError('Rotation updates or stationary scan gating regression.')
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=5.)
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

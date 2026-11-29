# Faster mapping and pose updates

Build and run on the desktop:

```bash
./build.sh
./run_desktop.sh
```

Stop the previous desktop launch before restarting. Keep the robot stationary
for the first 500 valid IMU samples, as before. If build dependencies are missing,
run `./install_dependencies.sh` first. The robot-side workspace is separate and
was not modified.

## Changes

| Setting | Before | Now |
| --- | --- | --- |
| Occupancy grid refresh interval | 2 seconds | 0.5 seconds |
| Minimum interval between scan processing attempts | 0.5 seconds | 0.1 seconds |
| Translation threshold | 0.5 m | 0.1 m |
| Heading threshold | 0.5 rad | 0.1 rad (5.7 degrees) |
| `/robot_pose` publication limit | 10 Hz | 30 Hz, only fresh transforms |
| Map resolution | 0.05 m | 0.05 m |

The installed SLAM Toolbox 2.6.10 has an outer scan admission check that ignores
heading, so turns in place can fail to update SLAM even with a small heading
threshold. `cc_slam/async_slam_node` fixes this path while reusing the installed
mapper, Ceres solver, loop closure, map generation and ROS services. It accepts
translation **or** rotation after the time limit, and does not continuously add
stationary scans. Karto rejection does not advance its accepted motion reference.
See [the package details](src/cc_slam/README.md) and
[the affected upstream code](https://github.com/SteveMacenski/slam_toolbox/blob/2.6.10/src/slam_toolbox_common.cpp#L462-L505).

`scan_queue_size: 1` makes the existing asynchronous TF queue behavior explicit.
IMU calibration now rejects invalid/duplicate/out-of-order samples and subtracts
integer timestamps before integrating. The existing gyro bias correction, gap
uncertainty model, EKF fusion and sensor-frame assumptions remain in use.
`/robot_pose` uses a depth-one publisher queue, retains TF timestamps and stops
repeating unchanged or excessively old/future transforms. Its rate follows
fresh TF availability; a 30 Hz timer is not 30 independent SLAM corrections/s.

## Tuning on the robot

Settings are in `src/articubot_one/config/slam.yaml`. Restart the launch after
editing. A separate file can be selected with:

```bash
./run_desktop.sh slam_params_file:=/absolute/path/to/slam.yaml
```

Faster map reconstruction and denser scan insertion use more CPU and memory.
The full occupancy grid is rebuilt from stored scans, so cost grows during a
long mapping session. If the desktop cannot keep up, first compare with
`./run_desktop.sh rviz:=false`, then increase `map_update_interval` to `1.0`.
If scan matching itself falls behind, try `minimum_time_interval: 0.2` and
`minimum_travel_distance: 0.15`. Keep both motion thresholds positive. These
changes trade update frequency for CPU headroom; do not reduce map resolution
or disable loop closure just to make the display appear faster.

The EKF already runs at 30 Hz. Wheel/IMU covariance, wheel dimensions and LiDAR
extrinsics need physical measurements; they were not guessed during this change.
The IMU code still assumes a level gyro with its Z axis aligned to `base_link`.
No software setting guarantees an accurate map with incorrect calibration,
wheel slip, scan motion distortion, or mismatched timestamps.

For a live check, source ROS and this workspace in another terminal with the
same domain and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, then inspect:

```bash
ros2 topic hz /scan
ros2 topic hz /odometry/filtered
ros2 topic hz /map
ros2 topic hz /robot_pose
ros2 run tf2_ros tf2_echo map base_link
```

Expect approximately 2 Hz map publication and up to 30 Hz local/global pose on
a machine that keeps up. Scan-matching corrections are movement-dependent.
Synchronize the robot and desktop clocks and verify the LiDAR acquisition
timestamp. Look for repeated TF extrapolation, queue-full or IMU-gap warnings.
Neither this change nor a high publication rate can remove network latency or
correct bad sensor timestamps. A fresh TF timestamp is also not proof that
upstream sensor measurements are fresh.

## Reproduce the checks

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/local_setup.bash
colcon test --packages-select cc_slam cc_imu_odometry --event-handlers console_direct+
colcon test-result --verbose

python3 tools/benchmark_slam.py \
  --params tools/fixtures/slam_before.yaml --output /tmp/slam_before.json
python3 tools/benchmark_slam.py \
  --params src/articubot_one/config/slam.yaml --output /tmp/slam_after.json \
  --executable-path install/cc_slam/lib/cc_slam/async_slam_node \
  --require-rotation-updates
```

The benchmark runs each SLAM process on loopback in a separate ROS domain. It
publishes scans and TF only, never motor commands. It includes translation,
rotation in place and stationary periods in a synthetic room with a pillar,
with a small deterministic odometry scale error. It records map intervals,
scan corrections, continuous TF error, occupied-cell distance to walls and SLAM
process CPU/RSS. The baseline configuration is preserved in
`tools/fixtures/slam_before.yaml`. The noiseless, instantaneous scans do not
model real sensor noise, Wi-Fi, wheel slip or motion distortion.

See [VALIDATION.md](VALIDATION.md) for measured results. Physical accuracy and
large-map performance still require a robot recording or measured field run.
The adapter targets SLAM Toolbox 2.6.x on Humble; rebuild and retest after an
upstream update. Bag replay can use `use_sim_time:=true`; restart the stack
between bag loops that jump the clock backwards.

# Wheel-only odometry (laptop)

Run exactly as before: `./run_desktop.sh` after `./build.sh`.

- Wheel odometry input: `/diff_cont/odom` from the Raspberry Pi.
- `cc_wheel_odometry/wheel_odom_tf.py` broadcasts `odom -> base_link` directly from the wheel odometry message, with no IMU and no EKF.
- `robot_state_publisher` provides `base_link -> base_laser`.
- SLAM remains responsible for `map -> odom`.
- `/robot_pose` continues to be generated from TF (`map -> base_link`).
- RViz and optional MATLAB now monitor `/diff_cont/odom` instead of `/odometry/filtered`.
- **Pi setting:** its diff_drive_controller must have `enable_odom_tf: false`; otherwise there would be competing TF publishers. Wheel odometry should be published on `/diff_cont/odom`.
- Both devices need consistent ROS_DOMAIN_ID, RMW implementation, and synchronized clocks.
- If replacing an existing workspace, do a clean build to prevent stale installed packages: `rm -rf build install log && ./build.sh`.

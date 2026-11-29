# Mobile-Robot

Controllers for a two-wheeled differential-drive robot, written for ROS 2 Humble:

- a **yaw controller** (heading control with a proportional law),
- a **motion controller** (path tracking with proportional laws; any path given as points `(x, y, theta)`),
- a **symbolic controller** (abstraction-based control with a transition table and a guarantee),

plus the tools to tune, test and commission them in simulation (a Python model and Gazebo) and on the real robot.

> **Next robot session (P / PI / PID comparison, camera ground truth, path tuning): [`docs/next_session.md`](docs/next_session.md), one command `bash ~/robot.sh campaign`.**
> All measured data in one page: `results/real_robot/data_summary.md`.
>
> **Team setup (run it like we do): [`docs/team_setup.md`](docs/team_setup.md).** Test day guide: `docs/test_day.md`.
>
> **Real robot, 2026-11-29 (all numbers by wheel odometry).** pi/2: 5 of 5 under 1 deg (mean 0.13, worst 0.26). Straight drives
> within 0.4 cm. 17 path runs, all completed, every final heading within 0.28 deg. Which path controller depends on the shape:
>
> | path error rms / max (cm) | square (2 runs) | triangle | rectangle | 1 m circle | figure-eight |
> | --- | --- | --- | --- | --- | --- |
> | `p_servo` | **0.45-0.56 / 1.05-1.06** | **0.50 / 0.95** | **0.43 / 0.88** | 0.23 / 0.66 (1 run) | 0.40 / 2.16 |
> | `pure_pursuit` | 0.52-0.60 / 1.23-1.69 | 0.62 / 1.63 | 0.76 / 1.99 | **0.08-0.09 / 0.17-0.27** (2) | **0.15 / 0.36** |
>
> **Corners: `p_servo`. Curves: `pure_pursuit`** (also 4-5 times faster there). Shapes marked without a count have ONE run.
> The LiDAR map, used only as a check, differed by a few centimetres (and jumped about 30 cm once while the wheels did not move):
> the odometry numbers are not physical accuracy. Report: `results/real_robot/logbook/report.html`.
>
> One unit test (symbolic: one lap) currently fails with the newly measured driving speed; see `docs/team_setup.md`.

## What is implemented

| Task | Implementation | Run |
| --- | --- | --- |
| Heading control (P law) | `yaw_controller`: `w = kp * wrap(yaw_ref - yaw)`, reference changeable at run time | `ros2 launch lab3_controllers yaw.launch.py` |
| Path tracking (P laws) | `motion_controller`: strategies `stop_turn`, `polar`, `pure_pursuit`; waypoint list or built-in circle | `ros2 launch lab3_controllers motion.launch.py` |
| Symbolic control | `symbolic_controller`: cell abstraction of the kinematic model, transition table with all successor cells, synthesized policy; 1 m-diameter circle | `ros2 launch lab3_controllers symbolic.launch.py` |
| **P controller for the real robot (recommended)** | `p_controller`: wheel-odometry feedback placed in the map frame; PD, then pulses; learns deadband, coasting time and gain. References: heading, distance, pose. Fresh simulated robots: heading 0.28 deg, distance 0.70 cm mean (not yet run on the real robot; `results/real_robot/p_controller_report.md`) | `ros2 launch lab3_controllers p_controller.launch.py` |
| Reference controller (generic) | `reference_controller`: the reference comes from a topic (`/reference` pose, `/reference_yaw` heading), the state from a topic, the coefficients are parameters (file, or live with `ros2 param set`) | `ros2 launch lab3_controllers reference.launch.py` |
| Real-robot behaviour (command deadband, slow response) | optional compensation in the shared control code: command shaping, stopping-point prediction, corrective pulses | `config:=lab_robot.yaml` / `hardware.yaml` |
| Commissioning | `tools/measure_response.py` (latency, coasting time, deadband), `tools/calibrate_odometry.py`, `tools/check_state_source.py` | see `docs/real_robot.md` |

All controllers subscribe to the robot state (`nav_msgs/Odometry`, `PoseStamped`, `Pose` or `PoseWithCovarianceStamped`, auto-detected) and publish
`geometry_msgs/Twist` (`linear.x` = v in m/s, `angular.z` = w in rad/s). They limit speed and acceleration, stop when the state goes stale (0.5 s)
and send zero commands on shutdown.

## Repository layout

```
src/cc_robot_urdf/        (simulation workspace) robot model for Gazebo (course material)
src/lab3_gazebo/          Gazebo world and launch file (course material)
src/lab3_controllers/
  lab3_controllers/   common.py (control laws), tracker.py (path/yaw state machine), compensation.py (slow-robot compensation),
                      symbolic.py (abstraction, table, synthesis),
                      yaw_controller.py, motion_controller.py, symbolic_controller.py, state_input.py
  config/             controllers.yaml (Gazebo), robust.yaml, lab_robot.yaml, hardware.yaml, symbolic_circle.npz
  launch/             yaw / motion / symbolic launch files
  test/               unit and regression tests (pytest)
  tools/              model and simulation tools, tuning, measurement, acceptance suite (run_all.sh)
pi_ws/src/             Raspberry Pi workspace (course material): articubot_one (hardware.launch.py), diffdrive_arduino, ldlidar_stl_ros2
laptop_ws/             laptop workspace (course material, the version in use): run_desktop.sh, wheel-odometry TF, SLAM, twist_mux, joystick, RViz
docs/                 controllers.md, symbolic_control.md, real_robot.md
results/              generated result tables (lab robot model, symbolic model)
```

## Requirements

- ROS 2 Humble, Gazebo Classic 11 (for the simulation tests), Python 3.10.
- Python packages for the tools and tests: `numpy`, `matplotlib`, `pytest`, `PyYAML`.
- Everything needed is in this repository. Course material is included unchanged: `src/cc_robot_urdf`, `src/lab3_gazebo` (simulation), `pi_ws/` (robot side) and `laptop_ws/` (laptop side). Licenses: Apache-2.0 / MIT, see each package.

## Build and run

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src       # only src/ (pi_ws and laptop_ws are separate workspaces)
source install/setup.bash

ros2 launch lab3_gazebo gazebo.launch.py                 # simulation; run ONE controller at a time
ros2 launch lab3_controllers yaw.launch.py
ros2 launch lab3_controllers motion.launch.py            # 0.5 m square, stop_turn
ros2 run lab3_controllers motion_controller --ros-args -p use_sim_time:=true \
    -p strategy:=pure_pursuit -p path_shape:=circle -p circle_radius:=0.5 -p relative_to_start:=true   # circle of 1 m diameter
ros2 launch lab3_controllers symbolic.launch.py
```

Presets (`config:=...` on the yaw and motion launch files):

| File | Use |
| --- | --- |
| `controllers.yaml` | Gazebo, lowest error |
| `robust.yaml` | slower or noisier motors, relaxed tolerances |
| `lab_robot.yaml` | a robot that drops small commands (|v| <= 0.04 and |w| <= 0.2) and responds slowly (coasting about 0.6 s / 1.0 s) |
| `hardware.yaml` | real robot, first run: state `/diff_cont/odom`, command `/cmd_vel_tracker`, conservative limits |

## Real robot (three parts)

```
Raspberry Pi   pi_ws/       robot driver: Arduino wheels, encoders, lidar        ros2 launch articubot_one hardware.launch.py
Laptop         laptop_ws/   robot_description, SLAM, twist_mux, joystick        ./run_desktop.sh      (set up by tools/team_setup.sh)
Laptop         this repo    OUR controllers (publish /cmd_vel_tracker)           ros2 launch lab3_controllers motion.launch.py config:=hardware.yaml use_sim_time:=false
```

Both machines: same LAN, `ROS_DOMAIN_ID=0`, `ROS_LOCALHOST_ONLY=0`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, synchronised clocks (see `laptop_ws/START_HERE.md`).
Pi build: copy `pi_ws/` to the Pi and run `colcon build --symlink-install` there. The joystick keeps priority over our controllers in `twist_mux`.
Network, firewall, CycloneDDS peers and start order that worked on the real setup: `docs/network_setup.md`. Commissioning order (measure, first motion, tests): `docs/real_robot.md`.

## Real-robot test day

```bash
bash src/lab3_controllers/tools/robot.sh guide     # connect, check, LiDAR, pi/2, identify, re-tune, paths, report
```

Paths: 15 shapes with `stop_turn`, `polar`, `pure_pursuit`, `p_servo` (+ `symbolic` on the 1 m circle); every run is logged with plots
(`tools/robot_path.py`). Tuned on a wheel-level model of the robot (`tools/robot_model.py`, turning measured, driving predicted until
identified). Simulated comparison on robot variants not used for tuning (all 75 runs of each waypoint controller finished, every final
heading under 1 deg): path error rms stop_turn 0.18, p_servo 0.27, pure_pursuit 0.32, polar 1.03 cm (`results/real_robot/paths_simulated.png`).

## Tests

```bash
cd src/lab3_controllers && PYTHONPATH=. python3 -m pytest -q test      # 132 unit and regression tests, no ROS graph needed
bash src/lab3_controllers/tools/run_all.sh                             # acceptance suite in Gazebo (strict numeric limits)
```

The acceptance suite builds the workspace in a temporary folder, runs safety tests, Gazebo bring-up, both launch files, yaw references, six
path/strategy runs, repeatability, the circle of 1 m diameter, the symbolic controller, an emulation of a deadband/slow robot, and the
measurement tool. It exits non-zero if any check fails.

## Results (simulation)

| Check | Result |
| --- | --- |
| Yaw controller, 5 references (Gazebo) | final errors within 0.3 deg |
| Square 0.5 m, `stop_turn` (Gazebo, 10 runs) | 0.78 +/- 0.03 cm, 0.55 +/- 0.02 deg |
| Circle of 1 m diameter, tangent start (Gazebo) | max distance from the circle 0.39 cm (`stop_turn`), 0.26 cm (`pure_pursuit`) |
| 14 path shapes on the model of a deadband/slow robot | path error 0.2-1.6 cm, final heading error at most 0.45 deg (earlier settings: up to 4.4 cm and 33 deg) |
| Reference controller (simulated robot, 0.15 s lag, strict limits) | pose reference 0.83 cm / 0.45 deg, yaw reference 0.23 deg, built-in target heading pi/2 0.22 deg, coefficient changes while running accepted, invalid coefficients rejected (`tools/check_reference.py`) |
| P family on the professor's robot model (slow, late, freezing map pose; wrong-robot cases included), 300 unseen validation cases | heading: PD + observer 0.26 / 0.36 / 2.31 deg (normal / stress / wrong robot) vs plain P 4.6 / 5.9 / 8.4 deg; position: PID + observer 0.15 / 0.29 / 0.58 cm vs plain P 0.46 / 0.82 / 3.95 cm (`results/real_robot/tuning_report.md`) |
| Symbolic controller | 345,888 cells; one circle inside the +-8 cm tube on the exact model (3.0 cm). The earlier Gazebo figure (7.6-7.8 cm) used the earlier goal arcs, see `docs/symbolic_control.md` |

Details: `results/lab_robot_results.md`, `results/symbolic/summary.md`.

## Limits

- On the real robot only turning has been run. Every start from rest loses about 0.08 + 0.093/|w| s: pulses shorter than that do nothing
  (`tools/robot_identify.py`). Driving is not measured yet. Odometry cannot show wheel slip or a wrong wheel separation.
- The symbolic guarantee holds for the kinematic model it was built on; it fails if the robot's response is slower than about 0.3 s.
- Gazebo itself is not an ideal plant (measured: latency 0.18 s, coasting 0.39 s forward / 0.28 s turning, a drift of about 1.3 mm/s with a zero command).

## Documentation

- `docs/controllers.md`: control laws, strategies, parameters, tools.
- `docs/symbolic_control.md`: the symbolic model, the transition table, synthesis, results.
- `docs/network_setup.md`: Pi + laptop (WSL) network, firewall, DDS config, start order.
- `docs/real_robot.md`: real-robot interface and commissioning procedure.

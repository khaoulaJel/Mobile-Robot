# Run the robot like we do

## Once on each computer
Needs Windows with WSL Ubuntu 22.04 in **mirrored networking mode** (`docs/network_setup.md`), ROS 2 Humble, and the laptop
and robot on the **same private Wi-Fi** (VPN off). In a WSL terminal:

```bash
git clone https://github.com/khaoulaJel/Mobile-Robot.git ~/Mobile-Robot
cd ~/Mobile-Robot
bash src/lab3_controllers/tools/team_setup.sh ROBOT_IP          # on the robot: hostname -I
ssh-copy-id -i ~/.ssh/robot_key.pub ROBOT_USER@ROBOT_IP         # type the robot's password in the terminal only
```

If the laptop programs do not build: `cd ~/ros2_lab_ws && ./install_dependencies.sh`, then run `team_setup.sh` again.
The robot side must have its driver built (our robot: `~/Mobile-Robot/pi_ws`, prepared by `tools/pi_setup.sh`).

## Every time
```bash
bash ~/robot.sh campaign     # the present test plan, see next_session.md
bash ~/robot.sh guide        # connect, checks, heading test, identification, drives, paths, report
```
Only ONE person drives the robot at a time. Each computer keeps its own logbook in `~/robot_logbook`.

| Command | What it does |
| --- | --- |
| `bash ~/robot.sh status` | everything running, exactly one robot visible |
| `bash ~/robot.sh reset` | restart driver and laptop programs; odometry back to zero |
| `bash ~/robot.sh pi2` | heading pi/2 six times from different angles |
| `bash ~/robot.sh turn 30` / `drive 0.3` | one turn / one straight drive |
| `bash ~/robot.sh path square --controller pure_pursuit --state odom` | one path |
| `bash ~/robot.sh path series --shapes square,circle_r50 --controllers pure_pursuit,p_servo --state odom` | compare |
| `bash ~/robot.sh results` | report with tables and plots |
| `bash ~/robot.sh clock` / `lidar` | clocks of laptop and robot / LiDAR readiness |
| `bash ~/robot.sh stop` | stop everything |

Safety: the robot does not see obstacles. Keep the floor space each test prints, watch it, keep the motor switch in reach;
Ctrl+C stops a run.

## Only our controller, next to someone else's running programs
Do NOT use `robot.sh` then (it starts and stops programs). Use their ROS domain number:

```bash
source /opt/ros/humble/setup.bash && source ~/controller_ws/install/setup.bash
export ROS_DOMAIN_ID=<their domain>
ros2 topic info /cmd_vel_tracker        # before starting: 0 publishers
ros2 run lab3_controllers p_controller --ros-args \
  --params-file ~/controller_ws/install/lab3_controllers/share/lab3_controllers/config/robot_measured_v1.yaml \
  -p map_topic:="''" -p target_yaw:=1.5708        # waits 3 s, then turns; Ctrl+C cancels
```
`-p map_topic:=/robot_pose -p map_blend:=1.0` instead of the empty map topic uses the map's heading.
A new target while it runs: `ros2 param set /p_controller target_yaw 0.0`.

## Known state (2026-11-29)
- Real results and every logged run: `results/real_robot/logbook/report.html`, `results/real_robot/paths_real_1129.png`.
- One unit test FAILS on purpose of record: with the newly measured driving speed the symbolic controller needs more than one
  lap in some simulated runs (8 of 30; all 30 finish inside the 8 cm tube, worst 7.6 cm). It has not been run on the robot.
- The settings in `config/` are calibrated for OUR robot. On another robot, identify it first.

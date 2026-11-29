# What has been measured on the real robot (2026-11-28 and 2026-11-29)

All errors are by the position the controller itself steered by (wheel odometry unless "map"). They are **not** independent
physical measurements. Raw data: `logbook/` (53 turn and drive runs, 17 path runs, pulse identifications).

## 1. How the robot moves (our robot)
| Fact | Value | From |
| --- | --- | --- |
| A turn pulse from rest loses time before it moves | about 0.4 s at 0.3 rad/s, 0.24 s at 0.6 rad/s; short pulses do nothing | 58 turn pulses, two days |
| Same-direction correcting pulses lose about 0.1 s more | fitted on one session, checked on the next | 47 correcting pulses |
| A drive pulse also loses time; fitted speed 1.15 x commanded **(from short pulses only)** | model rms 0.34 cm | 29 drive pulses |
| Turning pulses moved less on day 2 than on day 1 | e.g. 0.3 rad/s for 0.5 s: 2.06 deg then 1.43 deg | cause unknown (battery, floor?) |
| **A moving robot stops responding below about 0.05 rad/s** | motion ended at commands 0.034-0.067 (median 0.050); ignored up to 0.051 | 6 plain-P turns, one day, one battery |
| Between 0.07 and 0.3 rad/s the measured turn rate was 1.3-1.5 x the command | includes the lag while the command was falling, so it overstates the gain | same 6 turns |

## 2. Heading (our robot)
| Controller and settings | pi/2 turns under 1 deg | mean / worst error | Day |
| --- | --- | --- | --- |
| `p_controller`, v1 settings | 12/12 | 0.125 / 0.22 deg | 28 |
| `p_controller`, v1 settings (code changed since day 1) | 5/5 (plus 1/1 steered in the map frame, 0.24 deg) | 0.13 / 0.26 deg | 29 |
| plain P, gain 0.8, no minimum command, not tuned for this robot | 0/6 | 2.62 / 3.76 deg | 28 |
| first design, before the start-up fix | stopped by hand about 5 deg short of a 20 deg turn | | 28 |

All turns including set-up turns with the fixed design: day 28: 30/30 under 1 deg (worst 0.25); day 29: 12/12 (worst 0.29).
The log names day-28 settings `robot_measured.yaml`: at that time that file held the v1 values (now `robot_measured_v1.yaml`).
The newer direction-aware v2 settings have **not** had a pi/2 series on our robot.

## 3. Straight drives (our robot, day 29)
+0.2, -0.2, +0.4, -0.4 m: errors 0.38, 0.09, 0.04, 0.06 cm; 3-7 s. Two of the four were steered in the map frame.

## 4. Paths (our robot, day 29, steered by odometry; rms / max distance from the ideal path, cm)
| Shape | `p_servo` | `pure_pursuit` | `stop_turn` | `polar` |
| --- | --- | --- | --- | --- |
| square (p_servo, pursuit: 2 runs) | **0.51 / 1.06** | 0.56 / 1.46 | 0.85 / 1.50 (1) | 1.20 / 2.52 (1) |
| triangle (1) | **0.50 / 0.95** | 0.62 / 1.63 | | |
| rectangle (1) | **0.43 / 0.88** | 0.76 / 1.99 | | |
| circle 1 m (pursuit, stop-turn: 2) | 0.23 / 0.66 (1), 152 s | **0.08 / 0.22**, 28 s | 0.15 / 0.60, 106 s | |
| figure-eight (1) | 0.40 / 2.16, 114 s | **0.15 / 0.36**, 24 s | | |

All 17 completed; every final heading within 0.28 deg. Corners: `p_servo`. Curves: `pure_pursuit`.
Seen in the plots: pure pursuit weaves on the square's straight sides.

**LiDAR map as a check (not used for steering):** square `p_servo` rms 1.67 (odometry 0.56); circle `stop_turn` 2.28 and 2.04
(odometry 0.14, 0.15); one square run: the map jumped about 30 cm while the wheels moved less than 1 cm (not usable).

## 5. The professor's robot (a different robot, ROS domain 0)
Heading 0 to pi/2 by odometry: 89.77 deg (3.3 s) and 89.74 deg (9.4 s). In the map frame: 90.05 deg (turn size not recorded).
**The professor measured an error of 3 to 3.6 deg; how he measured it and the cause are not known.** An EKF and a second
`slam_toolbox` were publishing on the same domain.

## 6. Simulation study P / PI / PID (`pid_study.json`, `pid_study_lowspeed.json`) - NOT robot results
1000 trials per structure on the wheel model fitted to our robot, judged on unseen cases. At the measured low-speed limit
(about 0.056 rad/s in the model) every structure finished 100 % under 1 deg. If the limit were higher (the tuned coefficients
unchanged):

| Under 1 deg when the limit is | 0.056 | 0.10 | 0.15 | 0.20 | 0.25 rad/s |
| --- | --- | --- | --- | --- | --- |
| P | 100 % | 100 % | 95 % | 69 % | 39 % |
| P or PD + minimum command | 100 % | 30-55 % | 0-3 % | 0 % | 0 % |
| PI + minimum command | 100 % | 100 % | 100 % | 99 % | 97 % |
| PID + minimum command | 100 % | 100 % | 100 % | 100 % | 94 % |
| PD + pulses (with or without learning) | 100 % | 100 % | 100 % | 100 % | 100 % (its pulses are above all these limits) |

Reading: **the integral term is what keeps continuous control accurate if the robot's weak-command limit rises.** The model's
low-speed behaviour rests on the single measurement in section 1: only runs on the robot can rank the controllers.

## 7. Not yet known
Physical accuracy (no independent measurement); wheel diameter / spacing error; effect of battery level; P, PI, PID on the
robot; the v2 settings in a series on our robot; paths with more than 1-2 runs; the symbolic controller on the robot.

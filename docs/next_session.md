# Next robot session: the P-controller campaign

**One command:** `bash ~/robot.sh campaign` (Enter = do, `s` = skip, `b` = back, a number = jump, `q` = quit; progress is kept).
Nothing moves without a further Enter. Ctrl+C or the motor switch stops a run. The robot does not see obstacles.

## Before you leave home (no robot needed)
1. Print the 5 pages of `docs/markers_A4.pdf` (remake: `bash ~/robot.sh camera sheets <folder>`), every page at **100 % ("actual size")**.
   On each page the bar must be exactly as long as a bank card.
2. Prepare **4 identical supports** (boxes, cups, books) exactly as tall as the top of the robot where the robot marker
   will lie, and something to hold the phone high above the floor, looking down.

## Bring
Pi power (5 V, 3 A) and cable, charged motor batteries (two charges if possible, label them A and B), hotspot or the lab
Wi-Fi your Pi knows, the 5 printed pages, 4 supports, phone + holder, tape to fix the robot marker.

## Space
Heading tests: 50 cm free around the robot. Calibration squares: 1.0 x 1.0 m. Final paths: up to 1.5 x 1.5 m.
The phone must see the whole area and all five markers.

## Steps, time and what counts as success
| # | Step (campaign number) | Moves | Time | Success |
| --- | --- | --- | --- | --- |
| 1 | Connect, hardware, status (1-3) | no | 5 min | exactly 1 odometry publisher |
| 2 | **A.** P / PI / PID / PD+pulses, same pi/2 turns, shuffled (4) | turns | ~18 min | 48 runs, none aborted |
| 3 | Decision (5) | no | 1 min | a winner, or "PROVISIONAL" = run the tied ones again |
| 4 | **B.** Same comparison, other battery charge (6) | turns | ~18 min | pooled table; the winner still qualifies |
| 5 | **C1.** Markers: film 10 s still, check (7) | no | 10 min | "usable as a reference" |
| 6 | **C2.** 3 x square + 3 x square_cw, filmed (8) | yes | 20 min | 6 films copied, each checked |
| 7 | **C3.** Wheel calibration (9) | no | 5 min | "APPLY" only if held-out runs improve; otherwise change nothing |
| 8 | **D1.** Pure-pursuit look-ahead 0.06 / 0.10 / 0.14 m on the square (10) | yes | 8 min | all complete |
| 9 | **D2.** p_servo vs pure_pursuit, 5 shapes (11); do it 3 times for a winner | yes | 12 min each | 3+ completed runs per controller and shape |
| 10 | Decision, report, backup, stop (12-13) | no | 3 min | `report.html`, `decision.txt`, zip |

Steps 2-4 answer **which heading controller**. Steps 5-7 answer **how far the odometry is from reality**. Steps 8-9 answer
**which path controller**. If time is short, do 1-3, then 5-7.

## The rules (fixed now, before the runs)
- Heading: a candidate qualifies with at least 6 pi/2 turns, none aborted, **all under 1 deg**. Then smallest **worst** error;
  within 0.10 deg = tied, then smallest mean (within 0.05 = tied), then fastest. A tie is reported as PROVISIONAL.
- A `TIMEOUT` is a completed turn that never reached the controller's own stop condition (the tuned plain P does this in
  simulation when it ends just outside its tolerance): it counts with its error. Mention it when reporting.
- Paths: a winner only with **3 or more** completed runs of at least two controllers on that shape.
- Odometry numbers are never presented as physical accuracy. Physical claims need the camera (or another reference).

## Camera: how to film (steps 5-6)
Marker 10 flat on top of the robot. Markers 0-3 flat on the 4 supports around the area, **at the same height** (the tool
checks this: it rejects the film if the robot marker does not measure 100 mm). Do not move them while filming. 30 fps,
lock focus. For every run: start filming, wait 3 s with the robot still, run, wait until it stops, stop filming. Copy the
films into the logbook's `films/` folder (the guide prints the path) and type the file name when asked.
To check one run against its film afterwards:
`bash ~/robot.sh camera compare <film> <logbook>/runs/pathNNN_trace.csv`

## Wheel corrections (only if step 7 says APPLY, on OUR robot only)
It prints three lines (`wheel_separation_multiplier`, `left_wheel_radius_multiplier`, `right_wheel_radius_multiplier`) for
the `diff_cont` section of the robot's `hardware_controllers.yaml`. Back that file up first, apply, rebuild the Pi
workspace, restart the driver, then film new squares to confirm. Never on the professor's robot without asking.

## What has been checked on the laptop, and what has not
Checked: the comparison command through the real ROS programs on a simulated copy of the robot; the camera tool on
rendered films with a known true motion; the decision rules. Not checked: any of this with the real robot, a real phone
film (lens distortion, light, motion blur), or the printed pages.

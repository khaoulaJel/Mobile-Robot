# Robot test logbook

error, overshoot and hand_error are in deg for turns and cm for drives. "error" is what the robot's own sensors say;
"hand_error" is from the floor marks or tape. All coefficients of each run: logbook.csv and runs/.

| run | session | controller | time | test | asked | unit | topic | sent | frame | status | error | overshoot | time_s | hand_error | changed | note |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 |  | p_controller | 13:14:52 | turn | 20 | deg | /reference_yaw | 0.5624 | odom | ABORTED: stopped by the operator | +4.78 | 0.00 | 32.0 |  |  |  |
| 2 | 1128-133612 | p_controller | 13:36:34 | heading | 0 | deg | /reference_yaw | 0.0000 | odom | ARRIVED | -0.24 | 0.00 | 9.7 |  |  | setup |
| 3 | 1128-133612 | p_controller | 13:36:52 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.08 | 0.08 | 3.6 |  |  | pi/2 |
| 4 | 1128-133612 | p_controller | 13:37:06 | heading | 180 | deg | /reference_yaw | 3.1416 | odom | ARRIVED | -0.17 | 0.17 | 3.5 |  |  | setup |
| 5 | 1128-133612 | p_controller | 13:37:24 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | +0.02 | 0.02 | 3.5 |  |  | pi/2 |
| 6 | 1128-133612 | p_controller | 13:37:43 | heading | 45 | deg | /reference_yaw | 0.7854 | odom | ARRIVED | -0.08 | 0.55 | 8.4 |  |  | setup |
| 7 | 1128-133612 | p_controller | 13:38:00 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | +0.19 | 0.40 | 2.8 |  |  | pi/2 |
| 8 | 1128-133612 | p_controller | 13:38:12 | heading | 135 | deg | /reference_yaw | 2.3562 | odom | ARRIVED | +0.01 | 0.00 | 1.6 |  |  | setup |
| 9 | 1128-133612 | p_controller | 13:38:29 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.12 | 0.00 | 2.7 |  |  | pi/2 |
| 10 | 1128-133612 | p_controller | 13:38:44 | heading | -30 | deg | /reference_yaw | -0.5236 | odom | ARRIVED | -0.15 | 0.00 | 3.0 |  |  | setup |
| 11 | 1128-133612 | p_controller | 13:38:58 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.05 | 0.05 | 3.0 |  |  | pi/2 |
| 12 | 1128-133612 | p_controller | 13:39:14 | heading | 150 | deg | /reference_yaw | 2.6180 | odom | ARRIVED | -0.25 | 0.32 | 1.9 |  |  | setup |
| 13 | 1128-133612 | p_controller | 13:39:28 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.15 | 0.00 | 2.9 |  |  | pi/2 |
| 14 | 1128-134041 | p_controller | 13:41:01 | heading | 0 | deg | /reference_yaw | 0.0000 | odom | ARRIVED | -0.24 | 0.00 | 4.8 |  |  | setup |
| 15 | 1128-134041 | p_controller | 13:41:16 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | +0.16 | 0.00 | 4.5 |  |  | pi/2 |
| 16 | 1128-134041 | p_controller | 13:41:34 | heading | 180 | deg | /reference_yaw | 3.1416 | odom | ARRIVED | -0.13 | 0.62 | 3.5 |  |  | setup |
| 17 | 1128-134041 | p_controller | 13:41:47 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.22 | 0.00 | 2.3 |  |  | pi/2 |
| 18 | 1128-134041 | p_controller | 13:42:03 | heading | 45 | deg | /reference_yaw | 0.7854 | odom | ARRIVED | -0.08 | 0.00 | 2.6 |  |  | setup |
| 19 | 1128-134041 | p_controller | 13:42:16 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | +0.19 | 0.00 | 1.6 |  |  | pi/2 |
| 20 | 1128-134041 | p_controller | 13:42:28 | heading | 135 | deg | /reference_yaw | 2.3562 | odom | ARRIVED | +0.01 | 0.06 | 1.6 |  |  | setup |
| 21 | 1128-134041 | p_controller | 13:42:44 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.15 | 0.00 | 1.6 |  |  | pi/2 |
| 22 | 1128-134041 | p_controller | 13:42:59 | heading | -30 | deg | /reference_yaw | -0.5236 | odom | ARRIVED | -0.25 | 0.00 | 3.9 |  |  | setup |
| 23 | 1128-134041 | p_controller | 13:43:15 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.19 | 0.19 | 2.9 |  |  | pi/2 |
| 24 | 1128-134041 | p_controller | 13:43:29 | heading | 150 | deg | /reference_yaw | 2.6180 | odom | ARRIVED | +0.24 | 0.00 | 1.8 |  |  | setup |
| 25 | 1128-134041 | p_controller | 13:43:54 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.01 | 0.40 | 10.4 |  |  | pi/2 |
| 26 | 1128-134041 | p_controller | 13:44:12 | heading | 0 | deg | /reference_yaw | 0.0000 | odom | ARRIVED | +0.24 | 1.05 | 7.1 |  |  | setup |
| 27 | 1128-134041 | plain P | 13:44:31 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | STUCK | +3.76 | 0.00 | 4.3 |  |  | pi/2 |
| 28 | 1128-134041 | p_controller | 13:44:46 | heading | 180 | deg | /reference_yaw | 3.1416 | odom | ARRIVED | +0.11 | 0.48 | 4.7 |  |  | setup |
| 29 | 1128-134041 | plain P | 13:45:05 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | STUCK | -3.12 | 0.00 | 4.4 |  |  | pi/2 |
| 30 | 1128-134041 | p_controller | 13:45:18 | heading | 45 | deg | /reference_yaw | 0.7854 | odom | ARRIVED | -0.18 | 0.00 | 1.7 |  |  | setup |
| 31 | 1128-134041 | plain P | 13:45:36 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | STUCK | +2.43 | 0.00 | 3.8 |  |  | pi/2 |
| 32 | 1128-134041 | p_controller | 13:45:50 | heading | 135 | deg | /reference_yaw | 2.3562 | odom | ARRIVED | -0.16 | 0.76 | 2.7 |  |  | setup |
| 33 | 1128-134041 | plain P | 13:46:08 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | STUCK | -2.04 | 0.00 | 3.3 |  |  | pi/2 |
| 34 | 1128-134041 | p_controller | 13:46:26 | heading | -30 | deg | /reference_yaw | -0.5236 | odom | ARRIVED | -0.04 | 0.00 | 6.7 |  |  | setup |
| 35 | 1128-134041 | plain P | 13:46:47 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | SETTLED | +1.45 | 0.00 | 6.0 |  |  | pi/2 |
| 36 | 1128-134041 | p_controller | 13:47:02 | heading | 150 | deg | /reference_yaw | 2.6180 | odom | ARRIVED | +0.17 | 0.56 | 4.1 |  |  | setup |
| 37 | 1128-134041 | plain P | 13:47:19 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | STUCK | -2.91 | 0.00 | 4.8 |  |  | pi/2 |
| 38 | 1129-115424 | p_controller | 11:54:53 | heading | 0 | deg | /reference_yaw | 0.0000 | odom | ARRIVED | -0.14 | 0.00 |  |  |  | setup |
| 39 | 1129-115424 | p_controller | 11:55:08 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.15 | 0.15 | 2.4 |  |  | pi/2 |
| 40 | 1129-115424 | p_controller | 11:55:29 | heading | 180 | deg | /reference_yaw | 3.1416 | odom | ARRIVED | +0.08 | 0.00 | 7.1 |  |  | setup |
| 41 | 1129-115424 | p_controller | 11:55:43 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.22 | 0.00 | 2.5 |  |  | pi/2 |
| 42 | 1129-115424 | p_controller | 11:56:02 | heading | 45 | deg | /reference_yaw | 0.7854 | odom | ARRIVED | +0.24 | 0.55 | 4.0 |  |  | setup |
| 43 | 1129-115424 | p_controller | 11:56:46 | heading | 90 | deg | /reference_yaw | 1.5708 | map | ARRIVED | +0.24 | 0.00 | 6.7 |  |  | pi/2 |
| 44 | 1129-115424 | p_controller | 11:57:00 | heading | 135 | deg | /reference_yaw | 2.3562 | odom | ARRIVED | -0.23 | 0.23 | 2.2 |  |  | setup |
| 45 | 1129-115424 | p_controller | 11:57:16 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | +0.02 | 0.06 | 1.7 |  |  | pi/2 |
| 46 | 1129-115424 | p_controller | 11:57:35 | heading | -30 | deg | /reference_yaw | -0.5236 | odom | ARRIVED | -0.29 | 0.00 | 6.6 |  |  | setup |
| 47 | 1129-115424 | p_controller | 11:57:53 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.01 | 0.01 | 3.0 |  |  | pi/2 |
| 48 | 1129-115424 | p_controller | 11:58:07 | heading | 150 | deg | /reference_yaw | 2.6180 | odom | ARRIVED | -0.14 | 0.28 | 3.0 |  |  | setup |
| 49 | 1129-115424 | p_controller | 11:58:24 | heading | 90 | deg | /reference_yaw | 1.5708 | odom | ARRIVED | -0.26 | 0.00 | 2.8 |  |  | pi/2 |
| 50 |  | p_controller | 12:10:18 | drive | 0.2 | m | /reference_x | 0.2000 | map | ARRIVED | -0.38 | 0.91 | 5.4 |  |  |  |
| 51 |  | p_controller | 12:11:03 | drive | -0.2 | m | /reference_x | -0.2000 | odom | ARRIVED | -0.09 | 0.00 | 3.3 |  |  |  |
| 52 |  | p_controller | 12:11:55 | drive | 0.4 | m | /reference_x | 0.4000 | odom | ARRIVED | -0.04 | 0.48 | 7.2 |  |  |  |
| 53 |  | p_controller | 12:13:44 | drive | -0.4 | m | /reference_x | -0.4000 | map | ARRIVED | -0.06 | 0.00 | 4.3 |  |  |  |

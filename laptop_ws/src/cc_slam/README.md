# CC SLAM adapter for ROS 2 Humble

`ros2 run cc_slam async_slam_node --ros-args --params-file <slam.yaml>`
uses the installed SLAM Toolbox mapper, Ceres solver, TF interfaces, services,
and map generation. Its node name remains `slam_toolbox`, so the existing
parameter file and services apply.

SLAM Toolbox 2.6.10 rejects scans in its outer admission check until the robot
translates, even when it rotates more than `minimum_travel_heading`. This small
subclass replaces only that admission path. A new scan is eligible after the
configured time interval and either the translation or wrapped heading threshold.
The first scan of a session bypasses motion/throttle checks. Pausing blocks all
new measurements, including the first. Loading a pose graph resets admission
state on the next valid scan. Karto retains its own validation and motion checks;
rejected insertions do not advance the last accepted pose, but do consume the
minimum processing interval. Stationary scans do not continuously grow the graph.
Distance and heading thresholds must both be positive.

The original latest scan header is retained for upstream map-to-odom TF
publication. The adapter does not alter timestamps, scan matching, occupancy
resolution, or loop closure. Map publication still reconstructs the map from all
stored scans; lowering its interval increases CPU work on large maps.

This package deliberately targets SLAM Toolbox's **2.6.x Humble protected C++
API** and is tested against 2.6.10. Rebuild and validate after upgrading that
dependency. It is not compatible with the newer lifecycle-node API. It replaces
the mapping executable only, not localization/lifelong variants.

Build and test:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select cc_slam --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --packages-select cc_slam --event-handlers console_direct+
colcon test-result --test-result-base build/cc_slam
```

Upstream attribution: SLAM Toolbox by Steve Macenski and contributors, with
copyright credits including Simbe Robotics and Samsung Research America,
distributed under LGPL. This adapter is LGPL-2.1-or-later. Its callback is a new
implementation using the upstream extension API:

- https://github.com/SteveMacenski/slam_toolbox/blob/2.6.10/src/slam_toolbox_async.cpp
- https://github.com/SteveMacenski/slam_toolbox/blob/2.6.10/src/slam_toolbox_common.cpp
- https://github.com/SteveMacenski/slam_toolbox/blob/2.6.10/lib/karto_sdk/src/Mapper.cpp

#!/bin/bash
set -e
sudo apt-get update
sudo apt-get install -y build-essential libeigen3-dev libboost-serialization-dev python3-colcon-common-extensions python3-matplotlib python3-numpy ros-humble-rmw-cyclonedds-cpp ros-humble-slam-toolbox ros-humble-joy ros-humble-teleop-twist-joy ros-humble-twist-mux ros-humble-rviz2 ros-humble-xacro ros-humble-diagnostic-updater

# Repair a missing shared library even if apt records this package as installed.
sudo apt-get install -y --reinstall ros-humble-diagnostic-updater

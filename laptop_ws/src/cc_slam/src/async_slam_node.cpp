// SPDX-License-Identifier: LGPL-2.1-or-later
// Uses SLAM Toolbox's Humble extension API; see README.md for upstream credits.
#include <sys/resource.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <memory>
#include <stdexcept>

#include "cc_slam/motion_gate.hpp"
#include "slam_toolbox/slam_toolbox_async.hpp"

namespace cc_slam
{
class AsyncSlam : public slam_toolbox::AsynchronousSlamToolbox
{
public:
  explicit AsyncSlam(const rclcpp::NodeOptions & options)
  : slam_toolbox::AsynchronousSlamToolbox(options)
  {
    const auto requested_stack = declare_parameter<std::int64_t>("stack_size_to_use", 40000000);
    if (requested_stack <= 0) {
      throw std::invalid_argument("stack_size_to_use must be positive");
    }
    rlimit limits;
    if (getrlimit(RLIMIT_STACK, &limits) == 0) {
      const auto requested = static_cast<rlim_t>(requested_stack);
      if (limits.rlim_cur < requested) {
        limits.rlim_cur = std::min(requested, limits.rlim_max);
        if (setrlimit(RLIMIT_STACK, &limits) != 0) {
          RCLCPP_WARN(get_logger(), "Could not raise stack limit: %s", std::strerror(errno));
        }
      }
    }
  }

  void configure() override
  {
    slam_toolbox::AsynchronousSlamToolbox::configure();
    // Read the ROS value in radians: Karto's heading getter returns degrees.
    gate_ = std::make_unique<MotionGate>(
      minimum_time_interval_.nanoseconds(),
      get_parameter("minimum_travel_distance").as_double(),
      get_parameter("minimum_travel_heading").as_double(), throttle_scans_);
    RCLCPP_INFO(get_logger(), "Rotation-aware asynchronous scan admission enabled");
  }

protected:
  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override
  {
    // Preserve upstream TF publication semantics even when this scan is gated.
    scan_header = scan->header;

    karto::Pose2 odom_pose;
    if (!pose_helper_->getOdomPose(odom_pose, scan->header.stamp)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Scan has no odometry transform");
      return;
    }
    auto * laser = getLaser(scan);
    if (laser == nullptr) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Scan has no usable laser transform");
      return;
    }

    // deserializePoseGraphCallback sets this flag when changing sessions.
    if (first_measurement_) {
      gate_->reset();
      first_measurement_ = false;
    }
    if (isPaused(slam_toolbox::NEW_MEASUREMENTS)) {
      return;
    }
    const ScanPose sample{
      rclcpp::Time(scan->header.stamp).nanoseconds(), odom_pose.GetX(),
      odom_pose.GetY(), odom_pose.GetHeading()};
    if (gate_->consider(sample) && addScan(laser, scan, odom_pose) != nullptr) {
      gate_->accepted(sample);
    }
  }

private:
  std::unique_ptr<MotionGate> gate_;
};
}  // namespace cc_slam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<cc_slam::AsyncSlam> node;
  try {
    node = std::make_shared<cc_slam::AsyncSlam>(rclcpp::NodeOptions());
    node->configure();
    node->loadPoseGraphByParams();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("cc_slam"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

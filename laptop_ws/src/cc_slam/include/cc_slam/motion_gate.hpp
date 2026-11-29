// SPDX-License-Identifier: LGPL-2.1-or-later
#ifndef CC_SLAM__MOTION_GATE_HPP_
#define CC_SLAM__MOTION_GATE_HPP_

#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace cc_slam
{
struct ScanPose
{
  std::int64_t stamp_ns;
  double x;
  double y;
  double heading;
};

// Admission state is per node. A mapper rejection consumes processing time,
// but must not move the reference pose away from the last inserted scan.
class MotionGate
{
public:
  MotionGate(std::int64_t interval_ns, double distance, double heading, int throttle)
  : interval_ns_(interval_ns), distance_(distance), heading_(heading), throttle_(throttle)
  {
    if (interval_ns < 0 || !std::isfinite(distance) || distance <= 0.0 ||
      !std::isfinite(heading) || heading <= 0.0 || throttle <= 0)
    {
      throw std::invalid_argument("Scan interval must be nonnegative; motion thresholds and throttle must be positive");
    }
  }

  void reset()
  {
    last_attempt_.reset();
    last_accepted_.reset();
    scan_count_ = 0;
  }

  bool consider(const ScanPose & sample)
  {
    if (sample.stamp_ns < 0 || !std::isfinite(sample.x) || !std::isfinite(sample.y) ||
      !std::isfinite(sample.heading))
    {
      return false;
    }
    ++scan_count_;
    if (last_attempt_ && (sample.stamp_ns <= *last_attempt_ ||
      sample.stamp_ns - *last_attempt_ < interval_ns_))
    {
      return false;
    }
    if (last_accepted_) {
      if (scan_count_ % static_cast<std::uint64_t>(throttle_) != 0) {
        return false;
      }
      const double dx = sample.x - last_accepted_->x;
      const double dy = sample.y - last_accepted_->y;
      const double delta = sample.heading - last_accepted_->heading;
      const double angle = std::abs(std::atan2(std::sin(delta), std::cos(delta)));
      if (dx * dx + dy * dy < distance_ * distance_ && angle < heading_) {
        return false;
      }
    }
    last_attempt_ = sample.stamp_ns;
    return true;
  }

  void accepted(const ScanPose & sample)
  {
    last_accepted_ = sample;
  }

private:
  std::int64_t interval_ns_;
  double distance_;
  double heading_;
  int throttle_;
  std::uint64_t scan_count_{0};
  std::optional<std::int64_t> last_attempt_;
  std::optional<ScanPose> last_accepted_;
};
}  // namespace cc_slam
#endif  // CC_SLAM__MOTION_GATE_HPP_

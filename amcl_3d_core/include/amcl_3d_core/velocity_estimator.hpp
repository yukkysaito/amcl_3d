#pragma once

#include <deque>
#include <utility>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Body twist of the localizer's own estimates, for a platform without odometry (or without a
/// gyro): a constant velocity model. The twist moves the pose of about `window` seconds ago to the
/// newest one; a longer window averages out more of the estimate's jitter but follows
/// accelerations later.
class VelocityEstimator
{
public:
  explicit VelocityEstimator(double window = 0.3);

  /// Adds the estimate at `stamp`; ignored unless after the newest one.
  void add(const Time & stamp, const Pose & pose);
  /// Zero until two estimates.
  Twist twist() const;
  void reset() { poses_.clear(); }

private:
  int64_t window_;  // [ns]
  /// Oldest: the newest one at least window_ before the newest.
  std::deque<std::pair<Time, Pose>> poses_;
};

}  // namespace amcl_3d

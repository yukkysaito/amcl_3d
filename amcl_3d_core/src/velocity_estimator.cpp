#include "amcl_3d_core/velocity_estimator.hpp"

#include <cmath>
#include <stdexcept>

#include "amcl_3d_core/motion_model/twist_motion_model.hpp"

namespace amcl_3d
{
VelocityEstimator::VelocityEstimator(double window)
: window_(static_cast<int64_t>(std::llround(window * 1e9)))
{
  if (!(window > 0.0)) {
    throw std::invalid_argument("VelocityEstimator: window must be positive");
  }
}

void VelocityEstimator::add(const Time & stamp, const Pose & pose)
{
  if (!poses_.empty() && !(poses_.back().first < stamp)) {
    return;
  }
  poses_.emplace_back(stamp, pose);
  while (poses_.size() > 2 && stamp.nanoseconds - poses_[1].first.nanoseconds >= window_) {
    poses_.pop_front();
  }
}

Twist VelocityEstimator::twist() const
{
  if (poses_.size() < 2) {
    return Twist{};
  }
  const auto & [from_stamp, from] = poses_.front();
  const auto & [to_stamp, to] = poses_.back();
  return TwistMotionModel::twistBetween(from, to, to_stamp - from_stamp);
}

}  // namespace amcl_3d

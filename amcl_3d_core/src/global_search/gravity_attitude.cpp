#include "amcl_3d_core/global_search/gravity_attitude.hpp"

#include <cmath>
#include <stdexcept>

namespace amcl_3d
{
GravityAttitude::GravityAttitude(double time_constant) : time_constant_(time_constant)
{
  if (!(time_constant_ > 0.0)) {
    throw std::invalid_argument("GravityAttitude: time_constant must be positive");
  }
}

void GravityAttitude::add(
  const Eigen::Vector3d & specific_force, const Twist & twist, const Time & stamp)
{
  if (!specific_force.allFinite() || !twist.linear.allFinite() || !twist.angular.allFinite()) {
    return;
  }
  if (!velocity_) {
    // the first one only starts the differentiation of the velocity
    velocity_ = twist.linear;
    stamp_ = stamp;
    return;
  }
  if (!(stamp_ < stamp)) {
    return;
  }
  // acceleration of the base: the change of the velocity plus its rotation with the base
  const double dt = stamp - stamp_;
  const Eigen::Vector3d acceleration =
    (twist.linear - *velocity_) / dt + twist.angular.cross(twist.linear);
  const Eigen::Vector3d reaction = specific_force - acceleration;
  if (!mean_) {
    mean_ = reaction;
  } else {
    const double alpha = 1.0 - std::exp(-dt / time_constant_);
    *mean_ += alpha * (reaction - *mean_);
  }
  velocity_ = twist.linear;
  stamp_ = stamp;
}

std::optional<Eigen::Quaterniond> GravityAttitude::attitude() const
{
  if (!mean_ || mean_->norm() < 1e-6) {
    return std::nullopt;
  }
  // the rotation that turns the measured "up" into the z axis, without yaw: roll and pitch
  const Eigen::Vector3d up = mean_->normalized();
  const double roll = std::atan2(up.y(), up.z());
  const double pitch = std::atan2(-up.x(), std::hypot(up.y(), up.z()));
  return Eigen::Quaterniond(
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
}

Eigen::Quaterniond attitudeOf(const Eigen::Quaterniond & orientation)
{
  const Eigen::Vector3d heading = orientation * Eigen::Vector3d::UnitX();
  const double yaw = std::atan2(heading.y(), heading.x());
  return (Eigen::Quaterniond(Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ())) * orientation)
    .normalized();
}

}  // namespace amcl_3d

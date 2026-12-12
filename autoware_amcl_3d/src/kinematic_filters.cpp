#include "autoware_amcl_3d/kinematic_filters.hpp"

#include <algorithm>
#include <cmath>

namespace autoware_amcl_3d
{
namespace
{
// as twist2accel
constexpr double kMinDt = 1.0e-3;               // [s]
constexpr double kLinearAccelVariance = 1.0;    // [(m/s^2)^2]
constexpr double kAngularAccelVariance = 0.05;  // [(rad/s^2)^2]
}  // namespace

bool isStopped(const geometry_msgs::msg::Twist & twist, double vx_threshold, double wz_threshold)
{
  return std::abs(twist.linear.x) < vx_threshold && std::abs(twist.angular.z) < wz_threshold;
}

AccelerationEstimator::AccelerationEstimator(double lowpass_gain)
: linear_x_(lowpass_gain),
  linear_y_(lowpass_gain),
  linear_z_(lowpass_gain),
  angular_x_(lowpass_gain),
  angular_y_(lowpass_gain),
  angular_z_(lowpass_gain)
{
}

geometry_msgs::msg::AccelWithCovarianceStamped AccelerationEstimator::estimate(
  const geometry_msgs::msg::Twist & twist, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::AccelWithCovarianceStamped msg;
  msg.header.stamp = stamp;
  if (previous_) {
    const double dt = std::max((stamp - previous_->stamp).seconds(), kMinDt);
    const geometry_msgs::msg::Twist & prev = previous_->twist;
    auto & accel = msg.accel.accel;
    accel.linear.x = linear_x_.filter((twist.linear.x - prev.linear.x) / dt);
    accel.linear.y = linear_y_.filter((twist.linear.y - prev.linear.y) / dt);
    accel.linear.z = linear_z_.filter((twist.linear.z - prev.linear.z) / dt);
    accel.angular.x = angular_x_.filter((twist.angular.x - prev.angular.x) / dt);
    accel.angular.y = angular_y_.filter((twist.angular.y - prev.angular.y) / dt);
    accel.angular.z = angular_z_.filter((twist.angular.z - prev.angular.z) / dt);
  }
  for (size_t i = 0; i < 3; ++i) {
    msg.accel.covariance[i * 7] = kLinearAccelVariance;
    msg.accel.covariance[(i + 3) * 7] = kAngularAccelVariance;
  }
  previous_ = Sample{twist, stamp};
  return msg;
}

void AccelerationEstimator::reset()
{
  previous_.reset();
  for (auto * filter :
       {&linear_x_, &linear_y_, &linear_z_, &angular_x_, &angular_y_, &angular_z_}) {
    filter->reset();
  }
}

}  // namespace autoware_amcl_3d

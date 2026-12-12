// What Autoware's stop_filter and twist2accel do to the fused odometry, applied here to the
// localizer's output: Autoware's planning and control expect /localization/kinematic_state with a
// zero twist at standstill and /localization/acceleration from it.
#pragma once

#include <autoware/signal_processing/lowpass_filter_1d.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <optional>
#include <rclcpp/time.hpp>

namespace autoware_amcl_3d
{
/// stop_filter: whether the base stands still, |vx| below `vx_threshold` [m/s] and |wz| below
/// `wz_threshold` [rad/s].
bool isStopped(const geometry_msgs::msg::Twist & twist, double vx_threshold, double wz_threshold);

/// twist2accel: the acceleration as the difference of consecutive twists, each axis low-pass
/// filtered with `lowpass_gain` (0: none, closer to 1: smoother), with twist2accel's fixed
/// covariance.
class AccelerationEstimator
{
public:
  explicit AccelerationEstimator(double lowpass_gain);

  /// Zero for the first twist (and after reset()).
  geometry_msgs::msg::AccelWithCovarianceStamped estimate(
    const geometry_msgs::msg::Twist & twist, const rclcpp::Time & stamp);
  void reset();

private:
  struct Sample
  {
    geometry_msgs::msg::Twist twist;
    rclcpp::Time stamp;
  };
  std::optional<Sample> previous_;
  autoware::signal_processing::LowpassFilter1d linear_x_, linear_y_, linear_z_;
  autoware::signal_processing::LowpassFilter1d angular_x_, angular_y_, angular_z_;
};

}  // namespace autoware_amcl_3d

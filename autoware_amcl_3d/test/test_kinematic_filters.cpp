#include <gtest/gtest.h>

#include "autoware_amcl_3d/kinematic_filters.hpp"

namespace autoware_amcl_3d
{
namespace
{
geometry_msgs::msg::Twist twist(double vx, double wz)
{
  geometry_msgs::msg::Twist t;
  t.linear.x = vx;
  t.angular.z = wz;
  return t;
}

rclcpp::Time seconds(double s) { return rclcpp::Time(static_cast<int64_t>(s * 1e9)); }
}  // namespace

TEST(IsStopped, BelowBothThresholds)
{
  EXPECT_TRUE(isStopped(twist(0.05, -0.01), 0.1, 0.02));
  EXPECT_FALSE(isStopped(twist(-0.2, 0.0), 0.1, 0.02));
  EXPECT_FALSE(isStopped(twist(0.0, 0.05), 0.1, 0.02));
}

TEST(AccelerationEstimator, DifferencesTheTwistsThroughTheLowPass)
{
  AccelerationEstimator estimator(0.5);
  EXPECT_DOUBLE_EQ(estimator.estimate(twist(1.0, 0.0), seconds(1.0)).accel.accel.linear.x, 0.0);
  // the first difference passes as is, then half of each new one
  EXPECT_NEAR(estimator.estimate(twist(1.1, 0.2), seconds(1.1)).accel.accel.linear.x, 1.0, 1e-9);
  const auto accel = estimator.estimate(twist(1.1, 0.2), seconds(1.2));
  EXPECT_NEAR(accel.accel.accel.linear.x, 0.5, 1e-9);
  EXPECT_NEAR(accel.accel.accel.angular.z, 1.0, 1e-9);
  EXPECT_DOUBLE_EQ(accel.accel.covariance[0], 1.0);
  EXPECT_DOUBLE_EQ(accel.accel.covariance[35], 0.05);

  estimator.reset();
  EXPECT_DOUBLE_EQ(estimator.estimate(twist(5.0, 0.0), seconds(2.0)).accel.accel.linear.x, 0.0);
}

}  // namespace autoware_amcl_3d

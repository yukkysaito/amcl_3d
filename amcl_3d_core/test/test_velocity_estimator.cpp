#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/motion_model/twist_motion_model.hpp"
#include "amcl_3d_core/velocity_estimator.hpp"

namespace amcl_3d
{
namespace
{
Time seconds(double s) { return Time::fromSeconds(s); }
}  // namespace

TEST(VelocityEstimator, RecoversTheTwistOfAConstantMotion)
{
  Twist truth;
  truth.linear = Eigen::Vector3d(2.0, 0.1, 0.0);
  truth.angular = Eigen::Vector3d(0.0, 0.0, 0.3);
  VelocityEstimator estimator(0.3);
  EXPECT_EQ(estimator.twist().linear, Eigen::Vector3d::Zero());  // until two estimates
  Pose pose;
  pose.orientation = expMap(Eigen::Vector3d(0.0, 0.0, 1.0));
  for (int i = 0; i <= 10; ++i) {
    estimator.add(seconds(0.1 * i), pose);
    pose = TwistMotionModel::integrate(pose, truth, 0.1);
  }
  EXPECT_LT((estimator.twist().linear - truth.linear).norm(), 1e-9);
  EXPECT_LT((estimator.twist().angular - truth.angular).norm(), 1e-9);
}

TEST(VelocityEstimator, AveragesOverTheWindow)
{
  // a 0.03 m jump at the newest estimate: over 0.3 s, a 0.1 m/s error instead of 0.3 m/s
  VelocityEstimator estimator(0.3);
  Pose pose;
  for (int i = 0; i <= 5; ++i) {
    pose.position.x() = 1.0 * 0.1 * i + (i == 5 ? 0.03 : 0.0);
    estimator.add(seconds(0.1 * i), pose);
  }
  EXPECT_NEAR(estimator.twist().linear.x(), 1.0 + 0.1, 1e-9);
}

TEST(VelocityEstimator, IgnoresOutOfOrderEstimatesAndResets)
{
  VelocityEstimator estimator(0.3);
  Pose pose;
  estimator.add(seconds(1.0), pose);
  pose.position.x() = 1.0;
  estimator.add(seconds(2.0), pose);
  pose.position.x() = 100.0;
  estimator.add(seconds(1.5), pose);  // a delayed measurement
  EXPECT_NEAR(estimator.twist().linear.x(), 1.0, 1e-9);
  estimator.reset();
  EXPECT_EQ(estimator.twist().linear, Eigen::Vector3d::Zero());
  EXPECT_THROW(VelocityEstimator(0.0), std::invalid_argument);
}

}  // namespace amcl_3d

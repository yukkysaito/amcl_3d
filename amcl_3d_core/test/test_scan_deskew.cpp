#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "amcl_3d_core/scan_deskew.hpp"

namespace amcl_3d
{
namespace
{
Time seconds(double s) { return Time{static_cast<int64_t>(std::llround(s * 1e9))}; }

TwistHistory constantTwist(const Eigen::Vector3d & linear, const Eigen::Vector3d & angular)
{
  TwistHistory twists;
  Twist twist;
  twist.linear = linear;
  twist.angular = angular;
  twists.insert(seconds(0.0), twist);
  return twists;
}

Eigen::Vector3d at(const PointCloud & cloud, size_t i)
{
  return Eigen::Vector3d(cloud[i].x, cloud[i].y, cloud[i].z);
}

PointCloud cloudOf(const std::vector<Eigen::Vector3d> & points)
{
  PointCloud cloud;
  for (const auto & p : points) {
    cloud.push_back(pcl::PointXYZ(
      static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())));
  }
  return cloud;
}
}  // namespace

TEST(DeskewScan, MovesPointsSeenLaterByTheTranslationSinceTheStamp)
{
  // driving forward at 10 m/s: a wall 10 m ahead at the stamp is 9.5 m ahead 0.05 s later
  const TwistHistory twists = constantTwist({10.0, 0.0, 0.0}, Eigen::Vector3d::Zero());
  const PointCloud scan = cloudOf({{9.5, 1.0, 0.0}, {10.0, -1.0, 0.0}, {10.5, 0.0, 0.0}});
  const PointCloud deskewed =
    deskewScan(scan, {0.05f, 0.0f, -0.05f}, seconds(1.0), twists, Eigen::Vector3d::Zero());
  ASSERT_EQ(deskewed.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(at(deskewed, i).x(), 10.0, 1e-4) << i;
  }
  EXPECT_NEAR(at(deskewed, 0).y(), 1.0, 1e-4);
}

TEST(DeskewScan, RotatesPointsSeenLaterByTheTurnSinceTheStamp)
{
  // turning left at 1 rad/s: after 0.1 s a point straight ahead is seen 0.1 rad to the right
  const TwistHistory twists = constantTwist(Eigen::Vector3d::Zero(), {0.0, 0.0, 1.0});
  const Eigen::Vector3d seen(10.0 * std::cos(-0.1), 10.0 * std::sin(-0.1), 0.5);
  const PointCloud deskewed =
    deskewScan(cloudOf({seen}), {0.1f}, seconds(1.0), twists, Eigen::Vector3d::Zero());
  EXPECT_LT((at(deskewed, 0) - Eigen::Vector3d(10.0, 0.0, 0.5)).norm(), 1e-3);
}

TEST(DeskewScan, SubtractsTheAngularVelocityBias)
{
  // the gyro reads 1 rad/s, all of it bias: the base does not turn
  const TwistHistory twists = constantTwist(Eigen::Vector3d::Zero(), {0.0, 0.0, 1.0});
  const PointCloud scan = cloudOf({{10.0, 0.0, 0.0}});
  const PointCloud deskewed =
    deskewScan(scan, {0.1f}, seconds(1.0), twists, Eigen::Vector3d(0.0, 0.0, 1.0));
  EXPECT_LT((at(deskewed, 0) - at(scan, 0)).norm(), 1e-6);
}

TEST(DeskewScan, FollowsTheTwistsWithinTheSweep)
{
  // still until 1.05 s, then 10 m/s: a point seen at 1.1 s moved by 0.5 m
  TwistHistory twists;
  twists.insert(seconds(0.0), Twist{});
  Twist forward;
  forward.linear.x() = 10.0;
  twists.insert(seconds(1.05), forward);
  const PointCloud deskewed = deskewScan(
    cloudOf({{10.0, 0.0, 0.0}, {10.0, 0.0, 0.0}}), {0.03f, 0.1f}, seconds(1.0), twists,
    Eigen::Vector3d::Zero());
  EXPECT_NEAR(at(deskewed, 0).x(), 10.0, 1e-4);
  EXPECT_NEAR(at(deskewed, 1).x(), 10.5, 1e-3);
}

TEST(DeskewScan, RejectsTimesThatDoNotMatchThePoints)
{
  const TwistHistory twists = constantTwist(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  EXPECT_THROW(
    deskewScan(cloudOf({{1.0, 0.0, 0.0}}), {}, seconds(1.0), twists, Eigen::Vector3d::Zero()),
    std::invalid_argument);
}

}  // namespace amcl_3d

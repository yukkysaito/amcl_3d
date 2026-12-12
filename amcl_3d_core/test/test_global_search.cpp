#include <gtest/gtest.h>

#include <memory>
#include <random>
#include <vector>

#include "amcl_3d_core/global_search/branch_and_bound_search.hpp"
#include "amcl_3d_core/global_search/gravity_attitude.hpp"
#include "amcl_3d_core/global_search/multi_resolution_voxel_map.hpp"
#include "amcl_3d_core/global_search/search_relocalization.hpp"
#include "amcl_3d_core/pose_sampler/mixture_pose_sampler.hpp"
#include "amcl_3d_core/scan_filter.hpp"
#include "test_utils.hpp"

namespace amcl_3d
{
namespace
{
using test::angleDifference;
using test::makeRoomMap;
using test::makeScan;
using test::yawOf;
using test::yawQuaternion;

PointCloud randomCloud(size_t size, double extent, std::mt19937 & rng)
{
  std::uniform_real_distribution<double> coordinate(-extent, extent);
  PointCloud cloud;
  for (size_t i = 0; i < size; ++i) {
    cloud.push_back(pcl::PointXYZ(
      static_cast<float>(coordinate(rng)), static_cast<float>(coordinate(rng)),
      static_cast<float>(coordinate(rng))));
  }
  return cloud;
}

/// Points of `points` that fall into occupied voxels of `level` after adding `translation` [voxels
/// of the level].
int count(
  const MultiResolutionVoxelMap & map, const std::vector<Eigen::Vector3d> & points, size_t level,
  const Eigen::Vector3i & translation)
{
  int n = 0;
  for (const Eigen::Vector3d & p : points) {
    const Eigen::Vector3i v = (p / map.voxelSize(level)).array().floor().cast<int>();
    n += map.occupied(level, v + translation) ? 1 : 0;
  }
  return n;
}
}  // namespace

TEST(MultiResolutionVoxelMap, EveryLevelBoundsTheFinerTranslations)
{
  std::mt19937 rng(3);
  MultiResolutionVoxelMap::Params params;
  params.resolution = 0.5;
  params.level_num = 4;
  const MultiResolutionVoxelMap map(randomCloud(300, 6.0, rng), params);
  std::vector<Eigen::Vector3d> points;
  for (const auto & p : randomCloud(60, 6.0, rng)) {
    points.emplace_back(p.x, p.y, p.z);
  }
  std::uniform_int_distribution<int> cell(-3, 3);
  for (int trial = 0; trial < 200; ++trial) {
    const size_t level = 1 + static_cast<size_t>(trial % 3);
    const Eigen::Vector3i node(cell(rng), cell(rng), cell(rng));
    const int bound = count(map, points, level, node);
    const int width = 1 << level;
    int best = 0;
    for (int x = 0; x < width; ++x) {
      for (int y = 0; y < width; ++y) {
        for (int z = 0; z < width; ++z) {
          best = std::max(best, count(map, points, 0, width * node + Eigen::Vector3i(x, y, z)));
        }
      }
    }
    ASSERT_GE(bound, best) << "level " << level << " node " << node.transpose();
  }
}

TEST(MultiResolutionVoxelMap, RejectsAnEmptyMap)
{
  EXPECT_THROW(MultiResolutionVoxelMap(PointCloud(), {}), std::invalid_argument);
}

class BranchAndBoundSearchTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    map_ = makeRoomMap(0.1);
    MultiResolutionVoxelMap::Params params;
    params.resolution = 0.2;
    params.level_num = 5;
    voxels_ = std::make_shared<MultiResolutionVoxelMap>(*map_, params);
    truth_.position = Eigen::Vector3d(3.1, 2.3, 0.0);
    truth_.orientation = yawQuaternion(2.0);
  }

  PointCloud::Ptr map_;
  std::shared_ptr<MultiResolutionVoxelMap> voxels_;
  Pose truth_;
};

TEST_F(BranchAndBoundSearchTest, FindsTheScanAnywhereInTheMapWithAnyYaw)
{
  const BranchAndBoundSearch search(voxels_, BranchAndBoundSearch::Params{});
  const auto result = search.search(
    *makeScan(*map_, truth_), Eigen::Quaterniond::Identity(),
    SearchRegion::around(Eigen::Vector3d(4.0, 2.5, 0.0), 5.0, 0.5));
  ASSERT_FALSE(result.candidates.empty());
  const PoseCandidate & best = result.candidates.front();
  EXPECT_LT((best.pose.position - truth_.position).norm(), 0.25);
  EXPECT_LT(angleDifference(yawOf(best.pose.orientation), 2.0), 0.05);
  EXPECT_GT(best.score, 0.8);  // grid and yaw steps put some points into neighboring voxels
  for (size_t i = 1; i < result.candidates.size(); ++i) {
    EXPECT_LE(result.candidates[i].score, result.candidates[i - 1].score);
  }
  EXPECT_FALSE(result.timed_out);
}

TEST_F(BranchAndBoundSearchTest, KeepsTheGivenAttitude)
{
  // a scan pitched by 0.1 rad: the attitude levels it, and the candidates carry it
  const Eigen::Quaterniond attitude(Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitY()));
  Pose tilted = truth_;
  tilted.orientation = truth_.orientation * attitude;
  const BranchAndBoundSearch search(voxels_, BranchAndBoundSearch::Params{});
  const auto result = search.search(
    *makeScan(*map_, tilted), attitude,
    SearchRegion::around(Eigen::Vector3d(4.0, 2.5, 0.0), 5.0, 0.5));
  ASSERT_FALSE(result.candidates.empty());
  const Pose & best = result.candidates.front().pose;
  EXPECT_LT((best.position - truth_.position).norm(), 0.25);
  EXPECT_LT(best.orientation.angularDistance(tilted.orientation), 0.05);
}

TEST_F(BranchAndBoundSearchTest, ReturnsTheBestScoreOfAnExhaustiveSearch)
{
  BranchAndBoundSearch::Params params;
  params.yaw_step = 0.25;
  params.max_candidate_num = 1;
  params.min_score = 0.0;
  params.max_point_num = 100000;  // not thinned
  const BranchAndBoundSearch search(voxels_, params);
  const PointCloud scan = *makeScan(*map_, truth_);
  // bounds off the grid: no leaf on the border
  SearchRegion region = SearchRegion::around(Eigen::Vector3d(3.05, 2.45, 0.05), 0.8, 0.2);
  region.min_yaw = 1.5;
  region.max_yaw = 2.5;
  const auto result = search.search(scan, Eigen::Quaterniond::Identity(), region);
  ASSERT_EQ(result.candidates.size(), 1u);

  // every leaf: translations on the 0.2 m grid within the region, the same yaws
  ScanFilter::Params filter;
  filter.voxel_size = 0.2;
  const std::vector<Eigen::Vector3d> points = ScanFilter(filter).apply(scan);
  int best = 0;
  for (int yaw = 0; yaw < static_cast<int>(result.yaw_num); ++yaw) {
    const Eigen::Matrix3d rotation = yawQuaternion(1.5 + 0.25 * yaw).matrix();
    std::vector<Eigen::Vector3d> rotated;
    for (const auto & p : points) {
      rotated.push_back(rotation * p);
    }
    const Eigen::Vector3i first = (region.positions.min() / 0.2).array().ceil().cast<int>();
    const Eigen::Vector3i last = (region.positions.max() / 0.2).array().floor().cast<int>();
    for (int x = first.x(); x <= last.x(); ++x) {
      for (int y = first.y(); y <= last.y(); ++y) {
        for (int z = first.z(); z <= last.z(); ++z) {
          best = std::max(best, count(*voxels_, rotated, 0, Eigen::Vector3i(x, y, z)));
        }
      }
    }
  }
  EXPECT_NEAR(
    result.candidates.front().score, static_cast<double>(best) / static_cast<double>(points.size()),
    1e-9);
}

TEST_F(BranchAndBoundSearchTest, ReturnsDistinctCandidatesAboveTheMinimumScore)
{
  BranchAndBoundSearch::Params params;
  params.min_score = 0.3;
  params.max_candidate_num = 4;
  const BranchAndBoundSearch search(voxels_, params);
  const auto result = search.search(
    *makeScan(*map_, truth_), Eigen::Quaterniond::Identity(),
    SearchRegion::around(Eigen::Vector3d(4.0, 2.5, 0.0), 5.0, 0.5));
  ASSERT_GE(result.candidates.size(), 2u);
  for (size_t i = 0; i < result.candidates.size(); ++i) {
    EXPECT_GE(result.candidates[i].score, 0.3);
    for (size_t j = 0; j < i; ++j) {
      const Pose & a = result.candidates[i].pose;
      const Pose & b = result.candidates[j].pose;
      EXPECT_TRUE(
        (a.position - b.position).head<2>().norm() >= params.min_candidate_distance ||
        angleDifference(yawOf(a.orientation), yawOf(b.orientation)) >= params.min_candidate_yaw);
    }
  }

  params.min_score = 1.01;  // nothing scores more than all points
  EXPECT_TRUE(BranchAndBoundSearch(voxels_, params)
                .search(
                  *makeScan(*map_, truth_), Eigen::Quaterniond::Identity(),
                  SearchRegion::around(Eigen::Vector3d(4.0, 2.5, 0.0), 5.0, 0.5))
                .candidates.empty());
}

TEST_F(BranchAndBoundSearchTest, ScoresAPoseAsItScoresTheCandidates)
{
  const BranchAndBoundSearch search(voxels_, BranchAndBoundSearch::Params{});
  const PointCloud scan = *makeScan(*map_, truth_);
  const auto result = search.search(
    scan, Eigen::Quaterniond::Identity(),
    SearchRegion::around(Eigen::Vector3d(4.0, 2.5, 0.0), 5.0, 0.5));
  ASSERT_FALSE(result.candidates.empty());
  const PoseCandidate & best = result.candidates.front();
  EXPECT_NEAR(search.score(scan, best.pose), best.score, 1e-9);
  // the truth, off the grid, scores as its best grid neighbor; a pose 1 m off much worse
  Pose truth_yaw = truth_;
  truth_yaw.orientation = best.pose.orientation;
  EXPECT_NEAR(search.score(scan, truth_yaw), best.score, 1e-9);
  Pose off = truth_;
  off.position.x() += 1.0;
  EXPECT_LT(search.score(scan, off), 0.7);
}

TEST_F(BranchAndBoundSearchTest, AGivenMinimumScoreOverridesTheParameter)
{
  const BranchAndBoundSearch search(voxels_, BranchAndBoundSearch::Params{});
  const PointCloud scan = *makeScan(*map_, truth_);
  const SearchRegion region = SearchRegion::around(Eigen::Vector3d(4.0, 2.5, 0.0), 5.0, 0.5);
  EXPECT_FALSE(search.search(scan, Eigen::Quaterniond::Identity(), region, 0.5).candidates.empty());
  EXPECT_TRUE(search.search(scan, Eigen::Quaterniond::Identity(), region, 1.01).candidates.empty());
  // a lower one does not lower Params::min_score
  BranchAndBoundSearch::Params strict;
  strict.min_score = 1.01;
  EXPECT_TRUE(BranchAndBoundSearch(voxels_, strict)
                .search(scan, Eigen::Quaterniond::Identity(), region, 0.1)
                .candidates.empty());
}

TEST(SearchRelocalization, SearchesAfterPoorScansInARowAtMostEveryInterval)
{
  SearchRelocalization::Params params;
  params.suspect_inlier_ratio = 0.5;
  params.poor_scan_num = 3;
  params.search_interval = 10.0;
  SearchRelocalization relocalization(params);
  auto at = [](double seconds) { return Time::fromSeconds(seconds); };
  EXPECT_FALSE(relocalization.addScan(0.2, at(0.0)));
  EXPECT_FALSE(relocalization.addScan(0.2, at(0.1)));
  EXPECT_FALSE(relocalization.addScan(0.8, at(0.2)));  // a good scan starts the count again
  EXPECT_FALSE(relocalization.addScan(std::nullopt, at(0.3)));  // unknown: ignored
  EXPECT_FALSE(relocalization.addScan(0.2, at(0.4)));
  EXPECT_FALSE(relocalization.addScan(0.2, at(0.5)));
  EXPECT_TRUE(relocalization.addScan(0.2, at(0.6)));
  // not again before the interval
  for (double t = 0.7; t < 10.5; t += 0.1) {
    EXPECT_FALSE(relocalization.addScan(0.2, at(t))) << t;
  }
  EXPECT_TRUE(relocalization.addScan(0.2, at(10.7)));
  // a clock that jumped back does not wait for the interval
  relocalization.reset();
  EXPECT_FALSE(relocalization.addScan(0.2, at(1.0)));
  EXPECT_FALSE(relocalization.addScan(0.2, at(1.1)));
  EXPECT_TRUE(relocalization.addScan(0.2, at(1.2)));
  EXPECT_THROW(SearchRelocalization(SearchRelocalization::Params{1.5}), std::invalid_argument);
}

TEST(SearchRelocalization, SearchesAroundTheEstimateWithinTheYawRange)
{
  SearchRelocalization::Params params;
  params.radius = 10.0;
  params.half_height = 2.0;
  params.yaw_range = 0.5;
  Pose estimate;
  estimate.position = Eigen::Vector3d(100.0, 50.0, 3.0);
  estimate.orientation = yawQuaternion(3.0);
  const SearchRegion region = SearchRelocalization(params).region(estimate);
  EXPECT_TRUE(region.positions.min().isApprox(Eigen::Vector3d(90.0, 40.0, 1.0)));
  EXPECT_TRUE(region.positions.max().isApprox(Eigen::Vector3d(110.0, 60.0, 5.0)));
  EXPECT_NEAR(region.min_yaw, 2.5, 1e-9);
  EXPECT_NEAR(region.max_yaw, 3.5, 1e-9);
  params.yaw_range = M_PI;
  const SearchRegion all = SearchRelocalization(params).region(estimate);
  EXPECT_DOUBLE_EQ(all.max_yaw - all.min_yaw, 2.0 * M_PI);
}

TEST(SearchRelocalization, RestartsAroundTheCandidatesMovedOnAndTheEstimate)
{
  SearchRelocalization::Params params;
  params.estimate_weight = 0.5;
  params.min_score_gain = 0.1;
  const SearchRelocalization relocalization(params);
  EXPECT_DOUBLE_EQ(relocalization.minCandidateScore(0.4), 0.5);

  // searched when the estimate was at the origin heading +x; since, it drove 2 m forward and
  // turned by 0.1 rad
  Pose searched;
  PoseWithCovariance estimate;
  estimate.pose.position = Eigen::Vector3d(2.0, 0.0, 0.0);
  estimate.pose.orientation = yawQuaternion(0.1);
  estimate.covariance = Matrix6d::Identity() * 0.01;
  // the candidate: 5 m to the left, heading +y
  PoseCandidate candidate;
  candidate.pose.position = Eigen::Vector3d(0.0, 5.0, 0.0);
  candidate.pose.orientation = yawQuaternion(M_PI / 2.0);
  candidate.score = 0.7;
  const auto components = relocalization.restartComponents({candidate}, searched, estimate);
  ASSERT_EQ(components.size(), 2u);
  // the same motion in the candidate's frame: 2 m along +y, turned by 0.1 rad
  EXPECT_TRUE(components[0].mean.position.isApprox(Eigen::Vector3d(0.0, 7.0, 0.0)));
  EXPECT_NEAR(yawOf(components[0].mean.orientation), M_PI / 2.0 + 0.1, 1e-9);
  EXPECT_DOUBLE_EQ(components[0].weight, 0.5);
  EXPECT_TRUE(components[1].mean.position.isApprox(estimate.pose.position));
  EXPECT_TRUE(components[1].covariance.isApprox(estimate.covariance));
  EXPECT_DOUBLE_EQ(components[1].weight, 0.5);
  EXPECT_THROW(relocalization.restartComponents({}, searched, estimate), std::invalid_argument);
}

TEST(GravityAttitude, LevelsTheBaseWithTheAveragedGravity)
{
  const Eigen::Quaterniond orientation = yawQuaternion(1.0) *
                                         Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY()) *
                                         Eigen::AngleAxisd(-0.03, Eigen::Vector3d::UnitX());
  const Eigen::Vector3d up = orientation.conjugate() * Eigen::Vector3d(0.0, 0.0, 9.81);
  GravityAttitude gravity(1.0);
  EXPECT_FALSE(gravity.attitude());
  std::mt19937 rng(1);
  std::normal_distribution<double> vibration(0.0, 0.5);
  for (int i = 0; i < 1000; ++i) {
    gravity.add(
      up + Eigen::Vector3d(vibration(rng), vibration(rng), vibration(rng)),
      Time::fromSeconds(0.01 * i));
  }
  ASSERT_TRUE(gravity.attitude());
  EXPECT_LT(gravity.attitude()->angularDistance(attitudeOf(orientation)), 0.005);
  // the attitude has no yaw: with the yaw it is the orientation
  EXPECT_LT((yawQuaternion(1.0) * attitudeOf(orientation)).angularDistance(orientation), 1e-9);
}

TEST(GravityAttitude, RemovesTheAccelerationOfTheTwist)
{
  // braking at 1 m/s^2 in a left turn (0.1 rad/s at 10 m/s: 1 m/s^2 to the left), level: without
  // the twist the "up" would lean by ~6 degrees each way
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  GravityAttitude with_twist(1.0);
  GravityAttitude without(1.0);
  for (int i = 0; i < 300; ++i) {
    Twist twist;
    twist.linear.x() = 10.0 - 0.01 * i;  // 100 Hz
    twist.angular.z() = 0.1;
    const Eigen::Vector3d acceleration(-1.0, twist.linear.x() * 0.1, 0.0);
    const Eigen::Vector3d specific_force = acceleration + Eigen::Vector3d(0.0, 0.0, 9.81);
    with_twist.add(specific_force, twist, Time::fromSeconds(0.01 * i));
    without.add(specific_force, Time::fromSeconds(0.01 * i));
  }
  EXPECT_LT(with_twist.attitude()->angularDistance(level), 0.002);
  EXPECT_GT(without.attitude()->angularDistance(level), 0.1);
}

TEST(MixturePoseSampler, DrawsAroundEveryMeanByWeight)
{
  Pose a;
  Pose b;
  b.position = Eigen::Vector3d(10.0, 0.0, 0.0);
  const Matrix6d tight = (Vector6d() << 0.01, 0.01, 0.01, 1e-4, 1e-4, 1e-4).finished().asDiagonal();
  const MixturePoseSampler sampler({{a, tight, 1.0}, {b, tight, 3.0}});
  RandomGenerator rng(1);
  int near_a = 0;
  int near_b = 0;
  for (int i = 0; i < 4000; ++i) {
    const Pose pose = sampler.sample(rng);
    near_a += (pose.position - a.position).norm() < 0.5 ? 1 : 0;
    near_b += (pose.position - b.position).norm() < 0.5 ? 1 : 0;
  }
  EXPECT_EQ(near_a + near_b, 4000);
  EXPECT_NEAR(near_a, 1000, 100);
  EXPECT_THROW(MixturePoseSampler({}), std::invalid_argument);
  EXPECT_THROW(MixturePoseSampler({{a, tight, 0.0}}), std::invalid_argument);
}

}  // namespace amcl_3d

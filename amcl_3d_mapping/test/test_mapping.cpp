#include <gtest/gtest.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "amcl_3d_core/map/cuda_distance_field_map.hpp"
#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/pcd_io.hpp"
#include "amcl_3d_mapping/lidar_odometry.hpp"
#include "amcl_3d_mapping/loop_closure.hpp"
#include "amcl_3d_mapping/map_change.hpp"
#include "amcl_3d_mapping/map_database.hpp"
#include "amcl_3d_mapping/map_matching.hpp"
#include "amcl_3d_mapping/map_quality.hpp"
#include "amcl_3d_mapping/pose_graph.hpp"
#include "amcl_3d_mapping/scan_registration.hpp"
#include "amcl_3d_mapping/submap_optimization.hpp"
#include "amcl_3d_mapping/submap_store.hpp"
#include "amcl_3d_mapping/tile_map.hpp"
#include "amcl_3d_mapping/voxel_moments_map.hpp"

using amcl_3d::Pose;
using amcl_3d::Vector6d;
namespace mapping = amcl_3d::mapping;

namespace
{
/// Points on a floor (z = 0) and walls, in the map frame. Without `structure` only a corridor
/// along x: the floor and two walls at y = +-4, which leave x unconstrained.
std::vector<Eigen::Vector3d> scene(bool structure, double spacing = 0.1)
{
  std::vector<Eigen::Vector3d> points;
  std::mt19937 random(1);
  std::normal_distribution<double> noise(0.0, 0.01);
  for (double x = -20.0; x <= 20.0; x += spacing) {
    for (double y = -4.0; y <= 4.0; y += spacing) {
      points.emplace_back(x, y, noise(random));
    }
    for (double z = 0.0; z <= 3.0; z += spacing) {
      points.emplace_back(x, -4.0 + noise(random), z);
      points.emplace_back(x, 4.0 + noise(random), z);
    }
  }
  if (structure) {
    for (double y = -4.0; y <= 4.0; y += spacing) {  // a wall across at x = 15
      for (double z = 0.0; z <= 3.0; z += spacing) {
        points.emplace_back(15.0 + noise(random), y, z);
      }
    }
    for (double x = -3.0; x <= -1.0; x += spacing) {  // a box
      for (double z = 0.0; z <= 1.5; z += spacing) {
        points.emplace_back(x, 1.0 + noise(random), z);
        points.emplace_back(x, 2.5 + noise(random), z);
      }
    }
  }
  return points;
}

/// `points` (map frame) within `range` of `pose` along x, seen from `pose`: body frame.
std::vector<Eigen::Vector3f> observe(
  const std::vector<Eigen::Vector3d> & points, const Pose & pose, double range = 1e9)
{
  std::vector<Eigen::Vector3f> body;
  for (size_t i = 0; i < points.size(); i += 3) {  // a subset, not the map's points
    if (std::abs(points[i].x() - pose.position.x()) <= range) {
      body.push_back((pose.orientation.conjugate() * (points[i] - pose.position)).cast<float>());
    }
  }
  return body;
}

Pose makePose(double x, double y, double z, double yaw)
{
  Pose pose;
  pose.position = Eigen::Vector3d(x, y, z);
  pose.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  return pose;
}

double angle(const Pose & a, const Pose & b)
{
  return amcl_3d::localDifference(a, b).tail<3>().norm();
}
}  // namespace

TEST(VoxelMomentsMap, RemovingPointsRestoresTheDistributions)
{
  mapping::VoxelMomentsMap map(mapping::VoxelMomentsMap::Params{});
  const auto floor = scene(false, 0.2);
  std::vector<Eigen::Vector3d> extra;
  for (int i = 0; i < 200; ++i) {
    extra.emplace_back(0.05 * i, 0.3, 1.0);
  }
  map.add(floor);
  std::vector<mapping::VoxelMomentsMap::Distribution> before, after;
  std::vector<Eigen::Vector3i> voxels_before, voxels_after;
  map.distributions(before, voxels_before);
  map.add(extra);
  map.remove(extra);
  map.distributions(after, voxels_after);
  ASSERT_EQ(before.size(), after.size());
  for (size_t i = 0; i < before.size(); ++i) {
    const auto found = std::find(voxels_after.begin(), voxels_after.end(), voxels_before[i]);
    ASSERT_NE(found, voxels_after.end());
    const auto & b = after[static_cast<size_t>(found - voxels_after.begin())];
    EXPECT_EQ(before[i].point_num, b.point_num);
    EXPECT_LT((before[i].mean - b.mean).norm(), 1e-9);
    EXPECT_LT((before[i].covariance - b.covariance).norm(), 1e-9);
  }
  map.remove(floor);
  EXPECT_EQ(map.voxelNum(), 0u);
}

TEST(VoxelMomentsMap, DistributionOfAVoxel)
{
  mapping::VoxelMomentsMap::Params params;
  params.resolution = 2.0;
  mapping::VoxelMomentsMap map(params);
  // a 1 m square at z = 0.5 in the voxel [0, 2)^3
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 10; ++i) {
    for (int j = 0; j <= 10; ++j) {
      points.emplace_back(0.5 + 0.1 * i, 0.5 + 0.1 * j, 0.5);
    }
  }
  map.add(points);
  std::vector<mapping::VoxelMomentsMap::Distribution> distributions;
  std::vector<Eigen::Vector3i> voxels;
  map.distributions(distributions, voxels);
  ASSERT_EQ(distributions.size(), 1u);
  EXPECT_LT((distributions[0].mean - Eigen::Vector3d(1.0, 1.0, 0.5)).norm(), 1e-12);
  EXPECT_NEAR(distributions[0].covariance(0, 0), 0.1, 1e-9);  // variance of 0.5 + 0.1 * {0..10}
  EXPECT_NEAR(distributions[0].covariance(2, 2), 0.0, 1e-12);
}

namespace
{
mapping::ScanRegistration::Result alignScene(
  mapping::ScanRegistration::Backend backend, bool structure, const Pose & truth,
  const Pose & initial, const mapping::ScanRegistration::Prior * prior)
{
  const auto points = scene(structure);
  mapping::VoxelMomentsMap map(mapping::VoxelMomentsMap::Params{});
  map.add(points);
  mapping::ScanRegistration::Params params;
  params.backend = backend;
  mapping::ScanRegistration registration(params);
  registration.setTarget(map, truth.position);
  // sampled apart from the map's points (else their grid pins the pose), the corridor's ends out
  // of sight
  const auto scan = scene(structure, 0.137);
  return registration.align(observe(scan, truth, structure ? 1e9 : 10.0), initial, prior);
}
}  // namespace

TEST(ScanRegistration, RecoversAnOffset)
{
  const Pose truth = makePose(1.0, 0.5, 1.8, 0.3);
  const Pose initial = makePose(1.3, 0.3, 1.85, 0.3 + 0.03);
  const auto result =
    alignScene(mapping::ScanRegistration::Backend::kCpu, true, truth, initial, nullptr);
  EXPECT_TRUE(result.converged);
  EXPECT_LT((result.pose.position - truth.position).norm(), 0.01);
  EXPECT_LT(angle(result.pose, truth), 0.001);
  EXPECT_GT(result.inlier_ratio, 0.95);
}

TEST(ScanRegistration, UnconstrainedDirectionFollowsThePrior)
{
  // a corridor along x: the scan fixes y, z and the rotation, the prior x
  const Pose truth = makePose(0.0, 0.0, 1.8, 0.0);
  mapping::ScanRegistration::Prior prior;
  prior.mean = makePose(0.4, 0.2, 1.8, 0.02);
  Vector6d variance;
  variance << 0.1, 0.1, 0.1, 0.01, 0.01, 0.01;
  variance = variance.cwiseAbs2();
  prior.information = variance.cwiseInverse().asDiagonal();
  const auto result =
    alignScene(mapping::ScanRegistration::Backend::kCpu, false, truth, prior.mean, &prior);
  EXPECT_NEAR(result.pose.position.x(), 0.4, 0.02);
  EXPECT_NEAR(result.pose.position.y(), 0.0, 0.01);
  EXPECT_LT(angle(result.pose, truth), 0.001);
  // the information shows the unconstrained direction
  const Eigen::Matrix3d block = result.information.topLeftCorner<3, 3>();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> translation(block);
  EXPECT_LT(translation.eigenvalues()(0), 1e-2 * translation.eigenvalues()(2));
}

#ifdef AMCL3D_TEST_WITH_CUDA
TEST(ScanRegistration, CudaMatchesCpu)
{
  if (!amcl_3d::CudaDistanceFieldMap::available()) {
    GTEST_SKIP() << "no CUDA device";
  }
  const Pose truth = makePose(1.0, 0.5, 1.8, 0.3);
  const Pose initial = makePose(1.3, 0.3, 1.85, 0.3 + 0.03);
  const auto cpu =
    alignScene(mapping::ScanRegistration::Backend::kCpu, true, truth, initial, nullptr);
  const auto gpu =
    alignScene(mapping::ScanRegistration::Backend::kCuda, true, truth, initial, nullptr);
  EXPECT_LT((cpu.pose.position - gpu.pose.position).norm(), 1e-3);
  EXPECT_LT(angle(cpu.pose, gpu.pose), 1e-4);
  EXPECT_NEAR(cpu.inlier_ratio, gpu.inlier_ratio, 1e-3);
  EXPECT_LT((cpu.information - gpu.information).norm(), 1e-3 * cpu.information.norm());
}
#endif

TEST(LidarOdometry, FollowsAMotion)
{
  const auto points = scene(true);
  mapping::LidarOdometry::Params params;
  params.scan_filter.min_range = 0.0;
  params.scan_filter.voxel_size = 0.2;
  mapping::LidarOdometry odometry(params);
  const Pose start = makePose(-5.0, 0.0, 1.8, 0.0);
  odometry.setInitialPose(start);
  auto cloud = [&](const Pose & pose) {
    amcl_3d::PointCloud scan;
    for (const auto & p : observe(points, pose)) {
      scan.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
    }
    return scan;
  };
  odometry.process(cloud(start), Pose{});
  Pose truth = start;
  for (int k = 0; k < 20; ++k) {  // 0.5 m per scan, the odometry 10 % short
    const Pose motion = makePose(0.5, 0.0, 0.0, 0.005);
    truth = amcl_3d::compose(truth, motion);
    const auto estimate = odometry.process(cloud(truth), makePose(0.45, 0.0, 0.0, 0.005));
    EXPECT_LT((estimate.pose.position - truth.position).norm(), 0.02)
      << k << " " << (estimate.pose.position - truth.position).transpose() << " it "
      << estimate.iterations << " in " << estimate.inlier_ratio << " n " << estimate.point_num;
  }
}

TEST(SubmapStore, WritesTheTileMap)
{
  const std::string directory =
    (std::filesystem::temp_directory_path() / "amcl_3d_test_submap_store").string();
  std::filesystem::remove_all(directory);
  const Eigen::Vector3d origin(80000.0, 40000.0, 0.0);
  {
    mapping::SubmapWriter::Params params;
    params.length = 5.0;
    params.min_range = 0.0;
    mapping::SubmapWriter writer(params, directory + "/submaps", origin);
    for (int k = 0; k < 12; ++k) {  // 1 m apart: 3 submaps (5 m each)
      const Pose pose = makePose(static_cast<double>(k), 0.0, 0.0, 0.0);
      amcl_3d::PointCloud scan;
      scan.push_back(pcl::PointXYZ(10.0f, 3.0f, 0.0f));  // the same map point from every pose
      scan.back().x -= static_cast<float>(k);
      writer.add(1000 + k, pose, scan);
    }
    writer.finish();
    EXPECT_EQ(writer.submapNum(), 3u);
  }
  Eigen::Vector3d read_origin;
  const auto submaps = mapping::readSubmaps(directory + "/submaps", &read_origin);
  ASSERT_EQ(submaps.size(), 3u);
  EXPECT_LT((read_origin - origin).norm(), 1e-6);
  EXPECT_EQ(submaps[1].keyframe_num, 5u);
  EXPECT_EQ(submaps[1].first_stamp, 1005);
  EXPECT_EQ(submaps[2].last_stamp, 1011);
  const auto statistics =
    mapping::writeTileMap(directory + "/submaps", directory + "/map", mapping::TileMapParams{});
  EXPECT_EQ(statistics.tile_num, 1u);
  EXPECT_EQ(statistics.point_num, 1u);  // one voxel
  // the point, absolute (the origin added)
  std::ifstream tile(
    directory + "/map/pointcloud_map.pcd/amcl_3d_80000_40000.pcd", std::ios::binary);
  const std::string content(
    (std::istreambuf_iterator<char>(tile)), std::istreambuf_iterator<char>());
  const std::string marker = "DATA binary\n";
  const size_t data = content.find(marker);
  ASSERT_NE(data, std::string::npos);
  ASSERT_EQ(content.size() - data - marker.size(), 3 * sizeof(float));
  float xyz[3];
  std::memcpy(xyz, content.data() + data + marker.size(), sizeof(xyz));
  EXPECT_NEAR(xyz[0], 80010.0f, 0.01f);
  EXPECT_NEAR(xyz[1], 40003.0f, 0.01f);
  EXPECT_NEAR(xyz[2], 0.0f, 0.01f);
  std::ifstream metadata(directory + "/map/pointcloud_map_metadata.yaml");
  std::string text((std::istreambuf_iterator<char>(metadata)), std::istreambuf_iterator<char>());
  EXPECT_NE(text.find("amcl_3d_80000_40000.pcd: [80000, 40000]"), std::string::npos);

  // written again over a tile of another map and the scratch file of a run that did not finish:
  // the whole map replaces them
  {
    std::ofstream stale(directory + "/map/pointcloud_map.pcd/amcl_3d_80100_40000.pcd");
    stale << "stale";
    std::filesystem::create_directories(directory + "/map/.tiles");
    std::ofstream left(directory + "/map/.tiles/4000_2000.bin", std::ios::binary);
    const float point[3] = {5.0f, 5.0f, 0.0f};
    left.write(reinterpret_cast<const char *>(point), sizeof(point));
  }
  const auto again =
    mapping::writeTileMap(directory + "/submaps", directory + "/map", mapping::TileMapParams{});
  EXPECT_EQ(again.tile_num, 1u);
  EXPECT_EQ(again.point_num, 1u);
  EXPECT_FALSE(
    std::filesystem::exists(directory + "/map/pointcloud_map.pcd/amcl_3d_80100_40000.pcd"));
  std::filesystem::remove_all(directory);
}

namespace
{
/// Poses along a curve climbing a slope, 20 m apart, turning and rolling.
std::vector<Pose> curve(size_t n)
{
  std::vector<Pose> poses;
  for (size_t i = 0; i < n; ++i) {
    const double a = 0.05 * static_cast<double>(i);
    Pose p;
    p.position = Eigen::Vector3d(200.0 * std::sin(a), 200.0 * (1.0 - std::cos(a)), 0.5 * i);
    p.orientation = Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()) *
                    Eigen::AngleAxisd(0.02 * std::sin(a), Eigen::Vector3d::UnitX());
    poses.push_back(p);
  }
  return poses;
}

Pose relative(const Pose & from, const Pose & to)
{
  return amcl_3d::retract(Pose{}, amcl_3d::localDifference(to, from));
}

amcl_3d::Matrix6d information(double translation_sigma, double rotation_sigma)
{
  Vector6d d;
  d << Eigen::Vector3d::Constant(1.0 / (translation_sigma * translation_sigma)),
    Eigen::Vector3d::Constant(1.0 / (rotation_sigma * rotation_sigma));
  return d.asDiagonal();
}

/// The poses perturbed by a drift: each relative pose off by `step`.
std::vector<Pose> drifted(const std::vector<Pose> & truth, const Vector6d & step)
{
  std::vector<Pose> poses{truth.front()};
  for (size_t i = 1; i < truth.size(); ++i) {
    poses.push_back(
      amcl_3d::compose(poses.back(), amcl_3d::retract(relative(truth[i - 1], truth[i]), step)));
  }
  return poses;
}

double largestError(const mapping::PoseGraph & graph, const std::vector<Pose> & truth)
{
  double error = 0.0;
  for (size_t i = 0; i < truth.size(); ++i) {
    error = std::max(error, (graph.pose(i).position - truth[i].position).norm());
    error = std::max(error, truth[i].orientation.angularDistance(graph.pose(i).orientation));
  }
  return error;
}
}  // namespace

// Exact relative poses from a drifted start: the optimum is the truth, reached in a few
// iterations if the Jacobians are right.
TEST(PoseGraph, RecoversAChainFromItsRelativePoses)
{
  const auto truth = curve(40);
  Vector6d step;
  step << 0.3, -0.2, 0.1, 0.002, -0.003, 0.004;
  mapping::PoseGraph graph(mapping::PoseGraph::Params{});
  for (const auto & p : drifted(truth, step)) {
    graph.addNode(p);
  }
  graph.addPrior(0, truth[0], information(0.01, 0.001));
  for (size_t i = 1; i < truth.size(); ++i) {
    graph.addBetween(i - 1, i, relative(truth[i - 1], truth[i]), information(0.1, 0.01));
  }
  const auto summary = graph.optimize();
  EXPECT_LT(largestError(graph, truth), 1e-6);
  EXPECT_LE(summary.iterations, 8);
  EXPECT_EQ(summary.termination, mapping::PoseGraph::Summary::Termination::kConverged);
}

TEST(PoseGraph, RejectsAFactorThatIsNotFinite)
{
  mapping::PoseGraph graph(mapping::PoseGraph::Params{});
  graph.addNode(Pose());
  graph.addNode(Pose());
  Pose measured;
  measured.position = Eigen::Vector3d(std::nan(""), 0.0, 0.0);
  graph.addBetween(0, 1, measured, information(0.1, 0.01));
  EXPECT_THROW(graph.optimize(), std::invalid_argument);
}

// Positions with gross outliers: graduated non-convexity drops them though the start is off by
// more than the outliers' error.
TEST(PoseGraph, DropsOutlyingPositions)
{
  const auto truth = curve(60);
  Vector6d step;
  step << 0.2, 0.0, 0.0, 0.0, 0.0, 0.004;
  mapping::PoseGraph graph(mapping::PoseGraph::Params{});
  for (const auto & p : drifted(truth, step)) {
    graph.addNode(p);
  }
  for (size_t i = 1; i < truth.size(); ++i) {
    graph.addBetween(i - 1, i, relative(truth[i - 1], truth[i]), information(0.05, 0.001));
  }
  std::mt19937 random(3);
  std::normal_distribution<double> noise(0.0, 0.5);
  std::vector<bool> outlier;
  const Eigen::Vector3d offset(0.0, 1.0, 1.5);  // the antenna, in the node frame
  for (size_t i = 0; i < truth.size(); ++i) {
    Eigen::Vector3d measured = truth[i].position + truth[i].orientation * offset +
                               Eigen::Vector3d(noise(random), noise(random), noise(random));
    outlier.push_back(i % 5 == 2);
    if (outlier.back()) {
      measured += Eigen::Vector3d(20.0, -15.0, 5.0);
    }
    graph.addPosition(i, offset, measured, Eigen::Matrix3d::Identity() * 4.0);
  }
  const auto summary = graph.optimize();
  // every outlier dropped; of the inliers (chi-square, 3 dof) about 3 % beyond the threshold
  const auto inliers = graph.positionInliers();
  for (size_t i = 0; i < truth.size(); ++i) {
    if (outlier[i]) {
      EXPECT_FALSE(inliers[i]) << i;
    }
  }
  EXPECT_GE(summary.robust_inliers, 45u);
  for (size_t i = 0; i < truth.size(); ++i) {
    EXPECT_LT((graph.pose(i).position - truth[i].position).norm(), 0.5) << i;
  }
}

// Poses measured in a map's frame (the map matches), some of them far off: dropped as the
// positions are.
TEST(PoseGraph, DropsOutlyingPriors)
{
  const auto truth = curve(40);
  Vector6d step;
  step << 0.2, 0.0, 0.0, 0.0, 0.0, 0.004;
  mapping::PoseGraph graph(mapping::PoseGraph::Params{});
  for (const auto & p : drifted(truth, step)) {
    graph.addNode(p);
  }
  for (size_t i = 1; i < truth.size(); ++i) {
    graph.addBetween(i - 1, i, relative(truth[i - 1], truth[i]), information(0.05, 0.001));
  }
  Vector6d wrong;
  wrong << 3.0, -2.0, 0.5, 0.0, 0.0, 0.1;
  for (size_t i = 0; i < truth.size(); ++i) {
    const bool outlier = i % 5 == 3;
    graph.addPrior(
      i, outlier ? amcl_3d::retract(truth[i], wrong) : truth[i], information(0.05, 0.002), true);
  }
  graph.optimize();
  const auto inliers = graph.priorInliers();
  for (size_t i = 0; i < truth.size(); ++i) {
    EXPECT_EQ(inliers[i], i % 5 != 3) << i;
  }
  EXPECT_LT(largestError(graph, truth), 0.01);
}

TEST(PoseGraph, EstimatesThePositionBias)
{
  const auto truth = curve(30);
  mapping::PoseGraph graph(mapping::PoseGraph::Params{});
  for (const auto & p : truth) {
    graph.addNode(p);
  }
  graph.addPrior(0, truth[0], information(0.01, 0.001));
  for (size_t i = 1; i < truth.size(); ++i) {
    graph.addBetween(i - 1, i, relative(truth[i - 1], truth[i]), information(0.05, 0.001));
  }
  const Eigen::Vector3d bias(0.7, -0.4, 36.5);
  for (size_t i = 0; i < truth.size(); ++i) {
    graph.addPosition(
      i, Eigen::Vector3d::Zero(), truth[i].position + bias, Eigen::Matrix3d::Identity());
  }
  // x fixed (deviation 0), y and z estimated from a prior mean off
  graph.setPositionBias(Eigen::Vector3d(0.7, 0.0, 30.0), Eigen::Vector3d(0.0, 10.0, 100.0));
  graph.optimize();
  EXPECT_EQ(graph.positionBias().x(), 0.7);
  EXPECT_NEAR(graph.positionBias().y(), -0.4, 0.01);
  EXPECT_NEAR(graph.positionBias().z(), 36.5, 0.01);
  EXPECT_LT(largestError(graph, truth), 0.05);
}

TEST(SubmapOptimization, CorrectsTheDriftWithGnss)
{
  const auto truth = curve(30);
  Vector6d step;
  // about the drift the odometry model expects (0.6 % and 0.25 mrad per m in tilt, 10 m apart)
  step << 0.05, 0.02, 0.0, 0.002, -0.002, 0.0008;
  const auto odometry = drifted(truth, step);
  std::vector<mapping::SubmapInfo> submaps;
  std::vector<mapping::Keyframe> keyframes;
  std::vector<mapping::GnssMeasurement> gnss;
  const int64_t second = 1000000000;
  for (size_t i = 0; i < truth.size(); ++i) {
    mapping::SubmapInfo s;
    s.id = static_cast<int>(i);
    s.origin = odometry[i];
    s.first_stamp = static_cast<int64_t>(i) * 2 * second;
    s.last_stamp = s.first_stamp + second;
    submaps.push_back(s);
    // two keyframes per submap: the origin and 10 m ahead
    Pose ahead;
    ahead.position = Eigen::Vector3d(10.0, 0.0, 0.0);
    keyframes.push_back({s.first_stamp, s.id, odometry[i]});
    keyframes.push_back({s.last_stamp, s.id, amcl_3d::compose(odometry[i], ahead)});
    // GNSS between the two, 1.5 s apart: 5 m ahead of the origin
    ahead.position.x() = 5.0;
    mapping::GnssMeasurement g;
    g.stamp = s.first_stamp + second / 2;
    g.position = amcl_3d::compose(truth[i], ahead).position + Eigen::Vector3d(0.0, 0.0, 36.0);
    g.covariance = Eigen::Matrix3d::Identity() * 0.01;
    gnss.push_back(g);
  }
  mapping::SubmapOptimizationParams params;
  params.gnss_interval = 1.5;
  // the GNSS heights are 36 m above the map's (the geoid height): given, as the GNSS positions
  // alone define the map frame (no anchor with GNSS)
  params.gnss_bias_mean = Eigen::Vector3d(0.0, 0.0, 36.0);
  mapping::SubmapMeasurements measurements;
  measurements.gnss = gnss;
  mapping::GnssMeasurement broken = gnss[3];  // not finite: left out
  broken.stamp += second / 4;
  broken.position.x() = std::nan("");
  measurements.gnss.insert(measurements.gnss.begin() + 4, broken);
  auto result = mapping::optimizeSubmaps(submaps, keyframes, measurements, params);
  EXPECT_EQ(result.gnss_num, truth.size());
  EXPECT_EQ(result.gnss_inliers, truth.size());
  double drift = 0.0;
  double error = 0.0;
  for (size_t i = 0; i < truth.size(); ++i) {
    drift = std::max(drift, (odometry[i].position - truth[i].position).norm());
    error = std::max(error, (result.poses[i].position - truth[i].position).norm());
  }
  EXPECT_GT(drift, 5.0);
  EXPECT_LT(error, 0.2);
  // the keyframes move with their submaps
  const auto moved = mapping::moveKeyframes(submaps, result.poses, keyframes);
  EXPECT_LT((moved[0].pose.position - result.poses[0].position).norm(), 1e-9);
  EXPECT_NEAR((moved[1].pose.position - result.poses[0].position).norm(), 10.0, 1e-9);

  // a drive whose odometry starts 500 m and 110 deg off (the localization's pose before it is
  // initialized): placed by its GNSS all the same
  Pose off;
  off.position = Eigen::Vector3d(400.0, -300.0, 5.0);
  off.orientation = Eigen::AngleAxisd(1.92, Eigen::Vector3d::UnitZ());
  for (auto & s : submaps) {
    s.origin = amcl_3d::compose(off, s.origin);
  }
  for (auto & k : keyframes) {
    k.pose = amcl_3d::compose(off, k.pose);
  }
  result = mapping::optimizeSubmaps(submaps, keyframes, measurements, params);
  error = 0.0;
  for (size_t i = 0; i < truth.size(); ++i) {
    error = std::max(error, (result.poses[i].position - truth[i].position).norm());
  }
  EXPECT_LT(error, 0.2);

  // GNSS of which none can be used (after the drive): the first submap is anchored as without
  for (auto & g : measurements.gnss) {
    g.stamp += 1000 * second;
  }
  result = mapping::optimizeSubmaps(submaps, keyframes, measurements, params);
  EXPECT_EQ(result.gnss_num, 0u);
  EXPECT_LT((result.poses[0].position - submaps[0].origin.position).norm(), 0.05);
  EXPECT_LT(result.poses[0].orientation.angularDistance(submaps[0].origin.orientation), 1e-3);
}

// Positions do not observe roll on a straight road; gravity does, through an accelerometer
// mounted with an unknown offset, which is estimated with the poses.
TEST(PoseGraph, GravityObservesRollThroughTheAlignment)
{
  std::vector<Pose> truth;
  for (size_t i = 0; i < 30; ++i) {
    Pose p;
    p.position = Eigen::Vector3d(20.0 * i, 0.0, 0.0);
    p.orientation = Eigen::AngleAxisd(0.03 * std::sin(0.3 * i), Eigen::Vector3d::UnitX());
    truth.push_back(p);
  }
  Vector6d step;
  step << 0.0, 0.0, 0.0, 0.004, 0.0, 0.0;  // roll drift
  mapping::PoseGraph graph(mapping::PoseGraph::Params{});
  for (const auto & p : drifted(truth, step)) {
    graph.addNode(p);
  }
  graph.addPrior(0, truth[0], information(0.01, 1e-4));
  for (size_t i = 1; i < truth.size(); ++i) {
    graph.addBetween(i - 1, i, relative(truth[i - 1], truth[i]), information(0.05, 0.005));
    graph.addPosition(i, Eigen::Vector3d::Zero(), truth[i].position, Eigen::Matrix3d::Identity());
  }
  // the accelerometer reads up rotated by its mounting: 1.5 deg of pitch; each submap turns 90 deg
  // (three keyframes), so the mounting acts in a different direction of the submap at each
  const Eigen::Quaterniond mounting(Eigen::AngleAxisd(0.026, Eigen::Vector3d::UnitY()));
  for (size_t i = 0; i < truth.size(); ++i) {
    const Eigen::Vector3d up = truth[i].orientation.conjugate() * Eigen::Vector3d::UnitZ();
    std::vector<mapping::PoseGraph::GravityObservation> observations;
    for (const double yaw : {0.0, 0.8, 1.6}) {
      const Eigen::Quaterniond attitude(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
      observations.push_back({attitude, mounting * (attitude.conjugate() * up), 1.0});
    }
    graph.addGravity(i, observations, Eigen::Matrix3d::Identity() * 1e4);
  }
  // a loose prior, not to pull the estimate off the exact measurements
  graph.setGravityAlignment(Eigen::Vector3d(1.0, 1.0, 0.0));
  const auto summary = graph.optimize();
  EXPECT_EQ(summary.robust_inliers, summary.robust_num);
  EXPECT_LT(graph.gravityAlignment().angularDistance(mounting.conjugate()), 1e-4);
  EXPECT_LT(largestError(graph, truth), 1e-4);
}

// A turn at constant speed: the centripetal acceleration is removed, the up direction is the
// submap's.
TEST(SubmapOptimization, MeasuresGravityWhileTurning)
{
  mapping::SubmapInfo submap;
  submap.origin.orientation = Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(0.04, Eigen::Vector3d::UnitX());
  submap.first_stamp = 0;
  submap.last_stamp = 2000000000;
  // the second keyframe turned by 0.1 rad about the body's z
  Pose turned = submap.origin;
  turned.orientation = submap.origin.orientation * Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ());
  const std::vector<mapping::Keyframe> keyframes{{0, 0, submap.origin}, {1000000000, 0, turned}};
  const double speed = 10.0;
  const double yaw_rate = 0.1;
  std::vector<mapping::ImuSample> imu;
  for (int64_t t = 0; t <= submap.last_stamp; t += 10000000) {
    const Pose & body = t < 1000000000 ? submap.origin : turned;
    mapping::ImuSample s;
    s.stamp = t;
    s.angular_velocity = Eigen::Vector3d(0.0, 0.0, yaw_rate);
    s.linear_acceleration = body.orientation.conjugate() * Eigen::Vector3d(0.0, 0.0, 9.81) +
                            Eigen::Vector3d(0.0, speed * yaw_rate, 0.0);
    imu.push_back(s);
  }
  const std::vector<mapping::SpeedSample> speeds{{-1000000000, speed}, {3000000000, speed}};
  const auto gravity = mapping::measureGravity({submap}, keyframes, imu, speeds);
  ASSERT_EQ(gravity.size(), 1u);
  EXPECT_EQ(gravity[0].sampleNum(), imu.size());
  ASSERT_EQ(gravity[0].observations.size(), 2u);  // a keyframe each
  // each keyframe's up, in the submap frame, is the submap's
  const Eigen::Vector3d expected = submap.origin.orientation.conjugate() * Eigen::Vector3d::UnitZ();
  for (const auto & o : gravity[0].observations) {
    EXPECT_LT((o.attitude * o.up - expected).norm(), 1e-9);
  }
  EXPECT_LT(
    gravity[0].observations[1].attitude.angularDistance(
      Eigen::Quaterniond(Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ()))),
    1e-9);
}

TEST(LoopClosure, FloorCovarianceBoundsTheInformation)
{
  Vector6d sigma;
  sigma << 0.05, 0.05, 0.05, 0.002, 0.002, 0.002;
  // a huge information becomes the floor's; an unconstrained direction stays unconstrained
  Vector6d huge;
  huge << 1e12, 1e12, 0.0, 1e12, 1e12, 1e12;
  const amcl_3d::Matrix6d floored = mapping::floorCovariance(huge.asDiagonal(), sigma);
  EXPECT_NEAR(floored(0, 0), 1.0 / (0.05 * 0.05), 1e-3);
  EXPECT_NEAR(floored(2, 2), 0.0, 1e-9);
  EXPECT_NEAR(floored(5, 5), 1.0 / (0.002 * 0.002), 1.0);
  // a small information is kept
  const amcl_3d::Matrix6d small = amcl_3d::Matrix6d::Identity() * 1e-2;
  EXPECT_LT((mapping::floorCovariance(small, sigma) - small).norm(), 1e-6);
}

namespace
{
/// Boxes of different sizes on a ground plane: a place that fits only where it is.
std::vector<Eigen::Vector3d> boxes()
{
  std::vector<Eigen::Vector3d> points;
  std::mt19937 random(5);
  std::uniform_real_distribution<double> position(-45.0, 45.0);
  std::uniform_real_distribution<double> size(1.5, 6.0);
  std::uniform_real_distribution<double> height(2.0, 8.0);
  for (double x = -50.0; x <= 50.0; x += 0.25) {  // dense enough for 1 m distributions
    for (double y = -50.0; y <= 50.0; y += 0.25) {
      points.emplace_back(x, y, 0.0);
    }
  }
  for (int b = 0; b < 40; ++b) {
    const double cx = position(random), cy = position(random);
    const double sx = size(random), sy = size(random), h = height(random);
    for (double z = 0.0; z <= h; z += 0.25) {
      for (double t = -0.5; t <= 0.5; t += 0.25 / std::max(sx, sy)) {
        points.emplace_back(cx + t * sx, cy - 0.5 * sy, z);
        points.emplace_back(cx + t * sx, cy + 0.5 * sy, z);
        points.emplace_back(cx - 0.5 * sx, cy + t * sy, z);
        points.emplace_back(cx + 0.5 * sx, cy + t * sy, z);
      }
    }
  }
  return points;
}

/// The scene within 50 m of `pose`, in its frame.
amcl_3d::PointCloud scanAt(const std::vector<Eigen::Vector3d> & scene, const Pose & pose)
{
  amcl_3d::PointCloud scan;
  for (const auto & p : scene) {
    const Eigen::Vector3d q = pose.orientation.conjugate() * (p - pose.position);
    if (q.norm() < 50.0) {
      scan.push_back(pcl::PointXYZ(
        static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z())));
    }
  }
  return scan;
}

/// Two passes through the boxes: a submap at `first`, 300 m of path elsewhere (empty scans), a
/// submap at `second`. Returns the submaps.
std::vector<mapping::SubmapInfo> twoPasses(
  const std::string & directory, const Pose & first, const Pose & second)
{
  const auto scene = boxes();
  {
    mapping::SubmapWriter writer({}, directory, Eigen::Vector3d::Zero());
    int64_t stamp = 0;
    writer.add(stamp++, first, scanAt(scene, first));
    for (int i = 1; i <= 15; ++i) {
      Pose away = first;
      away.position.x() += 20.0 * i;
      writer.add(stamp++, away, amcl_3d::PointCloud());
    }
    for (int i = 15; i >= 1; --i) {
      Pose back = second;
      back.position.y() += 20.0 * i;
      writer.add(stamp++, back, amcl_3d::PointCloud());
    }
    writer.add(stamp++, second, scanAt(scene, second));
    writer.finish();
  }
  return mapping::readSubmaps(directory, nullptr);
}

/// The loop between the first and the last submap at the poses of `submaps` with the last one's
/// moved by `drift`; its error against the truth.
void expectLoop(const Vector6d & drift, bool searched)
{
  const std::string directory =
    (std::filesystem::temp_directory_path() / "amcl_3d_test_loops").string();
  std::filesystem::remove_all(directory);
  Pose first;
  Pose second;
  second.position = Eigen::Vector3d(3.0, -2.0, 0.0);
  second.orientation = Eigen::AngleAxisd(1.2, Eigen::Vector3d::UnitZ());
  const auto submaps = twoPasses(directory, first, second);
  ASSERT_GE(submaps.size(), 3u);
  std::vector<Pose> poses;
  for (const auto & s : submaps) {
    poses.push_back(s.origin);
  }
  poses.back() = amcl_3d::retract(poses.back(), drift);
  mapping::LoopDetector detector(directory, submaps, mapping::LoopDetector::Params{});
  mapping::LoopDetector::Statistics statistics;
  const auto loops = detector.detect(poses, 0, &statistics);
  ASSERT_EQ(loops.size(), 1u);
  EXPECT_EQ(loops[0].from, 0u);
  EXPECT_EQ(loops[0].to, submaps.size() - 1);
  EXPECT_EQ(statistics.searched, searched ? 1u : 0u);
  const Pose truth = amcl_3d::compose(amcl_3d::inverse(first), second);
  EXPECT_LT((loops[0].relative.position - truth.position).norm(), 0.05);
  EXPECT_LT(loops[0].relative.orientation.angularDistance(truth.orientation), 0.005);
  std::filesystem::remove_all(directory);
}
}  // namespace

TEST(LoopClosure, AlignsARevisitFromTheEstimate)
{
  Vector6d drift;
  drift << 0.5, -0.3, 0.1, 0.0, 0.0, 0.03;
  expectLoop(drift, false);
}

// Beyond what the alignment converges from: the global search finds the start.
TEST(LoopClosure, SearchesARevisitFarFromTheEstimate)
{
  Vector6d drift;
  drift << 8.0, 5.0, 0.0, 0.0, 0.0, 0.5;
  expectLoop(drift, true);
}

// A session held fixed stays where it is; the other moves to its loop.
TEST(SubmapOptimization, HoldsTheFixedSessions)
{
  auto chain = [](double x) {
    mapping::Session session;
    for (int i = 0; i < 2; ++i) {
      mapping::SubmapInfo submap;
      submap.id = i;
      submap.origin.position = Eigen::Vector3d(x + 20.0 * i, 0.0, 0.0);
      session.submaps.push_back(submap);
    }
    return session;
  };
  const std::vector<mapping::Session> sessions{chain(0.0), chain(3.0)};
  mapping::Loop loop;  // the second session's first submap 1 m beyond the first's second
  loop.from = 1;
  loop.to = 2;
  loop.relative.position = Eigen::Vector3d(1.0, 0.0, 0.0);
  loop.information = amcl_3d::Matrix6d::Identity() * 1e4;
  std::vector<Pose> initial;
  for (const auto & session : sessions) {
    for (const auto & submap : session.submaps) {
      initial.push_back(submap.origin);
    }
  }
  initial[1].position.y() = 0.3;  // held there
  const std::vector<bool> fixed{true, true, false, false};
  const auto result = mapping::optimizeSessions(
    sessions, {loop}, {}, mapping::SubmapOptimizationParams{}, &initial, &fixed);
  ASSERT_EQ(result.poses.size(), 4u);
  for (size_t i = 0; i < 2; ++i) {
    EXPECT_EQ(result.poses[i].position, initial[i].position);
  }
  EXPECT_NEAR(result.poses[2].position.x(), 21.0, 0.01);
  EXPECT_NEAR(result.poses[2].position.y(), 0.3, 0.01);
  EXPECT_NEAR(result.poses[3].position.x(), 41.0, 0.01);
}

// Two drives through the boxes added one after the other: the second, started 5 m and 0.2 rad
// off, is aligned to the first by a loop across the sessions; the database reopens as saved and
// rewrites no tile that did not change.
TEST(MapDatabase, AlignsAnAddedSessionToTheMap)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database";
  std::filesystem::remove_all(root);
  const auto scene = boxes();
  Pose second;
  second.position = Eigen::Vector3d(3.0, -2.0, 0.0);
  second.orientation = Eigen::AngleAxisd(1.2, Eigen::Vector3d::UnitZ());
  Pose start = second;  // where the second drive's own start put it
  start.position += Eigen::Vector3d(4.0, 3.0, 0.0);
  start.orientation = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()) * second.orientation;
  auto writeSession = [&](const std::string & name, const Pose & truth, const Pose & estimate) {
    const std::string directory = (root / name).string();
    mapping::SubmapWriter writer({}, directory, Eigen::Vector3d::Zero());
    writer.add(0, estimate, scanAt(scene, truth));
    writer.finish();
    return directory;
  };
  const std::string first_directory = writeSession("first", Pose(), Pose());
  const std::string second_directory = writeSession("second", second, start);

  const std::string directory = (root / "database").string();
  mapping::MapDatabase::Params params;
  params.loops.max_candidates = 1;
  {
    mapping::MapDatabase database(directory, params);
    database.add({"first", first_directory, {}, {}});
    const auto added = database.add({"second", second_directory, {}, {}});
    EXPECT_EQ(added.loop_num, 1u);
    EXPECT_EQ(added.cross_loops, 1u);
    EXPECT_THROW(database.add({"second", second_directory, {}, {}}), std::invalid_argument);
    // GNSS heights of another reference than the database's (one GNSS offset for all)
    mapping::MapDatabase::SessionInput geoid{"geoid", second_directory, {}, {}};
    geoid.gnss_height = "geoid egm2008-1";
    EXPECT_THROW(database.add(geoid), std::invalid_argument);
    ASSERT_EQ(database.poses().size(), 2u);
    const Pose relative =
      amcl_3d::compose(amcl_3d::inverse(database.poses()[0]), database.poses()[1]);
    EXPECT_LT((relative.position - second.position).norm(), 0.05);
    EXPECT_LT(relative.orientation.angularDistance(second.orientation), 0.005);
    EXPECT_GT(database.writeMap().tiles.tile_num, 0u);
  }
  {
    // a session that cannot be added (its scans cannot be read) leaves the database as it was
    mapping::MapDatabase database(directory, params);
    mapping::MapDatabase::SessionInput input{"third", second_directory, {}, {}};
    input.scans = [](size_t) -> std::vector<Eigen::Vector3d> {
      throw std::runtime_error("no scan");
    };
    EXPECT_THROW(database.add(input), std::runtime_error);
    EXPECT_EQ(database.sessionNum(), 2u);
    EXPECT_EQ(database.poses().size(), 2u);
    database.optimizeAll();  // saves
  }
  // moved with its submap directories: they are found relative to it
  const auto moved = std::filesystem::temp_directory_path() / "amcl_3d_test_database_moved";
  std::filesystem::remove_all(moved);
  std::filesystem::rename(root, moved);
  mapping::MapDatabase reopened((moved / "database").string(), params);
  EXPECT_EQ(reopened.sessionNum(), 2u);
  ASSERT_EQ(reopened.poses().size(), 2u);
  const auto map = reopened.writeMap();
  EXPECT_EQ(map.moved_submaps, 0u);
  EXPECT_EQ(map.tiles.tile_num, 0u);
  EXPECT_GT(reopened.optimizeAll().loop_num, 0u);  // reads nothing of the old place
  std::ifstream sessions((moved / "database" / "sessions.csv").string());
  std::string row;
  std::getline(sessions, row);
  EXPECT_EQ(row, "first,../first,ellipsoidal,0");
  std::filesystem::remove_all(moved);
}

// The GNSS offset the first drive set is kept by optimizeAll() unless another is given (the
// database reopened without it: e.g. its height datum, as the drives were added with).
TEST(MapDatabase, OptimizeKeepsTheGnssOffset)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_offset";
  std::filesystem::remove_all(root);
  const auto scene = boxes();
  const std::string session = (root / "first").string();
  {
    mapping::SubmapWriter writer({}, session, Eigen::Vector3d::Zero());
    writer.add(0, Pose(), scanAt(scene, Pose()));
    writer.finish();
  }
  const std::string directory = (root / "database").string();
  const Eigen::Vector3d datum(0.0, 0.0, 0.7);
  {
    mapping::MapDatabase::Params params;
    params.optimization.gnss_bias_mean = datum;
    mapping::MapDatabase database(directory, params);
    database.add({"first", session, {}, {}});
    EXPECT_LT((database.gnssBias() - datum).norm(), 1e-9);
  }
  mapping::MapDatabase database(directory, mapping::MapDatabase::Params());
  database.optimizeAll();
  EXPECT_LT((database.gnssBias() - datum).norm(), 1e-9);
  database.optimizeAll(Eigen::Vector3d::Zero());
  EXPECT_LT(database.gnssBias().norm(), 1e-9);
  std::filesystem::remove_all(root);
}

// A frozen map does not change: the next drive is joined to it by its loop, its GNSS offset (here
// 1 m up and 0.4 m aside) estimated against it, and only what lies outside its tiles is written.
TEST(MapDatabase, ExtendsAFrozenMap)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_frozen";
  std::filesystem::remove_all(root);
  // the boxes and a strip of ground beyond the first drive's reach (50 m)
  auto scene = boxes();
  for (double x = 56.0; x <= 70.0; x += 0.25) {
    for (double y = -10.0; y <= 10.0; y += 0.25) {
      scene.emplace_back(x, y, 0.0);
    }
  }
  Pose second;
  second.position = Eigen::Vector3d(25.0, 0.0, 0.0);
  // two keyframes a second and a metre apart, the GNSS at the first (at the submap's origin: the
  // submap's attitude has nothing else to hold it)
  auto writeSession = [&](const std::string & name, const Pose & truth) {
    const std::string directory = (root / name).string();
    mapping::SubmapWriter writer({}, directory, Eigen::Vector3d::Zero());
    Pose next = truth;
    next.position.x() += 1.0;
    writer.add(0, truth, scanAt(scene, truth));
    writer.add(1000000000, next, scanAt(scene, next));
    writer.finish();
    return directory;
  };
  auto gnssAt = [](const Eigen::Vector3d & position) {
    mapping::GnssMeasurement m;
    m.stamp = 1;  // just after the first keyframe (a GNSS is placed from the keyframe before it)
    m.position = position;
    m.covariance = Eigen::Matrix3d::Identity() * 0.25;
    return std::vector<mapping::GnssMeasurement>{m};
  };
  const std::string directory = (root / "database").string();
  mapping::MapDatabase::Params params;
  params.loops.max_candidates = 1;
  auto tiles = [&] {  // the tile files' contents
    std::map<std::string, std::string> contents;
    for (const auto & entry :
         std::filesystem::directory_iterator(directory + "/map/pointcloud_map.pcd")) {
      std::ifstream file(entry.path(), std::ios::binary);
      contents[entry.path().filename().string()] =
        std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    }
    return contents;
  };
  std::map<std::string, std::string> frozen;
  {
    mapping::MapDatabase database(directory, params);
    database.add({"first", writeSession("first", Pose()), gnssAt(Eigen::Vector3d::Zero()), {}});
    database.freeze();
    EXPECT_EQ(database.frozenNum(), 1u);
    frozen = tiles();
  }
  const Eigen::Vector3d offset(0.4, 0.0, 1.0);
  mapping::MapDatabase database(directory, params);  // reopened: still frozen
  EXPECT_EQ(database.frozenNum(), 1u);
  const auto added =
    database.add({"second", writeSession("second", second), gnssAt(second.position + offset), {}});
  EXPECT_EQ(added.cross_loops, 1u);
  ASSERT_EQ(database.poses().size(), 2u);
  EXPECT_LT((database.poses()[0].position).norm(), 1e-9);  // held
  EXPECT_LT((database.poses()[1].position - second.position).norm(), 0.05);
  EXPECT_LT((database.gnssBias() - offset).norm(), 0.05);
  database.writeMap();
  const auto written = tiles();
  for (const auto & [name, content] : frozen) {
    ASSERT_EQ(written.count(name), 1u) << name;
    EXPECT_EQ(written.at(name), content) << name;
  }
  EXPECT_GT(written.size(), frozen.size());  // the strip's tiles beyond the frozen ones
  database.optimizeAll();
  EXPECT_LT((database.poses()[0].position).norm(), 1e-9);
  std::filesystem::remove_all(root);
}

namespace
{
/// Writes `points` (absolute) as an Autoware divided map of 20 m tiles.
void writeMap(const std::string & directory, const std::vector<Eigen::Vector3d> & points)
{
  std::map<std::pair<int, int>, std::vector<Eigen::Vector3d>> tiles;
  for (const auto & p : points) {
    tiles[{static_cast<int>(std::floor(p.x() / 20.0)), static_cast<int>(std::floor(p.y() / 20.0))}]
      .push_back(p);
  }
  std::filesystem::create_directories(directory + "/pointcloud_map.pcd");
  std::ofstream metadata(directory + "/pointcloud_map_metadata.yaml");
  metadata << "x_resolution: 20\ny_resolution: 20\n";
  for (const auto & [key, tile] : tiles) {
    const std::string name =
      "map_" + std::to_string(key.first * 20) + "_" + std::to_string(key.second * 20) + ".pcd";
    amcl_3d::writePcd(directory + "/pointcloud_map.pcd/" + name, tile);
    metadata << name << ": [" << key.first * 20 << ", " << key.second * 20 << "]\n";
  }
}

std::vector<Eigen::Vector3d> readMap(const std::string & directory)
{
  const mapping::TileMap map(directory);
  std::vector<Eigen::Vector3d> points;
  for (size_t i = 0; i < map.tiles().size(); ++i) {
    const auto tile = map.read(i);
    points.insert(points.end(), tile.begin(), tile.end());
  }
  return points;
}

std::string temporaryDirectory(const std::string & name)
{
  const auto path = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove_all(path);
  return path.string();
}
}  // namespace

TEST(TileMap, ReadsTheTilesOfItsMetadata)
{
  const std::string directory = temporaryDirectory("amcl_3d_test_tile_map");
  const std::vector<Eigen::Vector3d> points{{1.5, 2.25, 0.5}, {-3.0, 41.0, 2.0}, {25.0, -1.0, 0.0}};
  writeMap(directory, points);
  const mapping::TileMap map(directory);
  EXPECT_EQ(map.tileSize(), 20.0);
  ASSERT_EQ(map.tiles().size(), 3u);
  EXPECT_EQ(readMap(directory).size(), 3u);
  // within 5 m of (19, 1): the squares from (0, 0) and from (20, -20), not the one from (-20, 40)
  const auto near = map.tilesNear(Eigen::Vector2d(19.0, 1.0), 5.0);
  std::vector<std::string> names;
  for (const size_t i : near) {
    names.push_back(map.tiles()[i].name);
  }
  std::sort(names.begin(), names.end());
  EXPECT_EQ(names, (std::vector<std::string>{"map_0_0.pcd", "map_20_-20.pcd"}));
  const auto first = map.read(0);
  ASSERT_EQ(first.size(), 1u);
  EXPECT_LT((first[0] - Eigen::Vector3d(-3.0, 41.0, 2.0)).norm(), 1e-5);
  std::filesystem::remove_all(directory);
}

// Submaps of the boxes off the map, the first by 3.6 m and 6 deg (found by the search), each next
// 0.11 m and 0.3 deg further (as an odometry drifts): every one aligned to the map, the next ones
// from the correction of the one before, confirmed by it without the search.
TEST(MapMatcher, AlignsDriftingSubmapsToTheMap)
{
  const std::string map_directory = temporaryDirectory("amcl_3d_test_match_map");
  const std::string submap_directory = temporaryDirectory("amcl_3d_test_match_submaps");
  const auto scene = boxes();
  writeMap(map_directory, scene);
  {
    mapping::SubmapWriter writer({}, submap_directory, Eigen::Vector3d::Zero());
    for (int i = 0; i < 9; ++i) {
      Pose pose;
      pose.position = Eigen::Vector3d(-30.0 + 7.5 * i, 2.0, 0.0);
      pose.orientation = Eigen::AngleAxisd(0.1 * i, Eigen::Vector3d::UnitZ());
      writer.add(i, pose, scanAt(scene, pose));
    }
    writer.finish();
  }
  const auto submaps = mapping::readSubmaps(submap_directory, nullptr);
  ASSERT_GE(submaps.size(), 3u);
  // the odometry's: each relative pose off by `step`, from a start off by `start`
  Vector6d start;
  start << 3.0, -2.0, 0.0, 0.0, 0.0, 0.1;
  Vector6d step;
  step << 0.1, -0.05, 0.0, 0.0, 0.0, 0.005;
  std::vector<Pose> drifted{amcl_3d::retract(submaps[0].origin, start)};
  for (size_t i = 1; i < submaps.size(); ++i) {
    drifted.push_back(amcl_3d::retract(
      compose(drifted.back(), relative(submaps[i - 1].origin, submaps[i].origin)), step));
  }
  const mapping::TileMap map(map_directory);
  mapping::MapMatcher matcher(
    submap_directory, submaps, Eigen::Vector3d::Zero(), map, mapping::MapMatcher::Params{});
  mapping::MapMatcher::Statistics statistics;
  const auto matches = matcher.match(drifted, &statistics);
  ASSERT_EQ(matches.size(), submaps.size());
  EXPECT_EQ(statistics.searched, 1u);
  for (const auto & m : matches) {
    const Pose & truth = submaps[m.submap].origin;
    EXPECT_LT((m.pose.position - truth.position).norm(), 0.05) << m.submap;
    EXPECT_LT(m.pose.orientation.angularDistance(truth.orientation), 0.005) << m.submap;
  }
  std::filesystem::remove_all(map_directory);
  std::filesystem::remove_all(submap_directory);
}

// A reference map that the database did not build (Autoware's tiles of the boxes): a drive whose
// GNSS is 1 m up and 0.4 m aside is aligned to it, the offset estimated against it, and only the
// tiles beyond it written; reopened, the reference and the matches are kept.
TEST(MapDatabase, JoinsAReferenceMap)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_reference";
  std::filesystem::remove_all(root);
  const auto reference = boxes();
  writeMap((root / "reference").string(), reference);
  auto scene = reference;  // and a strip of ground beyond the reference map
  for (double x = 56.0; x <= 70.0; x += 0.25) {
    for (double y = -10.0; y <= 10.0; y += 0.25) {
      scene.emplace_back(x, y, 0.0);
    }
  }
  Pose truth;
  truth.position = Eigen::Vector3d(25.0, 0.0, 0.0);
  const std::string submaps = (root / "drive").string();
  {
    mapping::SubmapWriter writer({}, submaps, Eigen::Vector3d::Zero());
    Pose next = truth;
    next.position.x() += 1.0;
    writer.add(0, truth, scanAt(scene, truth));
    writer.add(1000000000, next, scanAt(scene, next));
    writer.finish();
  }
  const Eigen::Vector3d offset(0.4, 0.0, 1.0);
  mapping::GnssMeasurement gnss;
  gnss.stamp = 1;
  gnss.position = truth.position + offset;
  gnss.covariance = Eigen::Matrix3d::Identity() * 0.25;
  const std::string directory = (root / "database").string();
  {
    mapping::MapDatabase database(directory, mapping::MapDatabase::Params{});
    database.setReference((root / "reference").string());
    const auto added = database.add({"drive", submaps, {gnss}, {}});
    EXPECT_EQ(added.map_matches, 1u);
    EXPECT_EQ(added.optimization.map_match_inliers, 1u);
    ASSERT_EQ(database.poses().size(), 1u);
    EXPECT_LT((database.poses()[0].position - truth.position).norm(), 0.05);
    EXPECT_LT((database.gnssBias() - offset).norm(), 0.05);
    EXPECT_THROW(database.setReference((root / "reference").string()), std::logic_error);
  }
  mapping::MapDatabase database(directory, mapping::MapDatabase::Params{});
  EXPECT_TRUE(database.hasReference());
  const auto result = database.optimizeAll();
  EXPECT_EQ(result.map_match_num, 1u);
  EXPECT_LT((database.poses()[0].position - truth.position).norm(), 0.05);
  database.writeMap();
  const mapping::TileMap written(directory + "/map");
  const mapping::TileMap kept((root / "reference").string());
  std::set<std::pair<double, double>> reference_tiles;
  for (const auto & tile : kept.tiles()) {
    reference_tiles.insert({tile.corner.x(), tile.corner.y()});
  }
  EXPECT_FALSE(written.tiles().empty());
  for (const auto & tile : written.tiles()) {
    EXPECT_EQ(reference_tiles.count({tile.corner.x(), tile.corner.y()}), 0u) << tile.name;
    EXPECT_GE(tile.corner.x(), 40.0) << tile.name;  // the strip's
  }
  std::filesystem::remove_all(root);
}

namespace
{
/// Ground and walls, and a box at (0, 15) in the first drive or at (0, -15) in the second.
std::vector<Eigen::Vector3d> changingScene(bool first)
{
  auto box = [](double cx, double cy) {
    std::vector<Eigen::Vector3d> points;
    for (double z = 0.0; z <= 3.0; z += 0.1) {
      for (double t = -1.0; t <= 1.0; t += 0.1) {
        points.emplace_back(cx + t, cy - 1.0, z);
        points.emplace_back(cx + t, cy + 1.0, z);
        points.emplace_back(cx - 1.0, cy + t, z);
        points.emplace_back(cx + 1.0, cy + t, z);
      }
    }
    return points;
  };
  std::vector<Eigen::Vector3d> scene;  // ground and walls behind the boxes
  for (double x = -40.0; x <= 40.0; x += 0.25) {
    for (double y = -30.0; y <= 30.0; y += 0.25) {
      scene.emplace_back(x, y, 0.0);
    }
    for (double z = 0.0; z <= 6.0; z += 0.25) {
      scene.emplace_back(x, 30.0, z);
      scene.emplace_back(x, -30.0, z);
    }
  }
  const auto b = box(0.0, first ? 15.0 : -15.0);
  scene.insert(scene.end(), b.begin(), b.end());
  return scene;
}

/// A drive along x through `points` added to the database, with its scans.
mapping::MapDatabase::AddStatistics addDrive(
  mapping::MapDatabase & database, const std::filesystem::path & root, const std::string & name,
  const std::vector<Eigen::Vector3d> & points)
{
  const std::string submaps = (root / name).string();
  std::vector<Pose> poses;
  {
    mapping::SubmapWriter writer({}, submaps, Eigen::Vector3d::Zero());
    for (int i = 0; i < 9; ++i) {
      Pose pose;
      pose.position = Eigen::Vector3d(-12.0 + 3.0 * i, 0.0, 2.0);
      poses.push_back(pose);
      writer.add(i, pose, scanAt(points, pose));
    }
    writer.finish();
  }
  mapping::MapDatabase::SessionInput input{name, submaps, {}, {}};
  input.scans = [&](size_t i) {
    std::vector<Eigen::Vector3d> scan;
    for (const auto & p : scanAt(points, poses.at(i))) {
      scan.emplace_back(p.x, p.y, p.z);
    }
    return scan;
  };
  input.sensor = Eigen::Vector3d::Zero();
  return database.add(input);
}

/// The points of the database's map: all, of the first drive's box, of the second's.
std::array<size_t, 3> countBoxes(const std::string & directory)
{
  std::array<size_t, 3> counts{0, 0, 0};
  for (const auto & entry :
       std::filesystem::directory_iterator(directory + "/map/pointcloud_map.pcd")) {
    for (const auto & p : amcl_3d::readPcd(entry.path().string())) {
      ++counts[0];
      if (p.z() > 0.5 && std::abs(p.x()) < 1.2) {
        counts[1] += std::abs(p.y() - 15.0) < 1.2 ? 1 : 0;
        counts[2] += std::abs(p.y() + 15.0) < 1.2 ? 1 : 0;
      }
    }
  }
  return counts;
}
}  // namespace

// A box of the first drive that the second sees through is left out of the map; a box that only
// the second drive saw (the first saw through where it stands later) is kept: the latest wins.
TEST(MapDatabase, KeepsWhatTheLatestSessionSaw)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_changes";
  std::filesystem::remove_all(root);
  mapping::MapDatabase::Params params;
  params.loops.max_candidates = 1;
  const std::string directory = (root / "database").string();
  mapping::MapDatabase database(directory, params);
  addDrive(database, root, "first", changingScene(true));
  addDrive(database, root, "second", changingScene(false));
  database.writeMap();
  auto count = [&] { return countBoxes(directory); };
  const auto written = count();
  EXPECT_GT(written[0], 10000u);
  EXPECT_LT(written[1], 20u);  // of about 200 (0.2 m voxels) before
  EXPECT_GT(written[2], 150u);

  // what the second drive saw through, in the map frame: where the first drive's box stood
  size_t through_box = 0;
  database.forEachRemovedVoxel([&](size_t session, const Eigen::Vector3d & centre) {
    if (std::abs(centre.x()) < 1.2 && std::abs(centre.y() - 15.0) < 1.2 && centre.z() > 0.5) {
      EXPECT_EQ(session, 1u);
      ++through_box;
    }
  });
  EXPECT_GT(through_box, 10u);

  // reopened, the whole map rewritten with the removals read from disk: the same map
  auto rewrite = [&] {
    std::filesystem::remove(directory + "/map/poses.csv");
    mapping::MapDatabase reopened(directory, params);
    reopened.writeMap();
  };
  rewrite();
  EXPECT_EQ(count(), written);

  // a database of the earlier layout (removed.csv: submap, x, y, z) is read the same
  for (const std::string name : {"first", "second"}) {
    const std::string path = directory + "/sessions/" + name;
    std::ifstream index(path + "/removed_index.csv");
    std::ifstream points(path + "/removed.bin", std::ios::binary);
    std::ofstream csv(path + "/removed.csv");
    csv << std::setprecision(9);
    size_t submap = 0, first = 0, num = 0;
    double radius = 0.0;
    char comma;
    while (index >> submap >> comma >> first >> comma >> num >> comma >> radius) {
      for (size_t i = 0; i < num; ++i) {
        float xyz[3];
        points.read(reinterpret_cast<char *>(xyz), sizeof(xyz));
        csv << submap << ',' << xyz[0] << ',' << xyz[1] << ',' << xyz[2] << '\n';
      }
    }
    csv.close();
    std::filesystem::remove(path + "/removed_index.csv");
    std::filesystem::remove(path + "/removed.bin");
  }
  rewrite();
  EXPECT_EQ(count(), written);
  EXPECT_TRUE(std::filesystem::exists(directory + "/sessions/first/removed_index.csv"));
  EXPECT_FALSE(std::filesystem::exists(directory + "/sessions/first/removed.csv"));
  std::filesystem::remove_all(root);
}

// A frozen map keeps the first drive's box through a later drive that saw it gone and a new box,
// until it is frozen again with update: then its tiles show what the later drive saw.
TEST(MapDatabase, UpdatesAFrozenMap)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_update";
  std::filesystem::remove_all(root);
  mapping::MapDatabase::Params params;
  params.loops.max_candidates = 1;
  const std::string directory = (root / "database").string();
  mapping::MapDatabase database(directory, params);
  addDrive(database, root, "first", changingScene(true));
  database.freeze();
  const auto frozen = countBoxes(directory);
  EXPECT_GT(frozen[1], 150u);
  EXPECT_LT(frozen[2], 20u);
  addDrive(database, root, "second", changingScene(false));
  EXPECT_EQ(database.writeMap().updated_tiles, 0u);
  EXPECT_EQ(countBoxes(directory), frozen);  // the frozen tiles as they were
  const auto updated = database.freeze(true);
  EXPECT_GT(updated.updated_tiles, 0u);
  EXPECT_EQ(database.frozenNum(), 2u);
  const auto now = countBoxes(directory);
  EXPECT_LT(now[1], 20u);
  EXPECT_GT(now[2], 150u);
  std::filesystem::remove_all(root);
}

namespace
{
std::vector<std::string> readLines(const std::string & path)
{
  std::vector<std::string> lines;
  std::ifstream file(path);
  for (std::string line; std::getline(file, line);) {
    if (!line.empty()) {
      lines.push_back(line);
    }
  }
  return lines;
}

/// The tile files' contents of the database's map.
std::map<std::string, std::string> tileContents(const std::string & directory)
{
  std::map<std::string, std::string> contents;
  for (const auto & entry :
       std::filesystem::directory_iterator(directory + "/map/pointcloud_map.pcd")) {
    std::ifstream file(entry.path(), std::ios::binary);
    contents[entry.path().filename().string()] =
      std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
  }
  return contents;
}
}  // namespace

// Removing the last drive takes its points out of the map and gives back what it saw through:
// the first drive's box that it saw gone is in the map again, its own box is not.
TEST(MapDatabase, RemovesADriveAndWhatItSawThrough)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_remove";
  std::filesystem::remove_all(root);
  mapping::MapDatabase::Params params;
  params.loops.max_candidates = 1;
  const std::string directory = (root / "database").string();
  {
    mapping::MapDatabase database(directory, params);
    addDrive(database, root, "first", changingScene(true));
    database.writeMap();                       // the first drive alone
    const size_t n = database.poses().size();  // a drive's submaps
    addDrive(database, root, "second", changingScene(false));
    database.writeMap();
    const auto both = countBoxes(directory);
    EXPECT_LT(both[1], 20u);
    EXPECT_GT(both[2], 150u);
    database.remove("second");
    EXPECT_EQ(database.names(), std::vector<std::string>{"first"});
    EXPECT_EQ(database.poses().size(), n);
    EXPECT_TRUE(std::filesystem::exists(directory + "/map/stale_tiles.csv"));
    EXPECT_FALSE(std::filesystem::exists(directory + "/sessions/second"));
    EXPECT_TRUE(std::filesystem::exists(root / "second" / "submaps.csv"));  // left
    for (const auto & row : readLines(directory + "/loops.csv")) {
      EXPECT_LT(std::stoul(row.substr(0, row.find(','))), n);
    }
    database.forEachRemovedVoxel(
      [](size_t session, const Eigen::Vector3d &) { EXPECT_EQ(session, 0u); });
    EXPECT_EQ(readLines(directory + "/map/poses.csv").size(), n);
    const auto map = database.writeMap();
    EXPECT_GT(map.tiles.tile_num, 0u);
    EXPECT_FALSE(std::filesystem::exists(directory + "/map/stale_tiles.csv"));
  }
  const auto first = countBoxes(directory);
  EXPECT_GT(first[1], 150u);  // back
  EXPECT_LT(first[2], 20u);   // gone with the second drive
  // the same map as the first drive's alone, written whole
  {
    const std::string fresh = (root / "fresh").string();
    mapping::MapDatabase database(fresh, params);
    addDrive(database, root / "fresh_drives", "first", changingScene(true));
    database.writeMap();
    EXPECT_EQ(countBoxes(fresh), first);
  }
  // reopened, the second drive added again under its name: as before its removal
  mapping::MapDatabase database(directory, params);
  addDrive(database, root, "second", changingScene(false));
  database.writeMap();
  const auto again = countBoxes(directory);
  EXPECT_LT(again[1], 20u);
  EXPECT_GT(again[2], 150u);
  std::filesystem::remove_all(root);
}

// Removing a drive between others: the later drives' submap indices (their loops, what they saw
// through) move down, and they keep leaving out what they saw through, also reopened.
TEST(MapDatabase, RemovesADriveBetweenOthers)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_remove_middle";
  std::filesystem::remove_all(root);
  mapping::MapDatabase::Params params;  // 3 candidates: loops between the later drives too
  const std::string directory = (root / "database").string();
  std::vector<std::string> kept_loops;  // of the loops.csv rows, from and to as after the removal
  std::vector<Eigen::Vector3d> third_removed;
  size_t n = 0;
  // the scenes off the voxels' grid: on it (the ground at z = 0 exactly), the search's score of an
  // alignment with a little roll falls by half, and a pose turned half round fits better
  auto scene = [](bool first) {
    auto points = changingScene(first);
    for (auto & p : points) {
      p += Eigen::Vector3d(0.013, 0.021, 0.037);
    }
    return points;
  };
  {
    mapping::MapDatabase database(directory, params);
    addDrive(database, root, "first", scene(true));
    n = database.poses().size();  // a drive's submaps
    addDrive(database, root, "second", scene(false));
    addDrive(database, root, "third", scene(false));
    addDrive(database, root, "fourth", scene(false));
    EXPECT_EQ(database.poses().size(), 4 * n);
    database.writeMap();
    const auto before = countBoxes(directory);
    EXPECT_LT(before[1], 20u);
    EXPECT_GT(before[2], 150u);
    for (const auto & row : readLines(directory + "/loops.csv")) {
      std::stringstream stream(row);
      std::string from, to, rest;
      std::getline(stream, from, ',');
      std::getline(stream, to, ',');
      std::getline(stream, rest);
      const size_t f = std::stoul(from), t = std::stoul(to);
      auto inSecond = [&](size_t i) { return i >= n && i < 2 * n; };
      if (!inSecond(f) && !inSecond(t)) {
        kept_loops.push_back(
          std::to_string(f < n ? f : f - n) + "," + std::to_string(t < n ? t : t - n) + "," + rest);
      }
    }
    // of them, from a drive after the removed one (both their indices move)
    EXPECT_TRUE(std::any_of(kept_loops.begin(), kept_loops.end(), [&](const std::string & row) {
      return std::stoul(row.substr(0, row.find(','))) >= n;
    }));
    database.forEachRemovedVoxel([&](size_t session, const Eigen::Vector3d & centre) {
      if (session == 2) {
        third_removed.push_back(centre);
      }
    });
    EXPECT_GT(third_removed.size(), 10u);
    EXPECT_THROW(database.remove("fifth"), std::invalid_argument);
    database.remove("second");
    EXPECT_EQ(database.names(), (std::vector<std::string>{"first", "third", "fourth"}));
    ASSERT_EQ(database.poses().size(), 3 * n);
    EXPECT_EQ(readLines(directory + "/loops.csv"), kept_loops);
    std::vector<Eigen::Vector3d> removed;
    database.forEachRemovedVoxel([&](size_t session, const Eigen::Vector3d & centre) {
      if (session == 1) {
        removed.push_back(centre);
      }
    });
    ASSERT_EQ(removed.size(), third_removed.size());
    for (size_t i = 0; i < removed.size(); ++i) {
      EXPECT_LT((removed[i] - third_removed[i]).norm(), 0.05);
    }
    for (const auto & row : readLines(directory + "/sessions/third/removed_index.csv")) {
      const size_t submap = std::stoul(row.substr(0, row.find(',')));
      EXPECT_GE(submap, n);
      EXPECT_LT(submap, 2 * n);
    }
    database.writeMap();
  }
  const auto written = countBoxes(directory);
  EXPECT_LT(written[1], 20u);  // the third drive saw it gone
  EXPECT_GT(written[2], 150u);
  // reopened and written whole: the same
  std::filesystem::remove(directory + "/map/poses.csv");
  mapping::MapDatabase reopened(directory, params);
  EXPECT_EQ(reopened.sessionNum(), 3u);
  reopened.writeMap();
  EXPECT_EQ(countBoxes(directory), written);
  std::filesystem::remove_all(root);
}

// A finalized drive cannot be removed; a draft added after it can, and the finalized tiles stay.
TEST(MapDatabase, RemovesADraftOfAFrozenMap)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_remove_frozen";
  std::filesystem::remove_all(root);
  mapping::MapDatabase::Params params;
  params.loops.max_candidates = 1;
  const std::string directory = (root / "database").string();
  mapping::MapDatabase database(directory, params);
  addDrive(database, root, "first", changingScene(true));
  database.freeze();
  const auto frozen = tileContents(directory);
  const Pose held = database.poses()[0];
  addDrive(database, root, "second", changingScene(false));
  database.writeMap();
  EXPECT_THROW(database.remove("first"), std::logic_error);
  EXPECT_EQ(database.sessionNum(), 2u);
  const auto result = database.remove("second");
  EXPECT_EQ(result.summary.iterations, 0);  // nothing left to move
  EXPECT_EQ(database.sessionNum(), 1u);
  EXPECT_EQ(database.frozenNum(), 1u);
  EXPECT_LT((database.poses()[0].position - held.position).norm(), 1e-12);
  database.writeMap();
  EXPECT_EQ(tileContents(directory), frozen);
  std::filesystem::remove_all(root);
}

// Removing the only drive leaves an empty database: its tiles are gone, and the next drive starts
// it again (its own GNSS heights' reference).
TEST(MapDatabase, RemovesTheOnlyDrive)
{
  const auto root = std::filesystem::temp_directory_path() / "amcl_3d_test_database_remove_only";
  std::filesystem::remove_all(root);
  const auto scene = boxes();
  const std::string session = (root / "first").string();
  {
    mapping::SubmapWriter writer({}, session, Eigen::Vector3d::Zero());
    writer.add(0, Pose(), scanAt(scene, Pose()));
    writer.finish();
  }
  const std::string directory = (root / "database").string();
  {
    mapping::MapDatabase database(directory, mapping::MapDatabase::Params());
    database.add({"first", session, {}, {}});
    EXPECT_GT(database.writeMap().tiles.tile_num, 0u);
    database.remove("first");
    EXPECT_EQ(database.sessionNum(), 0u);
    EXPECT_TRUE(database.poses().empty());
    database.writeMap();
    EXPECT_TRUE(tileContents(directory).empty());
    // the next drive's GNSS heights may be of another reference
    mapping::MapDatabase::SessionInput input{"first", session, {}, {}};
    input.gnss_height = "geoid egm2008-1";
    database.add(input);
    EXPECT_EQ(database.poses().size(), 1u);
    EXPECT_GT(database.writeMap().tiles.tile_num, 0u);
    database.remove("first");
  }
  // reopened empty, the same
  mapping::MapDatabase database(directory, mapping::MapDatabase::Params());
  EXPECT_EQ(database.sessionNum(), 0u);
  database.add({"first", session, {}, {}});
  EXPECT_EQ(
    readLines(directory + "/sessions.csv"),
    std::vector<std::string>{"first,../first,ellipsoidal,0"});
  std::filesystem::remove_all(root);
}

// The matches to the reference map of the drive removed go with it; the others' move down.
TEST(MapDatabase, RemovesADriveJoinedToAReferenceMap)
{
  const auto root =
    std::filesystem::temp_directory_path() / "amcl_3d_test_database_remove_reference";
  std::filesystem::remove_all(root);
  const auto reference = boxes();
  writeMap((root / "reference").string(), reference);
  Pose truth;
  truth.position = Eigen::Vector3d(25.0, 0.0, 0.0);
  const std::string submaps = (root / "drive").string();
  {
    mapping::SubmapWriter writer({}, submaps, Eigen::Vector3d::Zero());
    Pose next = truth;
    next.position.x() += 1.0;
    writer.add(0, truth, scanAt(reference, truth));
    writer.add(1000000000, next, scanAt(reference, next));
    writer.finish();
  }
  mapping::GnssMeasurement gnss;
  gnss.stamp = 1;
  gnss.position = truth.position;
  gnss.covariance = Eigen::Matrix3d::Identity() * 0.25;
  const std::string directory = (root / "database").string();
  mapping::MapDatabase database(directory, mapping::MapDatabase::Params{});
  database.setReference((root / "reference").string());
  database.add({"a", submaps, {gnss}, {}});
  database.add({"b", submaps, {gnss}, {}});
  auto submapsOfMatches = [&] {
    std::vector<size_t> submaps;
    for (const auto & row : readLines(directory + "/matches.csv")) {
      submaps.push_back(std::stoul(row.substr(0, row.find(','))));
    }
    return submaps;
  };
  ASSERT_EQ(database.poses().size(), 2u);
  EXPECT_EQ(submapsOfMatches(), (std::vector<size_t>{0, 1}));
  const auto result = database.remove("a");
  EXPECT_EQ(result.map_match_num, 1u);
  EXPECT_EQ(submapsOfMatches(), std::vector<size_t>{0});
  EXPECT_LT((database.poses()[0].position - truth.position).norm(), 0.05);
  mapping::MapDatabase reopened(directory, mapping::MapDatabase::Params{});
  EXPECT_EQ(reopened.names(), std::vector<std::string>{"b"});
  std::filesystem::remove_all(root);
}

namespace
{
struct Box
{
  Eigen::Vector3d lower;
  Eigen::Vector3d upper;
};

/// Points every `spacing` on the surface of a box.
std::vector<Eigen::Vector3d> surface(const Box & box, double spacing)
{
  std::vector<Eigen::Vector3d> points;
  const Eigen::Vector3d size = box.upper - box.lower;
  for (double a = 0.0; a <= size.x(); a += spacing) {
    for (double b = 0.0; b <= size.y(); b += spacing) {
      points.push_back(box.lower + Eigen::Vector3d(a, b, size.z()));
    }
    for (double c = 0.0; c <= size.z(); c += spacing) {
      points.push_back(box.lower + Eigen::Vector3d(a, 0.0, c));
      points.push_back(box.lower + Eigen::Vector3d(a, size.y(), c));
    }
  }
  for (double b = 0.0; b <= size.y(); b += spacing) {
    for (double c = 0.0; c <= size.z(); c += spacing) {
      points.push_back(box.lower + Eigen::Vector3d(0.0, b, c));
      points.push_back(box.lower + Eigen::Vector3d(size.x(), b, c));
    }
  }
  return points;
}

/// The points a LiDAR at `origin` sees of the ground (z = 0) and `boxes` (every 0.5 deg of
/// azimuth, every 1 deg of elevation from -25 to 15 deg, up to 60 m).
mapping::ScanRays raycast(const Eigen::Vector3d & origin, const std::vector<Box> & boxes)
{
  mapping::ScanRays rays;
  rays.origin = origin;
  for (double azimuth = 0.0; azimuth < 360.0; azimuth += 0.5) {
    for (double elevation = -25.0; elevation <= 15.0; elevation += 1.0) {
      const double a = azimuth * M_PI / 180.0, e = elevation * M_PI / 180.0;
      const Eigen::Vector3d d(std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e));
      double nearest = 60.0;
      if (d.z() < 0.0) {
        nearest = std::min(nearest, -origin.z() / d.z());
      }
      for (const auto & box : boxes) {  // slabs
        double enter = 0.0, leave = nearest;
        for (int axis = 0; axis < 3; ++axis) {
          double t0 = (box.lower[axis] - origin[axis]) / d[axis];
          double t1 = (box.upper[axis] - origin[axis]) / d[axis];
          enter = std::max(enter, std::min(t0, t1));
          leave = std::min(leave, std::max(t0, t1));
        }
        if (enter <= leave) {
          nearest = enter;
        }
      }
      if (nearest < 60.0) {
        rays.points.push_back(origin + nearest * d);
      }
    }
  }
  return rays;
}

bool inside(const Eigen::Vector3d & p, const Box & box, double margin)
{
  return (p.array() >= box.lower.array() - margin).all() &&
         (p.array() <= box.upper.array() + margin).all();
}
}  // namespace

// A wall and the ground stay; a box of the map that is gone now is removed, a new box is added,
// and the map's tiles are rewritten with it.
TEST(MapChange, RemovesWhatIsGoneAndAddsWhatIsNew)
{
  const Box wall{{-30.0, 15.0, 0.0}, {30.0, 15.5, 5.0}};
  const Box gone{{4.0, -7.0, 0.0}, {6.0, -5.0, 2.0}};
  const Box fresh{{-6.0, -7.0, 0.0}, {-4.0, -5.0, 2.0}};
  std::vector<Eigen::Vector3d> map = surface(wall, 0.1);
  const auto gone_points = surface(gone, 0.1);
  map.insert(map.end(), gone_points.begin(), gone_points.end());
  for (double x = -80.0; x <= 80.0; x += 0.2) {  // as far as the rays reach
    for (double y = -60.0; y <= 60.0; y += 0.2) {
      map.emplace_back(x, y, 0.0);
    }
  }
  mapping::MapChangeDetector detector(mapping::MapChangeDetector::Params{});
  detector.addMap(map);
  const auto changes = detector.detect(21, [&](size_t i) {
    return raycast(Eigen::Vector3d(-20.0 + 2.0 * i, 0.0, 2.0), {wall, fresh});
  });
  // removed: only the box that is gone, its sides above the ground's voxels (not its top: no ray
  // hits anything beyond it at that height, so the space above it stays unobserved)
  size_t removed_high = 0;
  for (const auto & v : changes.removed) {
    const Eigen::Vector3d center = (v.cast<double>() + Eigen::Vector3d::Constant(0.5)) * 0.5;
    EXPECT_TRUE(inside(center, gone, 0.5)) << center.transpose();
    removed_high += center.z() > 1.0 && center.z() < 2.0 ? 1 : 0;
  }
  EXPECT_GE(removed_high, 12u);  // of the 24 voxels of its sides from 1 to 2 m

  // a scan that cannot be read the second time (in the threads ray casting): the exception
  // reaches the caller
  mapping::MapChangeDetector failing(mapping::MapChangeDetector::Params{});
  failing.addMap(map);
  std::atomic<int> reads{0};
  EXPECT_THROW(
    failing.detect(
      21,
      [&](size_t i) {
        if (i == 7 && reads++ == 1) {
          throw std::runtime_error("no scan");
        }
        return raycast(Eigen::Vector3d(-20.0 + 2.0 * i, 0.0, 2.0), {wall, fresh});
      }),
    std::runtime_error);

  // added: only the new box
  ASSERT_FALSE(changes.added_points.empty());
  for (const auto & p : changes.added_points) {
    EXPECT_TRUE(inside(p, fresh, 0.25)) << p.transpose();
  }

  // the tiles rewritten
  const std::string original = temporaryDirectory("amcl_3d_test_change_map");
  const std::string updated = temporaryDirectory("amcl_3d_test_change_updated");
  writeMap(original, map);
  const mapping::TileMap tiles(original);
  mapping::MapUpdateParams update;
  update.min_changed_voxels = 1;  // the boxes are small
  const auto statistics =
    mapping::updateTileMap(tiles, Eigen::Vector3d::Zero(), detector, changes, updated, update);
  EXPECT_EQ(statistics.tiles, tiles.tiles().size());
  EXPECT_GT(statistics.removed_points, 0u);
  EXPECT_EQ(statistics.added_points, changes.added_points.size());
  // the points of the removed voxels dropped, and only those
  std::set<std::array<int, 3>> removed;
  for (const auto & v : changes.removed) {
    removed.insert({v.x(), v.y(), v.z()});
  }
  auto in_removed = [&](const Eigen::Vector3d & p) {
    const Eigen::Vector3i v = detector.voxelOf(p);
    return removed.count({v.x(), v.y(), v.z()}) > 0;
  };
  const auto stored = readMap(original);  // in float: the boxes' points lie on voxel faces
  EXPECT_EQ(
    statistics.removed_points,
    static_cast<size_t>(std::count_if(stored.begin(), stored.end(), in_removed)));
  const auto result = readMap(updated);
  size_t left = 0, fresh_found = 0;
  for (const auto & p : result) {
    left += in_removed(p) && !inside(p, fresh, 0.25) ? 1 : 0;
    fresh_found += inside(p, fresh, 0.25) && p.z() > 0.25 ? 1 : 0;
  }
  EXPECT_EQ(left, 0u);
  size_t fresh_added = 0;
  for (const auto & p : changes.added_points) {
    fresh_added += p.z() > 0.25 ? 1 : 0;
  }
  EXPECT_EQ(fresh_found, fresh_added);
  EXPECT_EQ(result.size(), map.size() - statistics.removed_points + statistics.added_points);
  std::filesystem::remove_all(original);
  std::filesystem::remove_all(updated);
}

// The map built from the scans themselves: a vehicle that drives by is removed (it is seen through
// where it was), the wall, a parked vehicle and the ground stay.
TEST(MapChange, RemovesWhatMovedThroughTheMapOfTheScans)
{
  const Box wall{{-30.0, 15.0, 0.0}, {30.0, 15.5, 5.0}};
  const Box parked{{-3.0, 8.0, 0.0}, {1.5, 9.8, 1.5}};
  auto vehicle = [](size_t i) {  // oncoming, 4 m per scan
    const double x = 30.0 - 4.0 * i;
    return Box{{x, -6.0, 0.0}, {x + 4.5, -4.2, 1.5}};
  };
  std::vector<mapping::ScanRays> scans;
  for (size_t i = 0; i < 16; ++i) {
    scans.push_back(
      raycast(Eigen::Vector3d(-15.0 + 2.0 * i, 0.0, 2.0), {wall, parked, vehicle(i)}));
  }
  std::vector<Eigen::Vector3d> map;
  for (const auto & scan : scans) {
    map.insert(map.end(), scan.points.begin(), scan.points.end());
  }
  mapping::MapChangeDetector::Params params;
  params.voxel_size = 0.25;
  params.max_removed_occupancy = 0.2;
  mapping::MapChangeDetector detector(params);
  detector.addMap(map);
  const auto changes = detector.detect(
    scans.size(), [&](size_t i) { return scans[i]; }, false);
  EXPECT_TRUE(changes.added.empty());
  std::set<std::array<int, 3>> removed;
  for (const auto & v : changes.removed) {
    removed.insert({v.x(), v.y(), v.z()});
  }
  const Box swept{{-60.0, -6.0, 0.0}, {60.0, -4.2, 1.5}};  // where the vehicle drove
  size_t vehicle_points = 0, vehicle_removed = 0;
  for (const auto & p : map) {
    const Eigen::Vector3i v = detector.voxelOf(p);
    const bool is_removed = removed.count({v.x(), v.y(), v.z()}) > 0;
    if (p.z() > 0.01 && inside(p, swept, 0.01)) {  // the vehicle; its lowest voxel may stay
      vehicle_points += p.z() > 0.5 ? 1 : 0;
      vehicle_removed += p.z() > 0.5 && is_removed ? 1 : 0;
    } else {
      EXPECT_FALSE(is_removed) << p.transpose();  // the ground, the wall, the parked vehicle
    }
  }
  ASSERT_GT(vehicle_points, 0u);
  EXPECT_GT(vehicle_removed, vehicle_points * 7 / 10)
    << vehicle_removed << " of " << vehicle_points;
}

// Region by region, the same changes as at once.
TEST(MapChange, FindsTheSameChangesRegionByRegion)
{
  const Box wall{{-30.0, 15.0, 0.0}, {30.0, 15.5, 5.0}};
  const Box gone{{4.0, -7.0, 0.0}, {6.0, -5.0, 2.0}};
  const Box fresh{{-6.0, -7.0, 0.0}, {-4.0, -5.0, 2.0}};
  std::vector<Eigen::Vector3d> map = surface(wall, 0.1);
  const auto gone_points = surface(gone, 0.1);
  map.insert(map.end(), gone_points.begin(), gone_points.end());
  for (double x = -80.0; x <= 80.0; x += 0.2) {
    for (double y = -60.0; y <= 60.0; y += 0.2) {
      map.emplace_back(x, y, 0.0);
    }
  }
  std::vector<mapping::ScanRays> scans;
  std::vector<Eigen::Vector3d> origins;
  for (size_t i = 0; i < 21; ++i) {
    scans.push_back(raycast(Eigen::Vector3d(-20.0 + 2.0 * i, 0.0, 2.0), {wall, fresh}));
    origins.push_back(scans.back().origin);
  }
  const mapping::MapChangeDetector::Params params;
  mapping::MapChangeDetector detector(params);
  detector.addMap(map);
  auto scan = [&](size_t i) { return scans[i]; };
  const auto at_once = detector.detect(scans.size(), scan);
  const auto by_region = mapping::detectByRegion(
    params, 7.0, origins,  // not a multiple of the voxels
    [&](
      const Eigen::AlignedBox2d &,
      const std::function<void(const std::vector<Eigen::Vector3d> &)> & add) { add(map); },
    scan);
  auto sorted = [](std::vector<Eigen::Vector3i> voxels) {
    std::vector<std::array<int, 3>> keys;
    for (const auto & v : voxels) {
      keys.push_back({v.x(), v.y(), v.z()});
    }
    std::sort(keys.begin(), keys.end());
    return keys;
  };
  ASSERT_FALSE(at_once.removed.empty());
  ASSERT_FALSE(at_once.added.empty());
  EXPECT_EQ(sorted(by_region.removed), sorted(at_once.removed));
  EXPECT_EQ(sorted(by_region.added), sorted(at_once.added));
  EXPECT_EQ(by_region.added_points.size(), at_once.added_points.size());
}

// The thickness of a wall and a floor of points with a Gaussian spread across them, a pole (not a
// surface), and the offset between two sources' walls.
TEST(MapQuality, ThicknessAndOffsets)
{
  std::mt19937 random(7);
  std::normal_distribution<float> noise(0.0f, 0.02f);
  std::uniform_real_distribution<float> along(0.0f, 1.0f);
  std::vector<Eigen::Vector3f> points;
  std::vector<uint16_t> sources;
  for (int x = 0; x < 10; ++x) {
    for (int i = 0; i < 400; ++i) {
      // a wall at y = 5.5 (source 0), and 0.1 m behind it (source 1), voxels x in [0, 10)
      const uint16_t source = static_cast<uint16_t>(i % 2);
      points.emplace_back(
        x + along(random), 5.5f + 0.1f * source + noise(random), 2.0f + along(random));
      sources.push_back(source);
      // a floor at z = 0.5, source 0
      points.emplace_back(x + along(random), 2.0f + along(random), 0.5f + noise(random));
      sources.push_back(0);
    }
  }
  for (int i = 0; i < 400; ++i) {  // a pole in voxel (20, 20, 0..1)
    points.emplace_back(20.5f + noise(random), 20.5f + noise(random), along(random));
    sources.push_back(0);
  }
  mapping::MapQualityParams params;
  mapping::MapQuality quality(2);
  mapping::measureMapQuality(points, sources, params, 4, &quality);
  ASSERT_EQ(quality.thickness.walls.size(), 10u);
  ASSERT_EQ(quality.thickness.ground.size(), 10u);
  // a Gaussian's 5th to 95th percentiles: 3.29 sigma; the two walls together: wider
  for (const float t : quality.thickness.ground) {
    EXPECT_NEAR(t, 3.29 * 0.02, 0.012);
  }
  for (const float t : quality.thickness.walls) {
    EXPECT_GT(t, 0.12);
  }
  ASSERT_EQ(quality.source_thickness[0].walls.size(), 10u);
  ASSERT_EQ(quality.source_thickness[1].walls.size(), 10u);
  for (const float t : quality.source_thickness[1].walls) {
    EXPECT_NEAR(t, 3.29 * 0.02, 0.012);
  }
  // the floor is source 0's alone
  EXPECT_EQ(quality.source_thickness[0].ground.size(), 10u);
  EXPECT_TRUE(quality.source_thickness[1].ground.empty());
  const auto & offset = quality.pair_offset[quality.pairIndex(0, 1)];
  ASSERT_EQ(offset.walls.size(), 10u);
  EXPECT_TRUE(offset.ground.empty());
  for (const float d : offset.walls) {
    EXPECT_NEAR(d, 0.1, 0.01);
  }
  const auto summary = mapping::summarize(offset.walls);
  EXPECT_EQ(summary.num, 10u);
  EXPECT_NEAR(summary.median, 0.1, 0.01);

  // the same values on any number of threads, and with all the points of one source
  mapping::MapQuality one(2);
  mapping::measureMapQuality(points, sources, params, 1, &one);
  EXPECT_EQ(one.thickness.walls, quality.thickness.walls);
  mapping::MapQuality single(1);
  mapping::measureMapQuality(points, {}, params, 4, &single);
  EXPECT_EQ(single.thickness.walls, quality.thickness.walls);
  EXPECT_EQ(single.source_thickness[0].walls, quality.thickness.walls);
  EXPECT_THROW(quality.pairIndex(1, 1), std::out_of_range);
}

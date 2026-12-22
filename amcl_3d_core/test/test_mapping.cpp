#include <gtest/gtest.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "amcl_3d_core/map/cuda_distance_field_map.hpp"
#include "amcl_3d_core/mapping/lidar_odometry.hpp"
#include "amcl_3d_core/mapping/scan_registration.hpp"
#include "amcl_3d_core/mapping/submap_store.hpp"
#include "amcl_3d_core/mapping/voxel_moments_map.hpp"
#include "amcl_3d_core/math.hpp"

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
  std::filesystem::remove_all(directory);
}

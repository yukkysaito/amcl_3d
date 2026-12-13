#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "amcl_3d_core/map/cuda_distance_field_map.hpp"
#include "amcl_3d_core/point_cloud_likelihood/ndt_likelihood.hpp"
#include "test_utils.hpp"

namespace amcl_3d
{
namespace
{
/// Scan points plus points far outside the map and a non finite one.
std::vector<Eigen::Vector3d> makePoints()
{
  std::vector<Eigen::Vector3d> points = test::makeRoomScanPoints();
  points.emplace_back(1e3, -1e3, 50.0);
  points.emplace_back(-1e12, 0.0, 0.0);
  points.emplace_back(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  return points;
}
}  // namespace

TEST(CudaNdtLikelihood, RequiresTheBackend)
{
  NdtLikelihood::Params params;
  params.device = MapParams::Device::kCuda;
  if (CudaDistanceFieldMap::available()) {  // a CUDA build and device
    EXPECT_NO_THROW(NdtLikelihood::validate(params));
  } else {
    EXPECT_THROW(NdtLikelihood::validate(params), std::invalid_argument);
  }
}

TEST(CudaNdtLikelihood, MatchesCpu)
{
  if (!CudaDistanceFieldMap::available()) {
    GTEST_SKIP() << "no CUDA device (or built without CUDA)";
  }
  // far from the origin as in projected coordinates, adaptive
  const Eigen::Vector3d offset(85000.0, 44000.0, 30.0);
  const PointCloud::Ptr near = test::makeRoomMap();
  PointCloud room;
  for (const auto & p : *near) {
    room.push_back(pcl::PointXYZ(
      static_cast<float>(p.x + offset.x()), static_cast<float>(p.y + offset.y()),
      static_cast<float>(p.z + offset.z())));
  }
  GaussianVoxelMap::Params map_params;
  map_params.resolution = 1.0;
  map_params.min_resolution = 0.5;
  const auto map = std::make_shared<GaussianVoxelMap>(room, map_params);
  NdtLikelihood::Params params;
  params.sigma = 0.1;
  const NdtLikelihood cpu(map, params);
  params.device = MapParams::Device::kCuda;
  const NdtLikelihood gpu(map, params);

  ParticleSet particles = test::makeRoomParticles(1000);
  for (size_t i = 0; i < particles.size(); ++i) {
    Pose pose = particles.pose(i);
    pose.position += offset;
    particles.setPose(i, pose);
  }
  const std::vector<Eigen::Vector3d> points = makePoints();
  const Eigen::VectorXd expected = cpu.logLikelihood(particles, points);
  const Eigen::VectorXd actual = gpu.logLikelihood(particles, points);
  ASSERT_EQ(actual.size(), expected.size());
  for (Eigen::Index i = 0; i < expected.size(); ++i) {
    // single precision on both, in another order; the GPU finds the cell in single precision too,
    // which only matters at the cut edge of a footprint
    EXPECT_NEAR(actual(i), expected(i), 1e-4 * std::abs(expected(i)) + 1e-3);
  }
  EXPECT_NE(gpu.description().find("GPU"), std::string::npos);
  EXPECT_TRUE(gpu.logLikelihood(particles, {}).isZero());
}
}  // namespace amcl_3d

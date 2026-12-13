#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <vector>

#include <Eigen/Eigenvalues>

#include "amcl_3d_core/map/distance_field_map.hpp"
#include "amcl_3d_core/map/gaussian_voxel_map.hpp"
#include "amcl_3d_core/map/kdtree_map.hpp"
#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/measurement_model/point_cloud_measurement_model.hpp"
#include "amcl_3d_core/measurement_model/pose_measurement_model.hpp"
#include "amcl_3d_core/point_cloud_likelihood/likelihood_field.hpp"
#include "amcl_3d_core/point_cloud_likelihood/ndt_likelihood.hpp"
#include "amcl_3d_core/point_cloud_likelihood/point_cloud_likelihood_factory.hpp"
#include "test_utils.hpp"

namespace amcl_3d
{
namespace
{
std::shared_ptr<const PointCloudMap> roomField(double max_distance)
{
  return std::make_shared<DistanceFieldMap>(
    *test::makeRoomMap(), DistanceFieldMap::Params{0.1, max_distance});
}
/// Points on the plane z = z0 spread over [x0, x0 + size) x [y0, y0 + size), 0.1 m apart.
PointCloud makePlanePatch(double x0, double y0, double z0, double size = 1.0)
{
  PointCloud cloud;
  for (double x = 0.05; x < size; x += 0.1) {
    for (double y = 0.05; y < size; y += 0.1) {
      cloud.push_back(pcl::PointXYZ(
        static_cast<float>(x0 + x), static_cast<float>(y0 + y), static_cast<float>(z0)));
    }
  }
  return cloud;
}

GaussianVoxelMap::Params voxelParams(double resolution, double min_resolution, size_t min_point_num)
{
  GaussianVoxelMap::Params params;
  params.resolution = resolution;
  params.min_resolution = min_resolution;
  params.min_point_num = min_point_num;
  return params;
}
}  // namespace

TEST(GaussianVoxelMap, EstimatesTheDistributionOfEachVoxel)
{
  PointCloud cloud = makePlanePatch(0.0, 0.0, 0.5);
  cloud.push_back(pcl::PointXYZ(5.5f, 5.5f, 5.5f));  // a voxel with too few points
  const GaussianVoxelMap map(cloud, voxelParams(1.0, 1.0, 6));
  ASSERT_EQ(map.voxels().size(), 1u);
  const auto & voxel = map.voxels()[0];
  EXPECT_TRUE(voxel.corner.isZero());
  EXPECT_EQ(voxel.size, 1.0);
  EXPECT_EQ(voxel.point_num, 100u);
  EXPECT_TRUE(voxel.mean.isApprox(Eigen::Vector3d(0.5, 0.5, 0.5), 1e-6));
  // uniform spacing of 0.1 m over 1 m: variance (1 - 0.1^2) / 12 in x and y, flat in z
  EXPECT_NEAR(voxel.covariance(0, 0), 0.99 / 12.0, 1e-6);
  EXPECT_NEAR(voxel.covariance(1, 1), 0.99 / 12.0, 1e-6);
  EXPECT_NEAR(voxel.covariance(2, 2), 0.0, 1e-9);
}

TEST(GaussianVoxelMap, SplitsTheVoxelsThatAreNotOneSurface)
{
  // a 2 m floor and, over its first half, a wall at x = 0.95: the root voxel is neither planar
  // nor linear; its octants are planes (or too sparse to split further)
  PointCloud cloud = makePlanePatch(0.0, 0.0, 0.05, 2.0);
  for (double y = 0.05; y < 2.0; y += 0.1) {
    for (double z = 0.15; z < 1.0; z += 0.1) {
      cloud.push_back(pcl::PointXYZ(0.95f, static_cast<float>(y), static_cast<float>(z)));
    }
  }
  const GaussianVoxelMap fixed(cloud, voxelParams(2.0, 0.0, 6));  // 0: no split
  ASSERT_EQ(fixed.voxels().size(), 1u);
  EXPECT_EQ(fixed.params().min_resolution, 2.0);
  const GaussianVoxelMap adaptive(cloud, voxelParams(2.0, 0.5, 6));
  ASSERT_GT(adaptive.voxels().size(), 1u);
  size_t point_num = 0;
  for (const auto & voxel : adaptive.voxels()) {
    EXPECT_LE(voxel.size, 1.0);
    EXPECT_GE(voxel.size, 0.5);
    EXPECT_TRUE((voxel.mean - voxel.corner).minCoeff() >= 0.0);
    EXPECT_TRUE((voxel.mean - voxel.corner).maxCoeff() <= voxel.size);
    // one surface, but at min_resolution (the corner, where floor and wall meet)
    const Eigen::Vector3d l =
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(voxel.covariance).eigenvalues();
    EXPECT_TRUE(l(0) <= 0.05 * l(1) + 1e-12 || voxel.size == 0.5);
    point_num += voxel.point_num;
  }
  EXPECT_EQ(point_num, cloud.size());  // dense: no point dropped
  // a plane alone stays one distribution
  const GaussianVoxelMap plane(makePlanePatch(0.0, 0.0, 0.05, 2.0), voxelParams(2.0, 0.5, 6));
  EXPECT_EQ(plane.voxels().size(), 1u);
}

TEST(GaussianVoxelMap, IsAccurateInLargeCoordinates)
{
  // UTM-like coordinates (exactly representable in single precision at this spacing): no
  // cancellation in the covariance
  const GaussianVoxelMap map(makePlanePatch(400000.0, 1000000.0, 30.5), voxelParams(1.0, 1.0, 6));
  ASSERT_EQ(map.voxels().size(), 1u);
  EXPECT_LT(map.voxels()[0].covariance(2, 2), 1e-9);
  // within the grid range up to the largest UTM northing
  EXPECT_NO_THROW(GaussianVoxelMap(makePlanePatch(500000.0, 9990000.0, 0.0), {}));
}

TEST(GaussianVoxelMap, RejectsInvalidInputs)
{
  EXPECT_THROW(
    GaussianVoxelMap(makePlanePatch(0, 0, 0), voxelParams(0.0, 0.0, 6)), std::invalid_argument);
  EXPECT_THROW(
    GaussianVoxelMap(makePlanePatch(0, 0, 0), voxelParams(1.0, 1.0, 0)), std::invalid_argument);
  EXPECT_THROW(
    GaussianVoxelMap(makePlanePatch(0, 0, 0), voxelParams(1.0, 0.3, 6)),
    std::invalid_argument);  // not resolution / 2^n
  EXPECT_THROW(
    GaussianVoxelMap(makePlanePatch(0, 0, 0), voxelParams(1.0, 2.0, 6)), std::invalid_argument);
  EXPECT_THROW(
    GaussianVoxelMap(makePlanePatch(0, 0, 0), voxelParams(1.0, 1.0, 101)),
    std::invalid_argument);  // no voxel left
  EXPECT_THROW(
    GaussianVoxelMap(makePlanePatch(1e7, 0, 0), voxelParams(0.001, 0.001, 1)),
    std::invalid_argument);  // beyond the grid range
}

TEST(NdtLikelihood, ScoresTheMahalanobisDistanceToTheSurface)
{
  const auto map =
    std::make_shared<GaussianVoxelMap>(makePlanePatch(0.0, 0.0, 0.5), voxelParams(1.0, 1.0, 6));
  NdtLikelihood::Params params;
  params.sigma = 0.2;
  params.max_mahalanobis_distance = 5.0;
  const NdtLikelihood ndt(map, params);

  EXPECT_NEAR(ndt.scorePoint(Eigen::Vector3d(0.5, 0.5, 0.5)), 0.0, 1e-6);
  // 0.2 m off the plane: one standard deviation (the plane itself has no spread in z)
  EXPECT_NEAR(ndt.scorePoint(Eigen::Vector3d(0.5, 0.5, 0.7)), 1.0, 1e-5);
  // along the plane, the spread of the voxel makes the same offset much cheaper
  const double along = 0.2 * 0.2 / (0.99 / 12.0 + 0.2 * 0.2);
  EXPECT_NEAR(ndt.scorePoint(Eigen::Vector3d(0.7, 0.5, 0.5)), along, 1e-6);
  // far: clipped
  EXPECT_DOUBLE_EQ(ndt.scorePoint(Eigen::Vector3d(0.5, 0.5, 3.0)), 25.0);
}

/// What scorePoint() computes with its lookup, by brute force: the clipped minimum over the
/// distributions whose voxel, grown by the clipping distance, meets the lookup cell of the point
/// (half a voxel, at least the smallest one, aligned to the map's grid).
double bruteForceScore(
  const GaussianVoxelMap & map, const NdtLikelihood::Params & params, const Eigen::Vector3d & point)
{
  const double cell = std::max(map.params().min_resolution, map.params().resolution / 2.0);
  const double margin = params.max_mahalanobis_distance * params.sigma;
  const Eigen::Array3d point_cell = (point / cell).array().floor();
  double best = params.max_mahalanobis_distance * params.max_mahalanobis_distance;
  for (const auto & voxel : map.voxels()) {
    const Eigen::Array3d low = ((voxel.corner.array() - margin) / cell).floor();
    const Eigen::Array3d high = ((voxel.corner.array() + voxel.size + margin) / cell).floor();
    if ((point_cell < low).any() || (point_cell > high).any()) {
      continue;
    }
    const Eigen::Matrix3d covariance =
      voxel.covariance + params.sigma * params.sigma * Eigen::Matrix3d::Identity();
    const Eigen::Vector3d error = point - voxel.mean;
    best = std::min(best, error.dot(covariance.inverse() * error));
  }
  return best;
}

TEST(NdtLikelihood, ScoresTheBestNearbyDistribution)
{
  // adaptive and fixed maps of the room, points all around it (inside, on the walls, outside):
  // the lookup misses no distribution of the point's surroundings that scores it below the
  // clipping
  for (const double min_resolution : {1.0, 0.25}) {
    const auto map =
      std::make_shared<GaussianVoxelMap>(*test::makeRoomMap(), voxelParams(1.0, min_resolution, 6));
    for (const double sigma : {0.05, 0.2}) {
      NdtLikelihood::Params params;
      params.sigma = sigma;
      const NdtLikelihood ndt(map, params);
      std::mt19937 rng(7);
      std::uniform_real_distribution<double> coordinate(-2.0, 8.0);
      for (int i = 0; i < 2000; ++i) {
        const Eigen::Vector3d point(coordinate(rng), coordinate(rng), coordinate(rng) / 2.0);
        const double expected = bruteForceScore(*map, params, point);
        EXPECT_NEAR(ndt.scorePoint(point), expected, 1e-4 * std::max(1.0, expected));
      }
    }
  }
}

TEST(NdtLikelihood, IsAccurateInLargeCoordinates)
{
  // the room 400 km from the origin (UTM-like): the distributions are stored in single
  // precision relative to an origin in the map, so the scores keep their accuracy
  const PointCloud::Ptr room = test::makeRoomMap();
  const Eigen::Vector3d offset(400000.0, 4000000.0, 30.0);
  PointCloud far;
  for (const auto & p : *room) {
    far.push_back(pcl::PointXYZ(
      static_cast<float>(p.x + offset.x()), static_cast<float>(p.y + offset.y()),
      static_cast<float>(p.z + offset.z())));
  }
  const auto map = std::make_shared<GaussianVoxelMap>(far, voxelParams(1.0, 0.5, 6));
  const NdtLikelihood ndt(map, NdtLikelihood::Params{});
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> coordinate(0.0, 6.0);
  for (int i = 0; i < 500; ++i) {
    const Eigen::Vector3d point =
      offset + Eigen::Vector3d(coordinate(rng), coordinate(rng), coordinate(rng) / 2.0);
    const double expected = bruteForceScore(*map, NdtLikelihood::Params{}, point);
    EXPECT_NEAR(ndt.scorePoint(point), expected, 1e-3 * std::max(1.0, expected));
  }
}

TEST(NdtLikelihood, SumsThePointScoresOfEachParticle)
{
  const auto map =
    std::make_shared<GaussianVoxelMap>(*test::makeRoomMap(), voxelParams(1.0, 0.5, 6));
  NdtLikelihood::Params params;
  params.thread_num = 1;
  const NdtLikelihood ndt(map, params);
  const ParticleSet particles = test::makeRoomParticles(50);
  const std::vector<Eigen::Vector3d> points = test::makeRoomScanPoints();

  const Eigen::VectorXd values = ndt.logLikelihood(particles, points);
  ASSERT_EQ(values.size(), 50);
  for (size_t i = 0; i < particles.size(); i += 7) {
    const Pose pose = particles.pose(i);
    double sum = 0.0;
    for (const auto & p : points) {
      sum += ndt.scorePoint(pose.orientation * p + pose.position);
    }
    EXPECT_NEAR(values(static_cast<Eigen::Index>(i)), -0.5 * sum, 1e-6 * sum);
  }
  EXPECT_LE(values.maxCoeff(), 0.0);
  params.thread_num = 3;
  EXPECT_EQ(NdtLikelihood(map, params).logLikelihood(particles, points), values);
  EXPECT_NE(ndt.description().find("NDT"), std::string::npos);

  params.sigma = 0.0;
  EXPECT_THROW(NdtLikelihood(map, params), std::invalid_argument);
  EXPECT_THROW(NdtLikelihood(nullptr, NdtLikelihood::Params{}), std::invalid_argument);
}

TEST(PointCloudLikelihoodFactory, BuildsTheSelectedLikelihood)
{
  EXPECT_EQ(
    toPointCloudLikelihoodType("likelihood_field"),
    PointCloudLikelihoodParams::Type::kLikelihoodField);
  EXPECT_EQ(toPointCloudLikelihoodType("ndt"), PointCloudLikelihoodParams::Type::kNdt);
  EXPECT_THROW(toPointCloudLikelihoodType("gicp"), std::invalid_argument);
  EXPECT_THROW(toPointCloudLikelihoodType("icp"), std::invalid_argument);

  const PointCloud::Ptr cloud = test::makeRoomMap();
  PointCloudLikelihoodParams params;
  EXPECT_NE(
    dynamic_cast<const LikelihoodField *>(createPointCloudLikelihood(cloud, params).get()),
    nullptr);
  params.type = PointCloudLikelihoodParams::Type::kNdt;
  EXPECT_NE(
    dynamic_cast<const NdtLikelihood *>(createPointCloudLikelihood(cloud, params).get()), nullptr);

  params.ndt.model.max_mahalanobis_distance = 0.0;
  EXPECT_THROW(validate(params), std::invalid_argument);
  params.type = PointCloudLikelihoodParams::Type::kLikelihoodField;
  EXPECT_NO_THROW(validate(params));  // only the selected type is checked
  params.likelihood_field.model.sigma = -1.0;
  EXPECT_THROW(validate(params), std::invalid_argument);
  EXPECT_THROW(
    createPointCloudLikelihood(PointCloud::Ptr(new PointCloud), PointCloudLikelihoodParams{}),
    std::invalid_argument);
}

TEST(LikelihoodField, IsTheScaledClippedSquaredDistance)
{
  const auto map = std::make_shared<KdTreeMap>(test::makeRoomMap());
  const LikelihoodField likelihood(map, LikelihoodField::Params{0.5, 0.25, 1});
  const ParticleSet particles = test::makeRoomParticles(20);
  const std::vector<Eigen::Vector3d> points = test::makeRoomScanPoints();

  const Eigen::VectorXd expected =
    -map->sumClippedSquaredDistances(particles, points, 0.5, 1) / (2.0 * 0.25 * 0.25);
  const Eigen::VectorXd values = likelihood.logLikelihood(particles, points);
  ASSERT_EQ(values.size(), 20);
  EXPECT_TRUE(values.isApprox(expected));
  EXPECT_LE(values.maxCoeff(), 0.0);
  EXPECT_NE(likelihood.description().find("likelihood field"), std::string::npos);
}

TEST(LikelihoodField, InlierRatioCountsThePointsNearTheMap)
{
  const auto map = std::make_shared<KdTreeMap>(test::makeRoomMap());
  const LikelihoodField likelihood(map, LikelihoodField::Params{1.0, 0.2, 1});
  const std::vector<Eigen::Vector3d> points = test::makeRoomScanPoints();
  Pose pose;  // where the room scan was taken
  pose.position = Eigen::Vector3d(3.0, 2.0, 0.0);
  EXPECT_NEAR(*likelihood.inlierRatio(pose, points, 0.5), 1.0, 1e-12);
  // half of the points 2 m away from everything: not in the map (objects, changes)
  std::vector<Eigen::Vector3d> cluttered = points;
  for (size_t k = 0; k < points.size(); ++k) {
    cluttered.push_back(Eigen::Vector3d(100.0, 100.0, 100.0));
  }
  EXPECT_NEAR(*likelihood.inlierRatio(pose, cluttered, 0.5), 0.5, 1e-12);
  // a pose 3 m off: few points land within 0.5 m of a wall, floor or ceiling
  pose.position = Eigen::Vector3d(3.0, 2.0, 3.0);
  EXPECT_LT(*likelihood.inlierRatio(pose, points, 0.5), 0.5);
  EXPECT_FALSE(likelihood.inlierRatio(pose, {}, 0.5));
}

TEST(NdtLikelihood, InlierRatioCountsThePointsWithinTheMahalanobisDistance)
{
  const auto map =
    std::make_shared<GaussianVoxelMap>(makePlanePatch(0.0, 0.0, 0.5), voxelParams(1.0, 1.0, 6));
  // 0.1, 0.3 and 0.6 m above the plane, measured in meters whatever sigma
  const std::vector<Eigen::Vector3d> points = {
    {0.5, 0.5, 0.6}, {0.5, 0.5, 0.8}, {0.5, 0.5, 1.1}, {0.5, 0.5, 0.5}};
  for (const double sigma : {0.1, 0.2}) {
    NdtLikelihood::Params params;
    params.sigma = sigma;
    const NdtLikelihood ndt(map, params);
    EXPECT_NEAR(*ndt.inlierRatio(Pose{}, points, 0.5), 0.75, 1e-12);
    EXPECT_NEAR(*ndt.inlierRatio(Pose{}, points, 0.2), 0.5, 1e-12);
  }
}

TEST(LikelihoodField, RejectsInconsistentParameters)
{
  EXPECT_THROW(LikelihoodField(nullptr, LikelihoodField::Params{}), std::invalid_argument);
  EXPECT_THROW(
    LikelihoodField(roomField(1.0), LikelihoodField::Params{1.0, 0.0, 1}), std::invalid_argument);
  // the distance field is accurate up to 0.5 m only
  EXPECT_THROW(
    LikelihoodField(roomField(0.5), LikelihoodField::Params{1.0, 0.2, 1}), std::invalid_argument);
  EXPECT_NO_THROW(LikelihoodField(roomField(0.5), LikelihoodField::Params{0.5, 0.2, 1}));
}

TEST(PointCloudMeasurementModel, CountsOnePointAsOneObservation)
{
  const auto likelihood =
    std::make_shared<LikelihoodField>(roomField(1.0), LikelihoodField::Params{});
  const std::vector<Eigen::Vector3d> points = test::makeRoomScanPoints();
  const ParticleSet particles = test::makeRoomParticles(5);

  const LogLikelihood result =
    PointCloudMeasurementModel(likelihood, points).computeLogLikelihood(particles);
  EXPECT_EQ(result.observation_num, points.size());
  EXPECT_EQ(result.values, likelihood->logLikelihood(particles, points));

  EXPECT_THROW(PointCloudMeasurementModel(nullptr, points), std::invalid_argument);
}

namespace
{
/// A GNSS-like fix: x and y observed with 1 m and 2 m std dev, the rest unknown.
PoseWithCovariance horizontalFix()
{
  PoseWithCovariance fix;
  fix.pose.position = Eigen::Vector3d(10.0, 20.0, 30.0);
  fix.pose.orientation = test::yawQuaternion(0.5);
  fix.covariance.diagonal() << 1.0, 4.0, 0.0, 0.0, 0.0, 0.0;  // not positive definite as a whole
  return fix;
}
const PoseObservationParams kHorizontal{{true, true, false, false, false, false}};
}  // namespace

TEST(PoseMeasurementModel, IgnoresTheComponentsItDoesNotObserve)
{
  const PoseMeasurementModel model(horizontalFix(), kHorizontal);
  ParticleSet particles(3);
  Pose pose;
  pose.position = Eigen::Vector3d(11.0, 22.0, 30.0);  // 1 std dev off in x and y
  particles.setPose(0, pose);
  pose.position.z() = -100.0;
  pose.orientation = expMap(Eigen::Vector3d(0.3, -0.2, 2.0));
  particles.setPose(1, pose);
  pose.position.y() = 20.0;
  particles.setPose(2, pose);

  const LogLikelihood log_likelihood = model.computeLogLikelihood(particles);
  EXPECT_NEAR(log_likelihood.values(0), -0.5 * (1.0 + 1.0), 1e-12);
  EXPECT_NEAR(log_likelihood.values(1), log_likelihood.values(0), 1e-12);
  EXPECT_NEAR(log_likelihood.values(2), -0.5, 1e-12);

  LogLikelihoodDerivatives derivatives;
  ASSERT_TRUE(model.computeDerivatives(particles, derivatives));
  EXPECT_TRUE(derivatives.values.isApprox(log_likelihood.values));
  EXPECT_NEAR(derivatives.gradients[2].tail<3>().norm(), 0.0, 1e-12);  // nothing about the rotation
}

TEST(PoseMeasurementModel, SamplesTheObservedComponentsAndKeepsTheOthers)
{
  const PoseMeasurementModel model(horizontalFix(), kHorizontal);
  Pose prior;
  prior.position = Eigen::Vector3d(-50.0, 70.0, 5.0);
  prior.orientation = expMap(Eigen::Vector3d(0.1, -0.05, 1.5));
  RandomGenerator rng(7);
  constexpr int kSampleNum = 20000;
  Eigen::Vector2d sum = Eigen::Vector2d::Zero();
  Eigen::Vector2d squared_sum = Eigen::Vector2d::Zero();
  for (int i = 0; i < kSampleNum; ++i) {
    const std::optional<Pose> sample = model.samplePose(prior, rng);
    ASSERT_TRUE(sample.has_value());
    EXPECT_NEAR(sample->position.z(), prior.position.z(), 1e-9);
    EXPECT_LT(sample->orientation.angularDistance(prior.orientation), 1e-9);
    const Eigen::Vector2d offset = sample->position.head<2>() - Eigen::Vector2d(10.0, 20.0);
    sum += offset;
    squared_sum += offset.cwiseAbs2();
  }
  EXPECT_LT((sum / kSampleNum).norm(), 0.05);
  EXPECT_NEAR(std::sqrt(squared_sum.x() / kSampleNum), 1.0, 0.03);
  EXPECT_NEAR(std::sqrt(squared_sum.y() / kSampleNum), 2.0, 0.06);
}

TEST(PoseMeasurementModel, RejectsInvalidObservations)
{
  EXPECT_THROW(PoseMeasurementModel{horizontalFix()}, std::invalid_argument);  // all components
  EXPECT_THROW(
    (PoseMeasurementModel{horizontalFix(), PoseObservationParams{PoseComponents{}}}),
    std::invalid_argument);  // none
  PoseWithCovariance fix = horizontalFix();
  fix.covariance(2, 2) = std::numeric_limits<double>::quiet_NaN();  // not observed: ignored
  EXPECT_NO_THROW((PoseMeasurementModel{fix, kHorizontal}));
  fix.covariance(1, 1) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((PoseMeasurementModel{fix, kHorizontal}), std::invalid_argument);
  PoseObservationParams negative_floor = kHorizontal;
  negative_floor.outlier_distance = -1.0;
  EXPECT_THROW((PoseMeasurementModel{horizontalFix(), negative_floor}), std::invalid_argument);
}

TEST(PoseMeasurementModel, OutlierFloorBoundsTheLikelihoodOfFarParticles)
{
  PoseObservationParams params = kHorizontal;
  params.outlier_distance = 3.0;
  const PoseMeasurementModel robust(horizontalFix(), params);
  const PoseMeasurementModel gaussian(horizontalFix(), kHorizontal);
  ParticleSet particles(3);
  Pose pose;
  pose.position = Eigen::Vector3d(10.0, 20.0, 0.0);  // on the fix
  particles.setPose(0, pose);
  pose.position.x() = 10.5;  // 0.5 std dev: the floor hardly matters
  particles.setPose(1, pose);
  pose.position.x() = 1000.0;  // an outlier
  particles.setPose(2, pose);

  const Eigen::VectorXd values = robust.computeLogLikelihood(particles).values;
  const double floor = std::exp(-0.5 * 3.0 * 3.0);
  EXPECT_NEAR(values(0), 0.0, 1e-12);  // perfectly explained: 0, as for any MeasurementModel
  EXPECT_NEAR(values(1), gaussian.computeLogLikelihood(particles).values(1), 2.0 * floor);
  EXPECT_NEAR(values(2), std::log(floor / (1.0 + floor)), 1e-9);
}

TEST(PoseMeasurementModel, DerivativesOfTheRobustLikelihoodMatchFiniteDifferences)
{
  PoseObservationParams params;  // all components
  params.outlier_distance = 2.0;
  PoseWithCovariance fix;
  fix.pose.position = Eigen::Vector3d(1.0, 2.0, 3.0);
  fix.pose.orientation = test::yawQuaternion(0.5);
  fix.covariance.diagonal() << 1.0, 1.0, 1.0, 0.04, 0.04, 0.04;
  const PoseMeasurementModel model(fix, params);
  ParticleSet particles(1);
  Pose pose;  // about 2 std dev off, where the Gaussian and the floor weigh alike
  pose.position = Eigen::Vector3d(2.2, 2.5, 2.4);
  pose.orientation = expMap(Eigen::Vector3d(0.1, -0.1, 0.7));
  particles.setPose(0, pose);

  LogLikelihoodDerivatives derivatives;
  ASSERT_TRUE(model.computeDerivatives(particles, derivatives));
  EXPECT_NEAR(derivatives.values(0), model.computeLogLikelihood(particles).values(0), 1e-12);
  constexpr double kStep = 1e-6;
  for (int axis = 0; axis < 6; ++axis) {
    ParticleSet moved(2);
    moved.setPose(0, retract(pose, kStep * Vector6d::Unit(axis)));
    moved.setPose(1, retract(pose, -kStep * Vector6d::Unit(axis)));
    const Eigen::VectorXd values = model.computeLogLikelihood(moved).values;
    // the rotation Jacobian is first order in the rotation error
    EXPECT_NEAR(derivatives.gradients[0](axis), (values(0) - values(1)) / (2.0 * kStep), 0.05)
      << "axis " << axis;
  }
  EXPECT_GE(
    derivatives.hessians[0].selfadjointView<Eigen::Lower>().eigenvalues().minCoeff(), -1e-9);
}

}  // namespace amcl_3d

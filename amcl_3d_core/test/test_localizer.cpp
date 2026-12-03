#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <memory>
#include <stdexcept>

#include "amcl_3d_core/localizer.hpp"
#include "amcl_3d_core/map/distance_field_map.hpp"
#include "amcl_3d_core/map/kdtree_map.hpp"
#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/measurement_model/pose_measurement_model.hpp"
#include "amcl_3d_core/motion_model/twist_motion_model.hpp"
#include "amcl_3d_core/point_cloud_likelihood/likelihood_field.hpp"
#include "amcl_3d_core/point_cloud_likelihood/ndt_likelihood.hpp"
#include "amcl_3d_core/pose_sampler/ground_pose_sampler.hpp"
#include "test_utils.hpp"

namespace amcl_3d
{
namespace
{
Time seconds(double s) { return Time::fromSeconds(s); }

Twist forward(double velocity)
{
  Twist twist;
  twist.linear.x() = velocity;
  return twist;
}

LocalizerParams noiselessParams()
{
  LocalizerParams params;
  params.initial_particle_num = 10;
  params.motion_model.twist = TwistMotionModel::Params{0.0, 0.0, 0.0, 0.0};
  return params;
}
}  // namespace

TEST(Localizer, IntegratesBufferedTwistsPiecewise)
{
  Localizer localizer(noiselessParams());
  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  ASSERT_EQ(localizer.addTwist(forward(1.0), seconds(0.0)), LocalizerStatus::kOk);
  ASSERT_EQ(localizer.addTwist(forward(2.0), seconds(1.0)), LocalizerStatus::kOk);
  ASSERT_EQ(localizer.addTwist(forward(0.0), seconds(3.0)), LocalizerStatus::kOk);
  ASSERT_EQ(
    localizer.addTwist(forward(5.0), seconds(10.0)),
    LocalizerStatus::kOk);  // ahead of the next prediction

  ASSERT_EQ(localizer.predict(seconds(4.0)), LocalizerStatus::kOk);
  EXPECT_NEAR(localizer.estimate().pose.position.x(), 1.0 * 1.0 + 2.0 * 2.0, 1e-9);
  EXPECT_EQ(localizer.stamp(), seconds(4.0));

  ASSERT_EQ(localizer.predict(seconds(11.0)), LocalizerStatus::kOk);
  EXPECT_NEAR(localizer.estimate().pose.position.x(), 5.0 + 5.0, 1e-9);
}

TEST(Localizer, AssumesStopBeforeFirstTwist)
{
  Localizer localizer(noiselessParams());
  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  localizer.addTwist(forward(1.0), seconds(2.0));
  ASSERT_EQ(localizer.predict(seconds(3.0)), LocalizerStatus::kOk);
  EXPECT_NEAR(localizer.estimate().pose.position.x(), 1.0, 1e-9);
}

TEST(Localizer, RejectsOutOfOrderInputs)
{
  Localizer localizer(noiselessParams());
  EXPECT_EQ(localizer.predict(seconds(1.0)), LocalizerStatus::kNotInitialized);
  EXPECT_EQ(localizer.updateWithPointCloud(PointCloud(), seconds(1.0)), LocalizerStatus::kNoMap);

  localizer.initialize(PoseWithCovariance{}, seconds(5.0));
  EXPECT_EQ(localizer.predict(seconds(4.0)), LocalizerStatus::kStaleStamp);
  EXPECT_EQ(localizer.addTwist(forward(1.0), seconds(6.0)), LocalizerStatus::kOk);
  // older than the history, but still the twist at its start
  EXPECT_EQ(localizer.addTwist(forward(1.0), seconds(4.8)), LocalizerStatus::kOk);
  // superseded by the one at 4.8 s before the history starts: never used
  EXPECT_EQ(localizer.addTwist(forward(1.0), seconds(4.5)), LocalizerStatus::kStaleStamp);

  localizer.setPointCloudLikelihood(std::make_shared<LikelihoodField>(
    std::make_shared<KdTreeMap>(test::makeRoomMap()), LikelihoodField::Params{}));
  EXPECT_EQ(
    localizer.updateWithPointCloud(PointCloud(), seconds(7.0)),
    LocalizerStatus::kInvalidMeasurement);
}

/// Synthetic room with a vehicle standing at a known pose.
class RoomLocalizationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    map_ = test::makeRoomMap();
    true_pose_.position = Eigen::Vector3d(3.0, 2.0, 0.0);
    true_pose_.orientation = test::yawQuaternion(0.3);
    scan_ = test::makeScan(*map_, true_pose_);

    params_.random_seed = 42;
    params_.initial_particle_num = 500;
    params_.scan_sample_num = 300;
    params_.motion_model.twist =
      TwistMotionModel::Params{0.0, 0.02, 0.0, 0.005};  // keeps diversity
  }

  /// Likelihood field on a distance field of the room.
  std::shared_ptr<LikelihoodField> distanceFieldLikelihood() const
  {
    return std::make_shared<LikelihoodField>(
      std::make_shared<DistanceFieldMap>(*map_, DistanceFieldMap::Params{0.1, 1.0}),
      LikelihoodField::Params{});
  }

  /// Initial guess off by `offset` [m] in x with the given covariance diagonal.
  PoseWithCovariance initialGuess(double offset, const Vector6d & variance) const
  {
    PoseWithCovariance initial;
    initial.pose.position = true_pose_.position + Eigen::Vector3d(offset, -0.2, 0.0);
    initial.pose.orientation = test::yawQuaternion(0.2);
    initial.covariance.diagonal() = variance;
    return initial;
  }

  /// Feeds the same scan `update_num` times at 10 Hz.
  void runUpdates(Localizer & localizer, int update_num)
  {
    for (int i = 1; i <= update_num; ++i) {
      ASSERT_EQ(
        localizer.updateWithPointCloud(*scan_, seconds(time_ += 0.1)), LocalizerStatus::kOk);
    }
  }

  double positionError(const Localizer & localizer) const
  {
    return (localizer.estimate().pose.position - true_pose_.position).head<2>().norm();
  }
  double yawError(const Localizer & localizer) const
  {
    return test::angleDifference(
      test::yawOf(localizer.estimate().pose.orientation), test::yawOf(true_pose_.orientation));
  }

  PointCloud::Ptr map_;
  PointCloud::Ptr scan_;
  Pose true_pose_;
  LocalizerParams params_;
  double time_ = 0.0;
};

TEST_F(RoomLocalizationTest, ConvergesWithTwoLidarsEachSeeingHalfTheRoom)
{
  Localizer localizer(params_);
  localizer.setPointCloudLikelihood(distanceFieldLikelihood());
  SensorParams rear_params = params_.point_cloud_sensor;
  rear_params.name = "rear";
  const SensorId rear = localizer.addSensor(rear_params);
  PointCloud front_scan, rear_scan;  // in the base frame
  for (const auto & point : scan_->points) {
    (point.x >= 0.0f ? front_scan : rear_scan).push_back(point);
  }
  ASSERT_GT(front_scan.size(), 100u);
  ASSERT_GT(rear_scan.size(), 100u);
  localizer.initialize(
    initialGuess(0.3, (Vector6d() << 0.1, 0.1, 0.0, 0.0, 0.0, 0.02).finished()), seconds(0.0));
  for (int i = 0; i < 15; ++i) {  // not synchronized: each at its own stamps
    ASSERT_EQ(
      localizer.updateWithPointCloud(front_scan, seconds(time_ += 0.06)), LocalizerStatus::kOk);
    ASSERT_EQ(
      localizer.updateWithPointCloud(rear, rear_scan, seconds(time_ += 0.04)),
      LocalizerStatus::kOk);
  }
  EXPECT_LT(positionError(localizer), 0.1);
  EXPECT_LT(std::abs(yawError(localizer)), 0.02);
  EXPECT_THROW(
    localizer.updateWithPointCloud(rear + 1, rear_scan, seconds(time_ += 0.1)),
    std::invalid_argument);
}

TEST_F(RoomLocalizationTest, DeskewsScansWithPointTimes)
{
  // driving at 2 m/s, every point fired 0.1 s after the stamp: seen 0.2 m further on
  const auto error_after_driving = [this](bool deskew) {
    Localizer localizer(params_);
    localizer.setPointCloudLikelihood(distanceFieldLikelihood());
    PoseWithCovariance start;
    start.pose = true_pose_;
    start.covariance.diagonal() << 0.01, 0.01, 0.0, 0.0, 0.0, 1e-4;
    localizer.initialize(start, seconds(0.0));
    Twist forward;
    forward.linear.x() = 2.0;
    EXPECT_EQ(localizer.addTwist(forward, seconds(0.0)), LocalizerStatus::kOk);
    double time = 0.0;
    for (int i = 1; i <= 10; ++i) {
      time = 0.1 * i;
      Pose fired = true_pose_;  // where the base is when the points are fired
      fired.position += true_pose_.orientation * Eigen::Vector3d(2.0 * (time + 0.1), 0.0, 0.0);
      const PointCloud scan = *test::makeScan(*map_, fired);
      const std::vector<float> times(deskew ? scan.size() : 0, 0.1f);
      EXPECT_EQ(
        localizer.updateWithPointCloud(Localizer::kPointCloudSensor, scan, seconds(time), times),
        LocalizerStatus::kOk);
    }
    Pose expected = true_pose_;
    expected.position += true_pose_.orientation * Eigen::Vector3d(2.0 * time, 0.0, 0.0);
    return (localizer.estimate().pose.position - expected.position).head<2>().norm();
  };
  EXPECT_GT(error_after_driving(false), 0.1);
  EXPECT_LT(error_after_driving(true), 0.05);

  Localizer localizer(params_);
  localizer.setPointCloudLikelihood(distanceFieldLikelihood());
  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  const std::vector<float> one_time(1, 0.0f);  // not one per point
  EXPECT_EQ(
    localizer.updateWithPointCloud(Localizer::kPointCloudSensor, *scan_, seconds(0.1), one_time),
    LocalizerStatus::kInvalidMeasurement);
}

TEST_F(RoomLocalizationTest, ConvergesWithKdTreeMap)
{
  Localizer localizer(params_);
  localizer.setPointCloudLikelihood(std::make_shared<LikelihoodField>(
    std::make_shared<KdTreeMap>(map_), LikelihoodField::Params{}));
  localizer.initialize(
    initialGuess(0.3, (Vector6d() << 0.1, 0.1, 0.0, 0.0, 0.0, 0.02).finished()), seconds(0.0));
  runUpdates(localizer, 30);
  EXPECT_LT(positionError(localizer), 0.1);
  EXPECT_LT(yawError(localizer), 1.0 * M_PI / 180.0);
  EXPECT_LT(localizer.estimate().covariance(0, 0), 0.01);  // well below the initial 0.1
}

TEST_F(RoomLocalizationTest, ConvergesWithDistanceFieldMap)
{
  params_.scan_filter.voxel_size = 0.3;
  Localizer localizer(params_);
  localizer.setPointCloudLikelihood(distanceFieldLikelihood());
  localizer.initialize(
    initialGuess(0.3, (Vector6d() << 0.1, 0.1, 0.0, 0.0, 0.0, 0.02).finished()), seconds(0.0));
  runUpdates(localizer, 30);
  EXPECT_LT(positionError(localizer), 0.1);
  EXPECT_LT(yawError(localizer), 1.0 * M_PI / 180.0);
}

TEST_F(RoomLocalizationTest, ConvergesWithNdtLikelihood)
{
  params_.scan_filter.voxel_size = 0.3;
  Localizer localizer(params_);
  localizer.setPointCloudLikelihood(std::make_shared<NdtLikelihood>(
    std::make_shared<GaussianVoxelMap>(*map_, GaussianVoxelMap::Params{}),
    NdtLikelihood::Params{}));
  localizer.initialize(
    initialGuess(0.3, (Vector6d() << 0.1, 0.1, 0.0, 0.0, 0.0, 0.02).finished()), seconds(0.0));
  runUpdates(localizer, 30);
  EXPECT_LT(positionError(localizer), 0.1);
  EXPECT_LT(yawError(localizer), 1.0 * M_PI / 180.0);
}

namespace
{
/// Records what the localizer hands to the likelihood.
class RecordingLikelihood : public PointCloudLikelihood
{
public:
  Eigen::VectorXd logLikelihood(
    const ParticleSet & particles, const std::vector<Eigen::Vector3d> &) const override
  {
    return Eigen::VectorXd::Zero(static_cast<Eigen::Index>(particles.size()));
  }
  std::unique_ptr<MeasurementModel> createMeasurementModel(
    const std::vector<Eigen::Vector3d> & scan, std::vector<Eigen::Vector3d> sampled) const override
  {
    scan_size = scan.size();
    sample_size = sampled.size();
    return PointCloudLikelihood::createMeasurementModel(scan, std::move(sampled));
  }
  std::string description() const override { return "recording"; }

  mutable size_t scan_size = 0;
  mutable size_t sample_size = 0;
};
}  // namespace

TEST_F(RoomLocalizationTest, HandsTheWholeFilteredScanToTheLikelihood)
{
  params_.scan_filter.voxel_size = 0.3;
  params_.scan_sample_num = 50;
  Localizer localizer(params_);
  const auto likelihood = std::make_shared<RecordingLikelihood>();
  localizer.setPointCloudLikelihood(likelihood);
  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  ASSERT_EQ(localizer.updateWithPointCloud(*scan_, seconds(0.1)), LocalizerStatus::kOk);
  EXPECT_EQ(likelihood->scan_size, ScanFilter(params_.scan_filter).apply(*scan_).size());
  EXPECT_GT(likelihood->scan_size, 50u);
  EXPECT_EQ(likelihood->sample_size, 50u);
}

TEST_F(RoomLocalizationTest, VehicleModelConvergesWhenInitializedAtStandstill)
{
  // A car often starts localizing while parked (no motion at all): the estimate must still refine
  // beyond the best initial particle, which needs some diffusion while stopped.
  params_.scan_filter.voxel_size = 0.3;
  params_.motion_model.type = MotionModelParams::Type::kVehicle;
  for (const uint64_t seed : {1, 2, 3, 4, 5}) {
    params_.random_seed = seed;
    Localizer localizer(params_);
    localizer.setPointCloudLikelihood(distanceFieldLikelihood());
    localizer.initialize(
      initialGuess(0.3, (Vector6d() << 0.1, 0.1, 0.0, 0.0, 0.0, 0.02).finished()), seconds(0.0));
    runUpdates(localizer, 30);
    EXPECT_LT(positionError(localizer), 0.1) << "seed " << seed;
    EXPECT_LT(yawError(localizer), 1.0 * M_PI / 180.0) << "seed " << seed;
  }
}

TEST_F(RoomLocalizationTest, ExpansionResetRecoversFromWrongInitialPose)
{
  // overconfident initial pose 1.2 m away: no particle near the truth
  const Vector6d tight = (Vector6d() << 1e-4, 1e-4, 0.0, 0.0, 0.0, 1e-4).finished();
  const auto likelihood = distanceFieldLikelihood();
  params_.scan_filter.voxel_size = 0.3;
  {
    // without resetting, particles only creep towards the truth through the motion noise
    Localizer without_reset(params_);
    without_reset.setPointCloudLikelihood(likelihood);
    without_reset.initialize(initialGuess(1.2, tight), seconds(0.0));
    runUpdates(without_reset, 100);
    EXPECT_GT(positionError(without_reset), 0.3);
  }
  params_.expansion_reset.enabled = true;
  // the simulated scans fit the room exactly: even a slight misfit is a failure here
  params_.point_cloud_sensor.expansion_reset_threshold = 0.05;
  Localizer with_reset(params_);
  with_reset.setPointCloudLikelihood(likelihood);
  with_reset.initialize(initialGuess(1.2, tight), seconds(time_));
  runUpdates(with_reset, 100);
  EXPECT_GT(with_reset.expansionResetCount(), 0u);
  EXPECT_LT(positionError(with_reset), 0.1);
  EXPECT_LT(yawError(with_reset), 1.0 * M_PI / 180.0);
  EXPECT_GT(with_reset.lastLikelihood().max, params_.point_cloud_sensor.expansion_reset_threshold);
}

TEST_F(RoomLocalizationTest, TemperedSmcConcentratesTheParticlesWhereTheScanFits)
{
  // Odometry with an error (0.5 m/s while the scan stays put) and a noisy motion model: each
  // prediction pushes the cloud 5 cm off and scatters it, and the tempered likelihood alone pulls
  // the estimate back only partly. Tempered SMC moves the cloud to where the scan fits.
  params_.scan_filter.voxel_size = 0.3;
  params_.point_cloud_sensor.max_effective_observation_num = 10;
  params_.motion_model.twist = TwistMotionModel::Params{0.0, 0.3, 0.0, 0.05};
  auto meanError = [this](bool tempered_smc) {
    double sum = 0.0;
    int count = 0;
    for (const uint64_t seed : {1, 2, 3, 4, 5}) {
      params_.random_seed = seed;
      params_.point_cloud_sensor.tempered_smc.enabled = tempered_smc;
      params_.point_cloud_sensor.tempered_smc.cess_ratio = 0.15;
      params_.point_cloud_sensor.max_effective_observation_num = tempered_smc ? 100 : 10;
      Localizer localizer(params_);
      localizer.setPointCloudLikelihood(distanceFieldLikelihood());
      localizer.initialize(
        initialGuess(0.3, (Vector6d() << 0.1, 0.1, 0.0, 0.0, 0.0, 0.02).finished()),
        seconds(time_));
      Twist odometry_error;
      odometry_error.linear.x() = 0.5;
      localizer.addTwist(odometry_error, seconds(time_));
      for (int i = 0; i < 30; ++i) {
        runUpdates(localizer, 1);
        if (i >= 10) {
          sum += positionError(localizer);
          ++count;
        }
      }
    }
    return sum / count;
  };
  const double plain = meanError(false);
  const double tempered = meanError(true);
  EXPECT_LT(tempered, 0.5 * plain) << "plain " << plain << " m, tempered SMC " << tempered << " m";
}

TEST_F(RoomLocalizationTest, GlobalLocalizationWithKldSampling)
{
  // The room alone is nearly symmetric under a 180 deg rotation (only the box breaks it), which
  // makes global localization from a single static scan ambiguous. Add a pillar so that the
  // test exercises the algorithm rather than an ill-posed scene.
  for (double z = 0.0; z <= 2.0; z += 0.1) {
    for (double a = 0.0; a < 2.0 * M_PI; a += 0.3) {
      map_->push_back(pcl::PointXYZ(
        static_cast<float>(1.5 + 0.3 * std::cos(a)), static_cast<float>(1.0 + 0.3 * std::sin(a)),
        static_cast<float>(z)));
    }
  }
  scan_ = test::makeScan(*map_, true_pose_);

  params_.resampling.type = ResamplerType::kKld;
  params_.resampling.kld.max_particle_num = 20000;
  params_.scan_sample_num = 100;
  params_.scan_filter.voxel_size = 0.3;
  const GroundPoseSampler sampler(*map_, GroundPoseSampler::Params{0.5, 0.0});

  // Without tempering (max_effective_observation_num 0) about 1 run in 10 locked onto the
  // mirrored pose within 40 updates; the tempered likelihood converges more slowly but every seed
  // reaches the true pose.
  int converged = 0;
  for (const uint64_t seed : {1, 2, 3, 4, 5, 6, 7, 8, 9, 10}) {
    params_.random_seed = seed;
    Localizer localizer(params_);
    localizer.setPointCloudLikelihood(distanceFieldLikelihood());
    localizer.initialize(
      [&](RandomGenerator & rng) { return sampler.sample(rng); }, 20000, seconds(time_));
    runUpdates(localizer, 100);
    if (positionError(localizer) < 0.1 && yawError(localizer) < 1.0 * M_PI / 180.0) {
      ++converged;
      EXPECT_LT(localizer.particles().size(), 2000u) << "seed " << seed;  // KLD shrank the set
    }
  }
  EXPECT_EQ(converged, 10);
}

TEST(Localizer, FusesAnyMeasurementModel)
{
  LocalizerParams params;
  params.random_seed = 3;
  params.initial_particle_num = 1000;
  Localizer localizer(params);
  PoseWithCovariance initial;
  initial.covariance.diagonal() << 1.0, 1.0, 1e-4, 1e-4, 1e-4, 1e-4;
  localizer.initialize(initial, seconds(0.0));

  const Eigen::Vector3d truth(0.6, -0.4, 0.0);
  std::vector<Eigen::Vector3d> beacons{{10.0, 0.0, 0.0}, {0.0, 10.0, 0.0}, {-7.0, -7.0, 0.0}};
  std::vector<double> ranges;
  for (const auto & beacon : beacons) {
    ranges.push_back((truth - beacon).norm());
  }
  const auto model = std::make_shared<test::BeaconRangeModel>(beacons, ranges, 0.05);
  const SensorId sensor = localizer.addSensor(SensorParams{"beacons"});
  for (int i = 1; i <= 10; ++i) {
    ASSERT_EQ(localizer.update(sensor, model, seconds(0.1 * i)), LocalizerStatus::kOk);
  }
  EXPECT_LT((localizer.estimate().pose.position - truth).head<2>().norm(), 0.05);
  EXPECT_EQ(localizer.update(sensor, model, seconds(-0.5)), LocalizerStatus::kStaleStamp);
  EXPECT_THROW(localizer.update(sensor + 1, model, seconds(2.0)), std::invalid_argument);
  EXPECT_THROW(localizer.update(sensor, nullptr, seconds(2.0)), std::invalid_argument);
}

/// Two places explain the measurement, x = -2 a bit better than x = +2 (e.g. a symmetric corridor).
class TwoPlacesModel : public MeasurementModel
{
public:
  LogLikelihood computeLogLikelihood(const ParticleSet & particles) const override
  {
    LogLikelihood result;
    result.values.resize(static_cast<Eigen::Index>(particles.size()));
    for (size_t i = 0; i < particles.size(); ++i) {
      const Eigen::Vector3d p = particles.pose(i).position;
      auto peak = [&](double x, double weight) {
        return weight * std::exp(-(std::pow(p.x() - x, 2) + p.y() * p.y()) / (2.0 * 0.2 * 0.2));
      };
      result.values(static_cast<Eigen::Index>(i)) =
        std::log(peak(-2.0, 0.6) + peak(2.0, 0.4) + 1e-12);
    }
    return result;
  }
};

TEST(Localizer, EstimateStaysOnTheMostLikelyMode)
{
  for (const auto type : {EstimateType::kBestCluster, EstimateType::kMean}) {
    for (const uint64_t seed : {1u, 2u, 3u}) {
      LocalizerParams params;
      params.random_seed = seed;
      params.initial_particle_num = 5000;
      params.estimate.type = type;
      Localizer localizer(params);
      PoseWithCovariance initial;
      initial.covariance.diagonal() << 4.0, 1.0, 1e-4, 1e-4, 1e-4, 1e-4;
      localizer.initialize(initial, seconds(0.0));
      const SensorId sensor = localizer.addSensor(SensorParams{"two_places"});
      ASSERT_EQ(
        localizer.update(sensor, std::make_shared<TwoPlacesModel>(), seconds(0.1)),
        LocalizerStatus::kOk);
      const double x = localizer.estimate().pose.position.x();
      if (type == EstimateType::kBestCluster) {
        EXPECT_NEAR(x, -2.0, 0.1) << "seed " << seed;
      } else {
        EXPECT_NEAR(x, -0.4, 0.3) << "seed " << seed;  // 0.6 * -2 + 0.4 * 2, between the modes
      }
    }
  }
}

TEST(Localizer, RejectsNonFiniteInputs)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Localizer localizer(noiselessParams());
  PoseWithCovariance invalid;
  invalid.pose.position.x() = nan;
  EXPECT_THROW(localizer.initialize(invalid, seconds(0.0)), std::invalid_argument);
  EXPECT_FALSE(localizer.isInitialized());

  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  ASSERT_EQ(localizer.addTwist(forward(1.0), seconds(0.0)), LocalizerStatus::kOk);
  Twist bad = forward(1.0);
  bad.angular.z() = std::numeric_limits<double>::infinity();
  EXPECT_EQ(localizer.addTwist(bad, seconds(0.5)), LocalizerStatus::kInvalidMeasurement);
  bad = forward(nan);
  EXPECT_EQ(localizer.addTwist(bad, seconds(0.6)), LocalizerStatus::kInvalidMeasurement);

  PoseWithCovariance observation;
  observation.covariance = Matrix6d::Identity();
  observation.covariance(0, 0) = nan;
  EXPECT_EQ(
    localizer.updateWithPose(observation, seconds(1.0)), LocalizerStatus::kInvalidMeasurement);
  observation.covariance = Matrix6d::Identity();
  observation.pose.orientation.w() = nan;
  EXPECT_EQ(
    localizer.updateWithPose(observation, seconds(1.0)), LocalizerStatus::kInvalidMeasurement);

  // the rejected inputs left no trace: 1 m/s for 1 s
  ASSERT_EQ(localizer.predict(seconds(1.0)), LocalizerStatus::kOk);
  EXPECT_NEAR(localizer.estimate().pose.position.x(), 1.0, 1e-9);
}

TEST(Localizer, TwistsStayBoundedWithoutMeasurements)
{
  LocalizerParams params = noiselessParams();
  params.max_measurement_delay = 1.0;
  Localizer localizer(params);
  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  // 100 Hz odometry for 60 s, no measurement (e.g. the LiDAR is down)
  for (int k = 0; k < 6000; ++k) {
    ASSERT_EQ(localizer.addTwist(forward(1.0), seconds(0.01 * k)), LocalizerStatus::kOk);
    EXPECT_LE(localizer.bufferedTwistCount(), 2100u);  // about twice the 10 s buffer at most
  }
  // the filter followed on its own and still takes a measurement after the outage, in time
  EXPECT_GT(localizer.stamp().seconds(), 45.0);
  ASSERT_EQ(localizer.predict(seconds(60.0)), LocalizerStatus::kOk);
  EXPECT_NEAR(localizer.estimate().pose.position.x(), 60.0, 1e-6);
  // and one up to max_measurement_delay late
  EXPECT_EQ(localizer.predict(seconds(59.2)), LocalizerStatus::kOk);
}

TEST(Localizer, PoseUpdateConvergesToObservation)
{
  LocalizerParams params;
  params.random_seed = 7;
  params.initial_particle_num = 1000;
  Localizer localizer(params);

  PoseWithCovariance initial;
  initial.covariance.diagonal() << 1.0, 1.0, 0.01, 0.01, 0.01, 0.1;
  localizer.initialize(initial, seconds(0.0));

  PoseWithCovariance observation;
  observation.pose.position = Eigen::Vector3d(0.5, -0.5, 0.0);
  observation.pose.orientation = test::yawQuaternion(0.2);
  observation.covariance.diagonal() << 0.01, 0.01, 0.01, 0.001, 0.001, 0.001;
  for (int i = 1; i <= 10; ++i) {
    ASSERT_EQ(localizer.updateWithPose(observation, seconds(0.1 * i)), LocalizerStatus::kOk);
  }
  const Pose estimate = localizer.estimate().pose;
  EXPECT_LT((estimate.position - observation.pose.position).norm(), 0.1);
  EXPECT_LT(estimate.orientation.angularDistance(observation.pose.orientation), 0.05);

  observation.covariance.setZero();  // not positive definite
  EXPECT_EQ(
    localizer.updateWithPose(observation, seconds(2.0)), LocalizerStatus::kInvalidMeasurement);
  EXPECT_EQ(localizer.stamp(), seconds(1.0));  // a rejected measurement does not advance the filter
}

namespace
{
/// A standing vehicle whose gyro reads 0.01 rad/s of yaw rate.
constexpr double kGyroBias = 0.01;

LocalizerParams biasEstimationParams()
{
  LocalizerParams params;
  params.random_seed = 3;
  params.initial_particle_num = 200;
  params.motion_model.twist.angular_noise_bias = 0.002;
  params.angular_velocity_bias.enabled = true;
  params.angular_velocity_bias.time_constant = 5.0;
  return params;
}

void startBiased(Localizer & localizer)
{
  PoseWithCovariance initial;
  initial.covariance.diagonal() << 0.01, 0.01, 0.01, 1e-4, 1e-4, 1e-4;
  localizer.initialize(initial, seconds(0.0));
  Twist biased;
  biased.angular.z() = kGyroBias;
  ASSERT_EQ(localizer.addTwist(biased, seconds(0.0)), LocalizerStatus::kOk);
}

TEST(Localizer, ExtrapolatesTheEstimateWithoutTouchingTheParticles)
{
  Localizer localizer(noiselessParams());
  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  ASSERT_EQ(localizer.addTwist(forward(1.0), seconds(0.0)), LocalizerStatus::kOk);
  ASSERT_EQ(localizer.predict(seconds(1.0)), LocalizerStatus::kOk);
  Twist turning = forward(2.0);
  turning.angular.z() = 0.5;
  ASSERT_EQ(localizer.addTwist(turning, seconds(1.5)), LocalizerStatus::kOk);

  // 0.5 s at 1 m/s, then 0.5 s turning
  const PoseWithCovariance extrapolated = localizer.extrapolate(seconds(2.0));
  const Pose expected = TwistMotionModel::integrate(
    TwistMotionModel::integrate(localizer.estimate().pose, forward(1.0), 0.5), turning, 0.5);
  EXPECT_LT((extrapolated.pose.position - expected.position).norm(), 1e-9);
  EXPECT_LT(extrapolated.pose.orientation.angularDistance(expected.orientation), 1e-9);
  EXPECT_EQ(extrapolated.covariance, localizer.estimate().covariance);
  EXPECT_EQ(localizer.stamp(), seconds(1.0));
  EXPECT_NEAR(localizer.estimate().pose.position.x(), 1.0, 1e-9);

  // the same as predicting there
  ASSERT_EQ(localizer.predict(seconds(2.0)), LocalizerStatus::kOk);
  EXPECT_LT((localizer.estimate().pose.position - extrapolated.pose.position).norm(), 1e-9);
  // not into the past
  EXPECT_EQ(localizer.extrapolate(seconds(1.0)).pose.position, localizer.estimate().pose.position);
}

/// Keeps the vehicle at the origin.
PoseWithCovariance originObservation()
{
  PoseWithCovariance observation;
  observation.covariance.diagonal() << 1e-4, 1e-4, 1e-4, 1e-6, 1e-6, 1e-6;
  return observation;
}
}  // namespace

TEST(Localizer, EstimatesTheAngularVelocityBias)
{
  Localizer localizer(biasEstimationParams());
  // e.g. scan matching: its corrections reflect the orientation error
  SensorParams sensor_params{"orientation", 0, false, 0.0, {}, true, {}};
  const SensorId sensor = localizer.addSensor(sensor_params);
  startBiased(localizer);

  const auto model = std::make_shared<PoseMeasurementModel>(originObservation());
  for (int i = 1; i <= 300; ++i) {
    ASSERT_EQ(localizer.update(sensor, model, seconds(0.1 * i)), LocalizerStatus::kOk);
  }
  EXPECT_NEAR(localizer.angularVelocityBias().z(), kGyroBias, 0.002);
  EXPECT_LT(localizer.angularVelocityBias().head<2>().norm(), 0.002);
  // and the predictions no longer turn
  const double yaw_before = logMap(localizer.estimate().pose.orientation).z();
  ASSERT_EQ(localizer.predict(seconds(40.0)), LocalizerStatus::kOk);
  const double yaw_after = logMap(localizer.estimate().pose.orientation).z();
  EXPECT_LT(std::abs(yaw_after - yaw_before), 0.002 * 10.0);
}

TEST(Localizer, OnlyChosenSensorsEstimateTheAngularVelocityBias)
{
  // The pose sensor (e.g. GNSS) does not: its corrections are not taken for a bias.
  Localizer localizer(biasEstimationParams());
  startBiased(localizer);
  for (int i = 1; i <= 100; ++i) {
    ASSERT_EQ(
      localizer.updateWithPose(originObservation(), seconds(0.1 * i)), LocalizerStatus::kOk);
  }
  EXPECT_EQ(localizer.angularVelocityBias(), Eigen::Vector3d::Zero());
}

TEST(Localizer, AngularVelocityBiasIsZeroWhenDisabled)
{
  Localizer localizer(noiselessParams());
  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  Twist turning;
  turning.angular.z() = 0.1;
  ASSERT_EQ(localizer.addTwist(turning, seconds(0.0)), LocalizerStatus::kOk);
  PoseWithCovariance observation;
  observation.covariance.diagonal() << 1e-4, 1e-4, 1e-4, 1e-6, 1e-6, 1e-6;
  ASSERT_EQ(localizer.updateWithPose(observation, seconds(1.0)), LocalizerStatus::kOk);
  EXPECT_EQ(localizer.angularVelocityBias(), Eigen::Vector3d::Zero());
}

namespace
{
/// Odometry reporting 10 m/s along x while the vehicle drives at 9 m/s (a scale of 0.9), observed
/// every 0.1 s by a sensor that calibrates the twist (like scans): `observe(t)` says which
/// components of the true pose the observation at t constrains.
struct ScaleFixture
{
  static constexpr double kTrueSpeed = 9.0;

  explicit ScaleFixture(bool enabled = true)
  {
    LocalizerParams params;
    params.random_seed = 3;
    params.initial_particle_num = 200;
    params.motion_model.twist.linear_noise_bias = 0.2;
    params.linear_velocity_scale.enabled = enabled;
    params.linear_velocity_scale.time_constant = 5.0;
    localizer = std::make_unique<Localizer>(params);
    sensor = localizer->addSensor(SensorParams{"scan-like", 0, false, 0.0, {}, true, {}});
    PoseWithCovariance initial;
    initial.covariance.diagonal() << 0.01, 0.01, 0.01, 1e-4, 1e-4, 1e-4;
    localizer->initialize(initial, seconds(0.0));
    EXPECT_EQ(localizer->addTwist(forward(10.0), seconds(0.0)), LocalizerStatus::kOk);
  }

  /// Observations of `components` of the true pose from t0 to t1 [s].
  void observe(double t0, double t1, const PoseComponents & components)
  {
    for (double t = t0 + 0.1; t <= t1 + 1e-9; t += 0.1) {
      PoseWithCovariance truth;
      truth.pose.position.x() = kTrueSpeed * t;
      truth.covariance.diagonal() << 0.01, 0.01, 0.01, 1e-4, 1e-4, 1e-4;
      ASSERT_EQ(localizer->addTwist(forward(10.0), seconds(t - 0.05)), LocalizerStatus::kOk);
      PoseObservationParams observation_params;
      observation_params.observed = components;
      ASSERT_EQ(
        localizer->update(
          sensor, std::make_shared<PoseMeasurementModel>(truth, observation_params), seconds(t)),
        LocalizerStatus::kOk);
    }
  }

  std::unique_ptr<Localizer> localizer;
  SensorId sensor = 0;
};
constexpr PoseComponents kAll{true, true, true, true, true, true};
constexpr PoseComponents kAllButX{false, true, true, true, true, true};  // a tunnel along x
}  // namespace

TEST(Localizer, EstimatesTheLinearVelocityScale)
{
  ScaleFixture f;
  f.observe(0.0, 30.0, kAll);
  EXPECT_NEAR(f.localizer->linearVelocityScale(), 0.9, 0.01);
  // then x unobserved for 10 s, as in a tunnel: the estimate stays (the corrections along x are
  // resampling noise there), and the prediction with it keeps the position along x (within the
  // spread of the motion noise)
  f.observe(30.0, 40.0, kAllButX);
  EXPECT_NEAR(f.localizer->linearVelocityScale(), 0.9, 0.015);
  EXPECT_NEAR(f.localizer->estimate().pose.position.x(), ScaleFixture::kTrueSpeed * 40.0, 3.0);
}

TEST(Localizer, LinearVelocityScaleIsOneWhenDisabled)
{
  ScaleFixture f(false);
  f.observe(0.0, 10.0, kAll);
  EXPECT_EQ(f.localizer->linearVelocityScale(), 1.0);
  // without it 10 s along a tunnel drift by the speed error
  f.observe(10.0, 20.0, kAllButX);
  EXPECT_GT(f.localizer->estimate().pose.position.x() - ScaleFixture::kTrueSpeed * 20.0, 5.0);
}

namespace
{
/// Particles converged tightly 30 m off a GNSS-like fix of x and y (1 m std dev) that can reset
/// them after 3 poor updates in a row.
struct SensorResetFixture
{
  SensorResetFixture()
  {
    LocalizerParams params = noiselessParams();
    params.initial_particle_num = 200;
    params.pose_sensor.sensor_reset.update_num = 3;
    params.pose_sensor.sensor_reset.likelihood_threshold = std::exp(-0.5 * 5.0 * 5.0);
    localizer = std::make_unique<Localizer>(params);
    PoseWithCovariance converged;
    converged.pose.position = Eigen::Vector3d(30.0, 0.0, 2.0);
    converged.pose.orientation = test::yawQuaternion(0.7);
    converged.covariance.diagonal() << 0.01, 0.01, 0.01, 1e-4, 1e-4, 1e-4;
    localizer->initialize(converged, seconds(0.0));
    fix.covariance.diagonal() << 1.0, 1.0, 0.0, 0.0, 0.0, 0.0;
  }

  LocalizerStatus update(double stamp)
  {
    return localizer->updateWithPose(Localizer::kPoseSensor, fix, {kXy}, seconds(stamp));
  }

  static constexpr PoseComponents kXy{true, true, false, false, false, false};
  std::unique_ptr<Localizer> localizer;
  PoseWithCovariance fix;  // at the origin
};
}  // namespace

TEST(Localizer, SensorResetDrawsTheParticlesFromAPersistentlyInconsistentFix)
{
  SensorResetFixture f;
  ASSERT_EQ(f.update(0.1), LocalizerStatus::kOk);
  ASSERT_EQ(f.update(0.2), LocalizerStatus::kOk);
  EXPECT_EQ(f.localizer->sensorResetCount(), 0u);
  EXPECT_GT(f.localizer->estimate().pose.position.x(), 29.0);  // weighting alone cannot move them

  ASSERT_EQ(f.update(0.3), LocalizerStatus::kOk);
  EXPECT_EQ(f.localizer->sensorResetCount(), 1u);
  const PoseWithCovariance estimate = f.localizer->estimate();
  EXPECT_LT(estimate.pose.position.head<2>().norm(), 0.3);
  EXPECT_NEAR(std::sqrt(estimate.covariance(0, 0)), 1.0, 0.2);  // drawn from the fix
  // what the fix does not observe is kept
  EXPECT_NEAR(estimate.pose.position.z(), 2.0, 0.1);
  EXPECT_NEAR(test::yawOf(estimate.pose.orientation), 0.7, 0.01);
}

TEST(Localizer, SensorResetNeedsPoorUpdatesInARow)
{
  SensorResetFixture f;
  ASSERT_EQ(f.update(0.1), LocalizerStatus::kOk);
  ASSERT_EQ(f.update(0.2), LocalizerStatus::kOk);
  PoseWithCovariance consistent = f.fix;
  consistent.pose.position.x() = 30.0;
  ASSERT_EQ(
    f.localizer->updateWithPose(
      Localizer::kPoseSensor, consistent, {SensorResetFixture::kXy}, seconds(0.3)),
    LocalizerStatus::kOk);
  ASSERT_EQ(f.update(0.4), LocalizerStatus::kOk);
  ASSERT_EQ(f.update(0.5), LocalizerStatus::kOk);
  EXPECT_EQ(f.localizer->sensorResetCount(), 0u);
  ASSERT_EQ(f.update(0.6), LocalizerStatus::kOk);
  EXPECT_EQ(f.localizer->sensorResetCount(), 1u);
}

TEST(Localizer, PoseSensorsWithAnOutlierFloorIgnoreAnOutlier)
{
  // a dual antenna GNSS heading off by 90 degrees, as one in ten of them on the Autoware rosbag
  const auto yaw_after_outlier = [](double outlier_distance) {
    LocalizerParams params = noiselessParams();
    params.initial_particle_num = 500;
    Localizer localizer(params);
    SensorParams heading_sensor = params.pose_sensor;
    heading_sensor.name = "heading";
    const SensorId heading = localizer.addSensor(heading_sensor);
    PoseWithCovariance start;
    start.covariance.diagonal() << 0.01, 0.01, 0.01, 1e-4, 1e-4, 0.05 * 0.05;
    localizer.initialize(start, seconds(0.0));
    PoseWithCovariance outlier;
    outlier.pose.orientation = test::yawQuaternion(M_PI / 2.0);
    outlier.covariance(5, 5) = 0.02 * 0.02;
    PoseObservationParams yaw_only;
    yaw_only.observed = {false, false, false, false, false, true};
    yaw_only.outlier_distance = outlier_distance;
    EXPECT_EQ(
      localizer.updateWithPose(heading, outlier, yaw_only, seconds(0.1)), LocalizerStatus::kOk);
    return test::yawOf(localizer.estimate().pose.orientation);
  };
  EXPECT_GT(yaw_after_outlier(0.0), 0.08);            // Gaussian: pulled to the extreme particles
  EXPECT_LT(std::abs(yaw_after_outlier(3.0)), 0.01);  // robust: nearly uniform weights
}

TEST(Localizer, ScansDoNotResetFromTheMeasurement)
{
  // a point cloud model cannot sample a pose: the sensor reset is skipped, the update applies
  LocalizerParams params = noiselessParams();
  params.point_cloud_sensor.sensor_reset.update_num = 1;
  params.point_cloud_sensor.sensor_reset.likelihood_threshold = 1.0;
  Localizer localizer(params);
  localizer.setPointCloudLikelihood(std::make_shared<LikelihoodField>(
    std::make_shared<KdTreeMap>(test::makeRoomMap()), LikelihoodField::Params{}));
  localizer.initialize(PoseWithCovariance{}, seconds(0.0));
  const PointCloud scan = *test::makeScan(*test::makeRoomMap(), Pose{});
  ASSERT_EQ(localizer.updateWithPointCloud(scan, seconds(0.1)), LocalizerStatus::kOk);
  EXPECT_EQ(localizer.sensorResetCount(), 0u);
}

}  // namespace amcl_3d

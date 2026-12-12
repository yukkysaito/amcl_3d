#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "amcl_3d_core/measurement_model/measurement_model.hpp"
#include "amcl_3d_core/measurement_model/pose_measurement_model.hpp"
#include "amcl_3d_core/motion_model/motion_model_factory.hpp"
#include "amcl_3d_core/particle_filter.hpp"
#include "amcl_3d_core/point_cloud_likelihood/point_cloud_likelihood.hpp"
#include "amcl_3d_core/resampler/kld_resampler.hpp"
#include "amcl_3d_core/scan_constraints.hpp"
#include "amcl_3d_core/scan_filter.hpp"
#include "amcl_3d_core/sensor.hpp"
#include "amcl_3d_core/twist_history.hpp"
#include "amcl_3d_core/types.hpp"
#include "amcl_3d_core/update/measurement_update.hpp"

namespace amcl_3d
{
enum class ResamplerType
{
  kSystematic,
  kKld
};

enum class EstimateType
{
  kMean,         // weighted mean of all particles (MMSE)
  kBestCluster,  // weighted mean of the most likely cluster, see clusterParticles()
};

struct LocalizerParams
{
  size_t initial_particle_num = 500;
  /// Applied to every scan before sampling.
  ScanFilter::Params scan_filter;
  /// Whether lastScanConstraints() computes the constraints of the newest scan (diagnostics).
  struct ScanConstraints
  {
    bool enabled = false;
    ScanConstraintParams params;
  } scan_constraints;
  /// Filtered scan points randomly selected per update. 0 uses all points.
  size_t scan_sample_num = 200;
  MotionModelParams motion_model;

  /// Measurements and twists up to this much older than the newest measurement are still fused
  /// at their own time: the filter rewinds to the state before them and replays the newer
  /// measurements (see Localizer). Bounds the delay of the slowest sensor and the memory (one
  /// particle set per measurement within it). 0: measurements older than the filter are rejected.
  double max_measurement_delay = 1.0;  // [s]

  /// Sensor of updateWithPointCloud(): drives recovery. A scan counts as at most 10 independent
  /// points: on KITTI this cut the error by 25-40 % for every likelihood, motion model and
  /// particle count tried (5-10 was best; less converged more slowly), see docs/evaluation.md.
  SensorParams point_cloud_sensor{"point_cloud", 10, true, 0.05, {}, true, {}};
  /// Sensor of updateWithPose().
  SensorParams pose_sensor{"pose", 0, false, 0.05, {}, false, {}};

  struct Resampling
  {
    ResamplerType type = ResamplerType::kSystematic;
    /// Resample when ESS / N drops below this ratio. 1.0 resamples at every update.
    double ess_ratio_threshold = 0.5;
    KldResampler::Params kld;
  } resampling;

  /// Augmented MCL (Thrun et al., Probabilistic Robotics, Table 8.3): when the short-term average
  /// likelihood w_fast drops below the long-term one w_slow, a ratio max(0, 1 - w_fast / w_slow)
  /// of the particles is perturbed at resampling to recover from localization failure. The
  /// averages are kept per sensor that drives recovery; the largest ratio applies.
  struct AugmentedMcl
  {
    bool enabled = false;
    double alpha_slow = 0.001;
    double alpha_fast = 0.1;
    /// Perturbation std of injected particles: x, y, z [m], roll, pitch, yaw [rad].
    Vector6d injection_stddev = (Vector6d() << 1.0, 1.0, 0.1, 0.05, 0.05, 0.5).finished();
  } augmented_mcl;

  /// Expansion resetting (Ueda et al., emcl): when even the best particle explains a measurement
  /// poorly (per-observation likelihood below SensorParams::expansion_reset_threshold), all
  /// particles are spread by `stddev` instead of being resampled. Takes precedence over augmented
  /// MCL. Only sensors with SensorParams::drives_recovery trigger it.
  struct ExpansionReset
  {
    bool enabled = false;
    /// x, y, z [m], roll, pitch, yaw [rad]
    Vector6d stddev = (Vector6d() << 0.3, 0.3, 0.05, 0.01, 0.01, 0.1).finished();
  } expansion_reset;

  /// Online estimation of the bias of the twist's angular velocity (e.g. a gyro or a vehicle's yaw
  /// rate). Every correction (of the sensors with SensorParams::estimates_angular_velocity_bias:
  /// the scans) rotates the particles back by what the biased angular velocity turned them too
  /// far, c ~ -(bias - estimate) * dt; the estimate integrates these corrections,
  /// estimate -= c / time_constant, so that the residual bias decays with `time_constant`, and
  /// predictions use the twist minus the estimate. The motion noise then only needs to cover the
  /// random walk of the angular velocity, not its bias: a small angular noise follows the vehicle's
  /// roll and pitch vibrations better and makes the yaw smoother (see docs/evaluation.md).
  /// Corrections are clipped to `max_bias` * dt per axis, so that convergence after initialization
  /// barely moves the estimate.
  ///
  /// Only the yaw rate by default: the roll and pitch corrections of a car's scans are not a gyro
  /// bias (dead reckoning with their estimate drifted faster than without it, and the filter
  /// diverged after 60 s without scans, see docs/evaluation.md).
  struct AngularVelocityBias
  {
    bool enabled = false;
    double time_constant = 20.0;  // [s]
    /// Per body axis x, y, z [rad/s]; 0 does not estimate that axis.
    Eigen::Vector3d max_bias = Eigen::Vector3d(0.0, 0.0, 0.02);
  } angular_velocity_bias;

  /// How estimate() summarizes the particles. The mean of a multimodal cloud lies between its
  /// modes, where no particle is; the best cluster stays on the most likely mode.
  struct Estimate
  {
    EstimateType type = EstimateType::kBestCluster;
    ParticleClustering::Params clustering;
  } estimate;

  uint64_t random_seed = 0;
};

enum class LocalizerStatus
{
  kOk,
  kNotInitialized,
  kNoMap,               // no PointCloudLikelihood for a point cloud update
  kStaleStamp,          // older than the history kept for delayed measurements
  kInvalidMeasurement,  // e.g. empty scan, non positive definite covariance
};
const char * toString(LocalizerStatus status);

/// Monte Carlo localization in a 3D map, fusing asynchronous and delayed sensors.
///
/// Typical usage:
///   setPointCloudLikelihood() -> initialize() ->
///     { addTwist() at odometry rate, updateWithPointCloud() per scan, update() per other sensor }
///
/// Time: the filter keeps a history of the measurements of the last max_measurement_delay seconds,
/// each with the filter state after it (particles, random generator, recovery statistics).
/// Measurements are processed in the order of their stamps, whatever their arrival order: one
/// older than the newest is inserted at its time, the state before it is restored and the newer
/// measurements are replayed (re-filtering). A twist that arrives late does the same for the
/// interval it covers. The result is therefore the same as if everything had arrived in time
/// order, which the tests check bit for bit. Between measurements, buffered twists are integrated
/// piecewise; before the first twist the vehicle is assumed to stand still.
///
/// Replaying costs one update per newer measurement, i.e. delay x update rate.
///
/// Sensors: any measurement is fused by update() through a MeasurementModel of it, so a new
/// sensor (camera landmarks, GNSS, ...) needs a model and an addSensor() call, no change here.
/// SensorParams sets per sensor how sharp its likelihood may be and whether it drives recovery.
/// Scans have a dedicated entry point because they share filtering and sampling.
class Localizer
{
public:
  /// Built-in sensors.
  static constexpr SensorId kPointCloudSensor = 0;  // LocalizerParams::point_cloud_sensor
  static constexpr SensorId kPoseSensor = 1;        // LocalizerParams::pose_sensor

  /// Throws std::invalid_argument for inconsistent parameters.
  explicit Localizer(const LocalizerParams & params);

  // Extension points: replace the models built from the parameters.
  void setMotionModel(std::unique_ptr<MotionModel> model);
  void setResampler(std::unique_ptr<Resampler> resampler);
  /// Registers a sensor for update(). Throws std::invalid_argument for a negative threshold.
  SensorId addSensor(const SensorParams & params);
  /// Throws std::out_of_range for an unknown id.
  const SensorParams & sensor(SensorId id) const { return sensors_.at(id); }

  /// Sensor model of the scans of updateWithPointCloud(), which holds the map.
  /// Throws std::invalid_argument if it is null.
  void setPointCloudLikelihood(std::shared_ptr<const PointCloudLikelihood> likelihood);
  bool hasPointCloudLikelihood() const { return point_cloud_likelihood_ != nullptr; }

  /// (Re)starts the filter at `stamp`; clears the measurement history.
  /// Throws std::invalid_argument if the pose or covariance is not finite.
  void initialize(const PoseWithCovariance & initial_pose, const Time & stamp);
  /// Initializes from an arbitrary distribution, e.g. GroundPoseSampler for global localization.
  /// Prefer KLD resampling then, so that the particle count shrinks after convergence.
  void initialize(const PoseSampler & sampler, size_t particle_num, const Time & stamp);
  bool isInitialized() const { return initialized_; }
  const LocalizerParams & params() const { return params_; }

  /// Registers a body twist valid from `stamp` until the next one, in any order. A twist older
  /// than the newest measurement replays the measurements after it, once at the next measurement
  /// (or applyLateTwists()) for all the late twists since; until then the state is the one
  /// without them. A replay per twist fell ever further behind at an IMU's rate once the twists
  /// arrived after a scan (docs/evaluation.md, "Late twists"). A twist older than the history
  /// still applies from the oldest kept state on, until the next twist.
  /// Returns kStaleStamp if a newer twist already starts before the oldest kept state (the twist
  /// would never be used) and kInvalidMeasurement if it is not finite; both leave the filter
  /// untouched. Without measurements the filter predicts on its own every few seconds, so that the
  /// buffered twists stay bounded.
  LocalizerStatus addTwist(const Twist & twist, const Time & stamp);

  /// Replays the measurements after the twists that arrived late (see addTwist()) now, e.g. to read
  /// a state that includes them before the next measurement.
  void applyLateTwists();

  /// Moves the particles forward to `stamp` with the buffered twists (a measurement without
  /// correction, kept in the history like the others).
  LocalizerStatus predict(const Time & stamp);

  /// Fuses a measurement of `sensor` at `stamp`: predicts to it, corrects with `model`, then
  /// resamples (or resets) if needed, and replays newer measurements if it arrived late. Build the
  /// model first (validating the measurement), so that an invalid one leaves the filter untouched.
  /// Throws std::invalid_argument for an unknown sensor or a null model.
  LocalizerStatus update(
    SensorId sensor, std::shared_ptr<const MeasurementModel> model, const Time & stamp);

  /// Filters and samples a scan given in the base frame, then update() of `sensor` with the point
  /// cloud likelihood. The sample is drawn from a generator seeded by the stamp, so that it does
  /// not depend on the arrival order. Several LiDARs can be registered with addSensor(), each
  /// fused at its own stamps and tempered and watched for recovery on its own; they share the map
  /// and the scan filter. With `point_times` (one per point, [s] after `stamp`, e.g. the firing
  /// times of a spinning LiDAR), the scan is first deskewed to `stamp` with the buffered twists
  /// (deskewScan()); empty: the points are taken as seen at `stamp`. kInvalidMeasurement for
  /// times that do not match the points or are not finite. Throws std::invalid_argument for an
  /// unknown sensor.
  LocalizerStatus updateWithPointCloud(
    SensorId sensor, const PointCloud & scan, const Time & stamp,
    const std::vector<float> & point_times = {});
  /// updateWithPointCloud() by LocalizerParams::point_cloud_sensor.
  LocalizerStatus updateWithPointCloud(const PointCloud & scan, const Time & stamp)
  {
    return updateWithPointCloud(kPointCloudSensor, scan, stamp);
  }

  /// update() of `sensor` with an absolute pose observation (e.g. GNSS, motion capture, external
  /// scan matching) used as `params` sets (see PoseMeasurementModel). Several such sensors can be
  /// registered with addSensor(), e.g. the position and the heading of a GNSS with their own
  /// outlier handling. kInvalidMeasurement if the observation is not finite or the covariance of
  /// the observed components not positive definite. Throws std::invalid_argument for an unknown
  /// sensor or invalid `params`.
  LocalizerStatus updateWithPose(
    SensorId sensor, const PoseWithCovariance & observation, const PoseObservationParams & params,
    const Time & stamp);
  /// updateWithPose() of all components by LocalizerParams::pose_sensor.
  LocalizerStatus updateWithPose(const PoseWithCovariance & observation, const Time & stamp)
  {
    return updateWithPose(kPoseSensor, observation, {}, stamp);
  }

  // State at the newest measurement.
  /// Pose and covariance of the particles, as set by LocalizerParams::estimate.
  PoseWithCovariance estimate() const;
  /// estimate() moved on to `stamp` with the buffered twists (minus the angular velocity bias),
  /// for an output at the twist rate; the particles are untouched. The covariance is the
  /// estimate's. A stamp before stamp() returns estimate().
  PoseWithCovariance extrapolate(const Time & stamp) const;
  const ParticleSet & particles() const { return current().filter.particles(); }
  double effectiveSampleSize() const { return current().filter.effectiveSampleSize(); }
  /// Likelihood of the newest measurement update, for diagnostics.
  const LikelihoodSummary & lastLikelihood() const { return current().last_likelihood; }
  /// Diagnostics of the latest update (stages, likelihood evaluations, MCMC acceptance, ESS).
  const UpdateStatistics & lastUpdateStatistics() const { return current().last_update; }
  /// Estimated bias of the twists' angular velocity (body frame), see
  /// LocalizerParams::angular_velocity_bias. Zero when disabled.
  const Eigen::Vector3d & angularVelocityBias() const { return current().angular_velocity_bias; }
  /// Constraints of the geometry of the newest scan of `sensor` fused (scanConstraints() of its
  /// filtered points, LocalizerParams::scan_constraints), e.g. weakestPositionDirection() of it
  /// shows a tunnel. Computed on each call (~2 ms for 1500 points): meant for diagnostics at a low
  /// rate. nullopt if disabled or before a scan of that sensor.
  std::optional<Matrix6d> lastScanConstraints(SensorId sensor) const;
  /// PointCloudLikelihood::inlierRatio() of the filtered points of the newest scan of `sensor` at
  /// estimate() (the most likely cluster by default, so one mode of a multimodal cloud): the
  /// fraction of the scan within `max_stddevs` standard deviations of the map. How reliable the
  /// estimate is: on the Odaiba rosbag right poses scored 0.44 or more in 95 % of the scans
  /// (median 0.73; 0.22 or more with 70 % of the map's structures removed), wrong ones (another
  /// level, a wrong street) 0.15 (median; docs/evaluation.md). Computed on each call, one map query
  /// per point (~1500 per scan of the rosbags: the nodes call it per scan). nullopt before a scan
  /// of that sensor or if the likelihood cannot tell.
  std::optional<double> lastScanInlierRatio(
    SensorId sensor, double max_stddevs = kInlierStdDevs) const;
  /// 0.5 m with the default likelihood field (sigma 0.2 m). Not critical: 0.3 m and 1 m separated
  /// right from wrong poses as well (AUC 0.974-0.975, docs/evaluation.md).
  static constexpr double kInlierStdDevs = 2.5;
  /// Number of expansion resets since initialization, for diagnostics.
  size_t expansionResetCount() const { return current().expansion_reset_count; }
  /// Number of sensor resets (SensorParams::SensorReset) since initialization, for diagnostics.
  size_t sensorResetCount() const { return current().sensor_reset_count; }
  /// Time the particles currently represent (the newest measurement).
  const Time & stamp() const { return current().stamp; }
  /// Measurements kept for delayed ones, buffered twists and measurements processed again so far
  /// (diagnostics).
  size_t historySize() const { return history_.size(); }
  size_t bufferedTwistCount() const { return twists_.size(); }
  size_t replayedCount() const { return replayed_count_; }

private:
  struct RecoveryStatistics
  {
    double w_slow = 0.0;  // only for sensors that drive recovery
    double w_fast = 0.0;
    size_t poor_update_num = 0;  // in a row, for SensorParams::SensorReset
  };

  /// Everything a measurement changes; restored to replay.
  struct FilterState
  {
    ParticleFilter filter{};
    Time stamp;
    std::vector<RecoveryStatistics> recovery;  // per sensor
    LikelihoodSummary last_likelihood;
    size_t expansion_reset_count = 0;
    size_t sensor_reset_count = 0;
    UpdateStatistics last_update;
    Eigen::Vector3d angular_velocity_bias = Eigen::Vector3d::Zero();
  };

  struct Entry
  {
    Time stamp;
    SensorId sensor;
    std::shared_ptr<const MeasurementModel> model;  // null: prediction only
    FilterState state;                              // after this entry
  };

  const FilterState & current() const { return history_.empty() ? base_ : history_.back().state; }
  void initialize(ParticleFilter filter, const Time & stamp);
  LocalizerStatus insert(Entry entry);
  /// Recomputes the states of history_[index] and after.
  void replayFrom(size_t index);
  /// The index of the first entry after the late twists (history_.size() if none).
  size_t lateTwistIndex() const;
  void prune();
  void process(FilterState & state, const Entry & entry) const;
  void predict(FilterState & state, const Time & stamp) const;
  /// Returns false if the particles were reset (sensor or expansion resetting) instead of
  /// corrected.
  bool correct(FilterState & state, SensorId sensor, const MeasurementModel & model) const;
  /// Updates the bias estimate with the rotation a correction applied after `dt` seconds of
  /// prediction.
  void estimateAngularVelocityBias(
    FilterState & state, const Eigen::Quaterniond & predicted, double dt) const;
  bool needsResampling(const ParticleFilter & filter) const;
  std::vector<Eigen::Vector3d> samplePoints(
    const std::vector<Eigen::Vector3d> & points, const Time & stamp) const;

  LocalizerParams params_;
  std::vector<SensorParams> sensors_;
  std::vector<std::unique_ptr<const MeasurementUpdate>> updates_;  // per sensor
  std::unique_ptr<MotionModel> motion_model_;
  std::unique_ptr<Resampler> resampler_;
  GaussianPoseSampler injection_sampler_;
  GaussianPoseSampler expansion_sampler_;
  ScanFilter scan_filter_;
  std::shared_ptr<const PointCloudLikelihood> point_cloud_likelihood_;

  bool initialized_ = false;
  /// State before the oldest entry of history_ (older measurements are folded into it).
  FilterState base_;
  /// Time ordered (stable for equal stamps: arrival order).
  std::deque<Entry> history_;
  TwistHistory twists_;
  size_t replayed_count_ = 0;
  /// The oldest twist inserted before the newest measurement since the last replay.
  std::optional<Time> late_twist_;
  /// Per sensor: the filtered points of its newest scan (scan constraints, inlier ratio).
  std::vector<std::vector<Eigen::Vector3d>> last_scans_;
};

}  // namespace amcl_3d

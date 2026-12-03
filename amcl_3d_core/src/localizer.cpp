#include "amcl_3d_core/localizer.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numeric>
#include <stdexcept>

#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/measurement_model/pose_measurement_model.hpp"
#include "amcl_3d_core/motion_model/twist_motion_model.hpp"
#include "amcl_3d_core/random.hpp"
#include "amcl_3d_core/resampler/systematic_resampler.hpp"
#include "amcl_3d_core/scan_deskew.hpp"
#include "amcl_3d_core/update/update_factory.hpp"

namespace amcl_3d
{
namespace
{
/// While not initialized, twists older than this relative to the newest one are dropped.
constexpr int64_t kTwistBufferDurationNs = 10'000'000'000;  // 10 s
/// Separates the scan sampling streams from the other users of the seed.
constexpr uint64_t kSamplingSeedSalt = 0x5CA4'5A3B'1E5E'ED01ULL;

std::unique_ptr<Resampler> createResampler(const LocalizerParams::Resampling & params)
{
  switch (params.type) {
    case ResamplerType::kKld:
      return std::make_unique<KldResampler>(params.kld);
    case ResamplerType::kSystematic:
      return std::make_unique<SystematicResampler>();
  }
  throw std::invalid_argument("unknown resampler type");
}

bool isFinite(const PoseWithCovariance & pose)
{
  return pose.pose.position.allFinite() && pose.pose.orientation.coeffs().allFinite() &&
         pose.covariance.allFinite();
}
}  // namespace

const char * toString(LocalizerStatus status)
{
  switch (status) {
    case LocalizerStatus::kOk:
      return "ok";
    case LocalizerStatus::kNotInitialized:
      return "not initialized";
    case LocalizerStatus::kNoMap:
      return "no map";
    case LocalizerStatus::kStaleStamp:
      return "older than max_measurement_delay";
    case LocalizerStatus::kInvalidMeasurement:
      return "invalid measurement";
  }
  return "unknown";
}

PoseWithCovariance Localizer::estimate() const
{
  const ParticleFilter & filter = current().filter;
  switch (params_.estimate.type) {
    case EstimateType::kBestCluster:
      return filter.bestClusterEstimate(params_.estimate.clustering);
    case EstimateType::kMean:
      break;
  }
  return filter.estimate();
}

PoseWithCovariance Localizer::extrapolate(const Time & stamp) const
{
  PoseWithCovariance pose = estimate();
  const FilterState & state = current();
  twists_.integrate(state.stamp, stamp, [&](const Twist & twist, double dt) {
    pose.pose = TwistMotionModel::integrate(pose.pose, state.twist_calibration.apply(twist), dt);
  });
  return pose;
}

Localizer::Localizer(const LocalizerParams & params)
: params_(params),
  motion_model_(createMotionModel(params.motion_model)),
  resampler_(createResampler(params.resampling)),
  injection_sampler_(
    GaussianPoseSampler::fromStandardDeviations(params.augmented_mcl.injection_stddev)),
  expansion_sampler_(GaussianPoseSampler::fromStandardDeviations(params.expansion_reset.stddev)),
  scan_filter_(params.scan_filter),
  base_{ParticleFilter(params.random_seed), Time{}, {}, {}, 0, 0, {}}
{
  if (!(params_.max_measurement_delay >= 0.0)) {
    throw std::invalid_argument("Localizer: max_measurement_delay must not be negative");
  }
  if (!(params_.angular_velocity_bias.time_constant > 0.0)) {
    throw std::invalid_argument("Localizer: angular_velocity_bias.time_constant must be positive");
  }
  if (!(params_.angular_velocity_bias.max_bias.array() >= 0.0).all()) {
    throw std::invalid_argument("Localizer: angular_velocity_bias.max_bias must not be negative");
  }
  const auto & scale = params_.linear_velocity_scale;
  if (!(scale.time_constant > 0.0)) {
    throw std::invalid_argument("Localizer: linear_velocity_scale.time_constant must be positive");
  }
  if (!(scale.max_error >= 0.0 && scale.max_error < 1.0)) {
    throw std::invalid_argument("Localizer: linear_velocity_scale.max_error must be in [0, 1)");
  }
  if (!(scale.min_speed >= 0.0)) {
    throw std::invalid_argument("Localizer: linear_velocity_scale.min_speed must not be negative");
  }
  addSensor(params_.point_cloud_sensor);
  addSensor(params_.pose_sensor);
}

SensorId Localizer::addSensor(const SensorParams & params)
{
  if (!(params.expansion_reset_threshold >= 0.0)) {
    throw std::invalid_argument("Localizer: expansion_reset_threshold must not be negative");
  }
  if (!(params.sensor_reset.likelihood_threshold >= 0.0)) {
    throw std::invalid_argument(
      "Localizer: sensor_reset.likelihood_threshold must not be negative");
  }
  updates_.push_back(createMeasurementUpdate(params));
  sensors_.push_back(params);
  return sensors_.size() - 1;
}

void Localizer::setMotionModel(std::unique_ptr<MotionModel> model)
{
  if (!model) {
    throw std::invalid_argument("Localizer: motion model is null");
  }
  motion_model_ = std::move(model);
}

void Localizer::setResampler(std::unique_ptr<Resampler> resampler)
{
  if (!resampler) {
    throw std::invalid_argument("Localizer: resampler is null");
  }
  resampler_ = std::move(resampler);
}

void Localizer::setPointCloudLikelihood(std::shared_ptr<const PointCloudLikelihood> likelihood)
{
  if (!likelihood) {
    throw std::invalid_argument("Localizer: point cloud likelihood is null");
  }
  point_cloud_likelihood_ = std::move(likelihood);
}

// ---- initialization

void Localizer::initialize(const PoseWithCovariance & initial_pose, const Time & stamp)
{
  if (!isFinite(initial_pose)) {
    throw std::invalid_argument("Localizer: the initial pose is not finite");
  }
  ParticleFilter filter = current().filter;  // continues the random sequence
  filter.initialize(initial_pose, params_.initial_particle_num);
  initialize(std::move(filter), stamp);
}

void Localizer::initialize(const PoseSampler & sampler, size_t particle_num, const Time & stamp)
{
  ParticleFilter filter = current().filter;
  filter.initialize(sampler, particle_num);
  initialize(std::move(filter), stamp);
}

void Localizer::initialize(ParticleFilter filter, const Time & stamp)
{
  // the calibration belongs to the odometry, not to the pose: keep it
  const TwistCalibration calibration = current().twist_calibration;
  base_ = FilterState{std::move(filter), stamp, {}, {}, 0, 0, {}, calibration};
  history_.clear();
  initialized_ = true;
  twists_.pruneBefore(stamp);
}

// ---- inputs

LocalizerStatus Localizer::addTwist(const Twist & twist, const Time & stamp)
{
  // one NaN would spread to every particle and stay there until re-initialization
  if (!twist.linear.allFinite() || !twist.angular.allFinite()) {
    return LocalizerStatus::kInvalidMeasurement;
  }
  if (!initialized_) {
    twists_.insert(stamp, twist);
    twists_.pruneBefore(Time{twists_.newestStamp().nanoseconds - kTwistBufferDurationNs});
    return LocalizerStatus::kOk;
  }
  if (stamp < base_.stamp && twists_.startsWithin(stamp, base_.stamp)) {
    return LocalizerStatus::kStaleStamp;
  }
  twists_.insert(stamp, twist);
  // Entries at `stamp` integrated up to it, so only later ones change.
  const auto first_affected = std::upper_bound(
    history_.begin(), history_.end(), stamp,
    [](const Time & t, const Entry & entry) { return t < entry.stamp; });
  if (first_affected != history_.end()) {
    const auto index = static_cast<size_t>(std::distance(history_.begin(), first_affected));
    replayed_count_ += history_.size() - index;
    replayFrom(index);
  }
  // Without measurements, e.g. while the LiDAR is down, the history does not advance and the
  // twists after it pile up. Predict up to the history length before the newest twist, so that
  // late measurements still fit.
  const int64_t max_delay_ns =
    static_cast<int64_t>(std::llround(params_.max_measurement_delay * 1e9));
  const Time newest = twists_.newestStamp();
  if (
    newest.nanoseconds - this->stamp().nanoseconds >
    std::max(kTwistBufferDurationNs, 2 * max_delay_ns)) {
    predict(Time{newest.nanoseconds - max_delay_ns});
  }
  return LocalizerStatus::kOk;
}

LocalizerStatus Localizer::predict(const Time & stamp)
{
  return insert(Entry{stamp, kPoseSensor, nullptr, {}});
}

LocalizerStatus Localizer::update(
  SensorId sensor, std::shared_ptr<const MeasurementModel> model, const Time & stamp)
{
  if (sensor >= sensors_.size()) {
    throw std::invalid_argument("Localizer: unknown sensor");
  }
  if (!model) {
    throw std::invalid_argument("Localizer: measurement model is null");
  }
  return insert(Entry{stamp, sensor, std::move(model), {}});
}

// Measurements are validated before they are inserted, so that a rejected one leaves the filter
// untouched.

LocalizerStatus Localizer::updateWithPointCloud(
  SensorId sensor, const PointCloud & scan, const Time & stamp,
  const std::vector<float> & point_times)
{
  if (sensor >= sensors_.size()) {
    throw std::invalid_argument("Localizer: unknown sensor");
  }
  if (!hasPointCloudLikelihood()) {
    return LocalizerStatus::kNoMap;
  }
  std::vector<Eigen::Vector3d> points;
  if (point_times.empty()) {
    points = scan_filter_.apply(scan);
  } else {
    const bool finite = std::all_of(
      point_times.begin(), point_times.end(), [](float time) { return std::isfinite(time); });
    if (point_times.size() != scan.size() || !finite) {
      return LocalizerStatus::kInvalidMeasurement;
    }
    // cropped as fired (the vehicle body moves with the base), then deskewed with the twists
    // buffered for the prediction and the bias of the newest state, then downsampled
    PointCloud kept;
    std::vector<float> kept_times;
    for (size_t i = 0; i < scan.size(); ++i) {
      if (scan_filter_.keeps(Eigen::Vector3d(scan[i].x, scan[i].y, scan[i].z))) {
        kept.push_back(scan[i]);
        kept_times.push_back(point_times[i]);
      }
    }
    const PointCloud deskewed =
      deskewScan(kept, kept_times, stamp, twists_, current().twist_calibration);
    points.reserve(deskewed.size());
    for (const auto & p : deskewed) {
      points.emplace_back(p.x, p.y, p.z);
    }
    points = scan_filter_.downsample(std::move(points));
  }
  if (points.empty()) {
    return LocalizerStatus::kInvalidMeasurement;
  }
  if (!initialized_) {
    return LocalizerStatus::kNotInitialized;
  }
  if (stamp < base_.stamp) {
    return LocalizerStatus::kStaleStamp;  // before building the model, which may be costly
  }
  return update(
    sensor, point_cloud_likelihood_->createMeasurementModel(points, samplePoints(points, stamp)),
    stamp);
}

LocalizerStatus Localizer::updateWithPose(
  SensorId sensor, const PoseWithCovariance & observation, const PoseObservationParams & params,
  const Time & stamp)
{
  if (!(params.outlier_distance >= 0.0)) {
    throw std::invalid_argument("Localizer: outlier_distance must not be negative");
  }
  std::shared_ptr<const MeasurementModel> model;
  try {
    model = std::make_shared<PoseMeasurementModel>(observation, params);
  } catch (const std::invalid_argument &) {
    return LocalizerStatus::kInvalidMeasurement;
  }
  return update(sensor, std::move(model), stamp);
}

// ---- history

LocalizerStatus Localizer::insert(Entry entry)
{
  if (!initialized_) {
    return LocalizerStatus::kNotInitialized;
  }
  if (entry.stamp < base_.stamp) {
    return LocalizerStatus::kStaleStamp;
  }
  // after the entries with the same stamp: equal stamps keep the arrival order
  const auto position = std::upper_bound(
    history_.begin(), history_.end(), entry.stamp,
    [](const Time & t, const Entry & e) { return t < e.stamp; });
  const auto index = static_cast<size_t>(std::distance(history_.begin(), position));
  const bool delayed = position != history_.end();
  history_.insert(position, std::move(entry));
  if (delayed) {
    replayed_count_ += history_.size() - index - 1;
  }
  replayFrom(index);
  prune();
  return LocalizerStatus::kOk;
}

void Localizer::replayFrom(size_t index)
{
  FilterState state = index == 0 ? base_ : history_[index - 1].state;
  for (size_t i = index; i < history_.size(); ++i) {
    process(state, history_[i]);
    if (i + 1 < history_.size()) {
      history_[i].state = state;
    } else {
      history_[i].state = std::move(state);
    }
  }
}

void Localizer::prune()
{
  // Fold the entries no delayed measurement can precede any more into the base state.
  const Time horizon{
    stamp().nanoseconds - static_cast<int64_t>(std::llround(params_.max_measurement_delay * 1e9))};
  while (!history_.empty() && history_.front().stamp <= horizon) {
    base_ = std::move(history_.front().state);
    history_.pop_front();
  }
  twists_.pruneBefore(base_.stamp);
}

// ---- filter steps (const: they only change the given state)

void Localizer::process(FilterState & state, const Entry & entry) const
{
  const double dt = entry.stamp - state.stamp;
  const bool calibrates = entry.model && sensors_[entry.sensor].calibrates_twist;
  const bool estimate_bias = calibrates && params_.angular_velocity_bias.enabled;
  const bool estimate_scale = calibrates && params_.linear_velocity_scale.enabled;
  Eigen::Vector3d displacement = Eigen::Vector3d::Zero();  // predicted, base frame
  if (estimate_scale) {
    twists_.integrate(state.stamp, entry.stamp, [&](const Twist & twist, double step) {
      displacement += state.twist_calibration.apply(twist).linear * step;
    });
  }
  predict(state, entry.stamp);
  if (!entry.model) {
    return;
  }
  const PoseWithCovariance predicted =
    estimate_bias || estimate_scale ? state.filter.estimate() : PoseWithCovariance{};
  if (correct(state, entry.sensor, *entry.model)) {
    if (estimate_bias) {
      estimateAngularVelocityBias(state, predicted.pose.orientation, dt);
    }
    if (estimate_scale) {
      estimateLinearVelocityScale(state, predicted, displacement, dt);
    }
  }
  state.filter.startTransitionPrior();
}

void Localizer::predict(FilterState & state, const Time & stamp) const
{
  twists_.integrate(state.stamp, stamp, [&](const Twist & twist, double dt) {
    state.filter.predict(*motion_model_, state.twist_calibration.apply(twist), dt);
  });
  state.stamp = stamp;
}

void Localizer::estimateAngularVelocityBias(
  FilterState & state, const Eigen::Quaterniond & predicted, double dt) const
{
  const auto & params = params_.angular_velocity_bias;
  // rotation of the correction in the body frame, where the twist is
  const Eigen::Vector3d correction =
    logMap(predicted.conjugate() * state.filter.estimate().pose.orientation);
  const Eigen::Vector3d max_correction = params.max_bias * dt;
  Eigen::Vector3d & bias = state.twist_calibration.angular_velocity_bias;
  bias -= correction.cwiseMax(-max_correction).cwiseMin(max_correction) / params.time_constant;
  bias = bias.cwiseMax(-params.max_bias).cwiseMin(params.max_bias);
}

void Localizer::estimateLinearVelocityScale(
  FilterState & state, const PoseWithCovariance & predicted, const Eigen::Vector3d & displacement,
  double dt) const
{
  const auto & params = params_.linear_velocity_scale;
  const double distance = displacement.norm();
  if (!(distance > 0.0 && distance >= params.min_speed * dt)) {
    return;
  }
  const PoseWithCovariance corrected = state.filter.estimate();
  // translation of the correction in the base frame of the prediction, where the twist is
  const Eigen::Vector3d correction =
    predicted.pose.orientation.conjugate() * (corrected.pose.position - predicted.pose.position);
  const double error = std::clamp(
    correction.dot(displacement) / (distance * distance), -params.max_error, params.max_error);
  // the share of the variance along the motion the correction removed: ~0 where the measurement
  // does not constrain it, whose corrections are resampling noise there
  const Eigen::Vector3d along = predicted.pose.orientation * (displacement / distance);
  const double before = along.dot(predicted.covariance.topLeftCorner<3, 3>() * along);
  const double after = along.dot(corrected.covariance.topLeftCorner<3, 3>() * along);
  const double observed = before > 0.0 ? std::clamp(1.0 - after / before, 0.0, 1.0) : 0.0;
  double & scale = state.twist_calibration.linear_velocity_scale;
  scale *= 1.0 + observed * error * dt / params.time_constant;
  scale = std::clamp(scale, 1.0 - params.max_error, 1.0 + params.max_error);
}

bool Localizer::correct(FilterState & state, SensorId sensor, const MeasurementModel & model) const
{
  const SensorParams & sensor_params = sensors_[sensor];
  UpdateContext context;
  context.max_effective_observation_num = sensor_params.max_effective_observation_num;
  context.ess_ratio_threshold = params_.resampling.ess_ratio_threshold;
  context.resample = [this, &state]() { return state.filter.resample(*resampler_); };
  context.clustering = params_.estimate.clustering;
  const UpdateResult result = updates_[sensor]->apply(state.filter, model, context);
  state.last_likelihood = result.likelihood;
  state.last_update = result.statistics;
  if (state.recovery.size() <= sensor) {
    state.recovery.resize(sensor + 1);
  }
  RecoveryStatistics & statistics = state.recovery[sensor];

  const auto & sensor_reset = sensor_params.sensor_reset;
  if (sensor_reset.update_num > 0) {
    const bool poor = state.last_likelihood.max < sensor_reset.likelihood_threshold;
    statistics.poor_update_num = poor ? statistics.poor_update_num + 1 : 0;
    if (statistics.poor_update_num >= sensor_reset.update_num && state.filter.resetFrom(model)) {
      statistics.poor_update_num = 0;
      ++state.sensor_reset_count;
      return false;
    }
  }

  if (sensor_params.drives_recovery) {
    const double mean = state.last_likelihood.mean;
    statistics.w_slow += params_.augmented_mcl.alpha_slow * (mean - statistics.w_slow);
    statistics.w_fast += params_.augmented_mcl.alpha_fast * (mean - statistics.w_fast);

    if (
      params_.expansion_reset.enabled &&
      state.last_likelihood.max < sensor_params.expansion_reset_threshold) {
      state.filter.expand(expansion_sampler_);
      ++state.expansion_reset_count;
      return false;
    }
  }

  if (!needsResampling(state.filter)) {
    return true;
  }
  state.filter.resample(*resampler_);
  if (params_.augmented_mcl.enabled) {
    double ratio = 0.0;
    for (const auto & averages : state.recovery) {
      if (averages.w_slow > 0.0) {
        ratio = std::max(ratio, 1.0 - averages.w_fast / averages.w_slow);
      }
    }
    if (ratio > 0.0) {
      state.filter.injectRandomParticles(ratio, injection_sampler_);
    }
  }
  return true;
}

bool Localizer::needsResampling(const ParticleFilter & filter) const
{
  const double threshold = params_.resampling.ess_ratio_threshold;
  return threshold >= 1.0 ||
         filter.effectiveSampleSize() < threshold * static_cast<double>(filter.particles().size());
}

// ---- scans

std::vector<Eigen::Vector3d> Localizer::samplePoints(
  const std::vector<Eigen::Vector3d> & points, const Time & stamp) const
{
  const size_t sample_num = params_.scan_sample_num;
  if (sample_num == 0 || points.size() <= sample_num) {
    return points;
  }
  RandomGenerator rng = parallelStream(
    params_.random_seed ^ kSamplingSeedSalt, static_cast<uint64_t>(stamp.nanoseconds));
  std::vector<Eigen::Vector3d> sampled;
  sampled.reserve(sample_num);
  std::sample(points.begin(), points.end(), std::back_inserter(sampled), sample_num, rng);
  return sampled;
}

}  // namespace amcl_3d

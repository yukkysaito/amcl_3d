#include "autoware_amcl_3d/autoware_amcl_3d_node.hpp"

#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <autoware/component_interface_specs/localization.hpp>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "amcl_3d/conversions.hpp"
#include "amcl_3d/parameters.hpp"
#include "amcl_3d_core/pose_sampler/gaussian_pose_sampler.hpp"

namespace autoware_amcl_3d
{
namespace
{
constexpr int kThrottleMs = 5000;
using amcl_3d::declare;
using diagnostic_msgs::msg::DiagnosticStatus;

NodeParams declareNodeParams(rclcpp::Node & node, size_t thread_num)
{
  NodeParams p;
  p.map_frame_id = declare<std::string>(node, "map_frame_id", "map", "Frame of the map");
  p.base_frame_id = declare<std::string>(node, "base_frame_id", "base_link", "Vehicle frame");
  p.output_rate = declare<double>(
    node, "output_rate", 50.0, "Rate of the outputs, extrapolated with the twists [Hz]");
  if (!(p.output_rate > 0.0)) {
    throw std::invalid_argument("parameter 'output_rate' must be positive");
  }
  p.tf_timeout = declare<double>(node, "tf_timeout", 0.1, "Timeout of transform lookups [s]");
  p.default_initial_pose_stddev = amcl_3d::declareVector6(
    node, "default_initial_pose_stddev",
    (amcl_3d::Vector6d() << 0.5, 0.5, 0.1, 0.02, 0.02, 0.2).finished(),
    "Std dev used when an initial pose has no covariance: x, y, z [m], roll, pitch, yaw [rad]");
  p.map.radius = declare<double>(
    node, "map.radius", 150.0, "Map cells within this of the estimate are loaded [m]");
  p.map.update_distance = declare<double>(
    node, "map.update_distance", 50.0, "The map is updated once the estimate moved this far [m]");
  if (!(p.map.update_distance > 0.0 && p.map.update_distance < p.map.radius)) {
    throw std::invalid_argument(
      "parameter 'map.update_distance' must be positive and below 'map.radius'");
  }
  p.align.search = amcl_3d::declareGlobalSearchParams(node, "align.search", thread_num);
  p.relocalization =
    amcl_3d::declareRelocalizationParams(node, "relocalization", p.align.search.candidate_stddev);
  p.align.search_min_radius = declare<double>(
    node, "align.search.min_radius", 10.0, "The search covers at least this around the guess [m]");
  p.align.search_sigmas = declare<double>(
    node, "align.search.sigmas", 3.0, "... and this many horizontal std devs of the guess");
  p.align.search_half_height =
    declare<double>(node, "align.search.half_height", 10.0, "... and this above and below it [m]");
  p.align.particle_num = amcl_3d::declareCount(
    node, "align.particle_num", 5000,
    "Particles drawn from the guess of an alignment, besides those around the candidates");
  p.align.min_scan_num =
    amcl_3d::declareCount(node, "align.min_scan_num", 5, "Scans before an alignment may end");
  p.align.max_position_stddev = declare<double>(
    node, "align.max_position_stddev", 0.1,
    "An alignment ends when the particles gather within this horizontal std dev [m]");
  p.align.max_yaw_stddev =
    declare<double>(node, "align.max_yaw_stddev", 0.02, "... and this yaw std dev [rad]");
  p.align.timeout = declare<double>(
    node, "align.timeout", 20.0, "An alignment that has not converged ends unreliable [s]");
  if (p.align.particle_num == 0 || !(p.align.timeout > 0.0)) {
    throw std::invalid_argument(
      "parameters 'align.particle_num' and 'align.timeout' must be positive");
  }
  p.stop_vx_threshold = declare<double>(
    node, "stop_filter.vx_threshold", 0.1,
    "kinematic_state has a zero twist below this forward speed ... [m/s]");
  p.stop_wz_threshold =
    declare<double>(node, "stop_filter.wz_threshold", 0.02, "... and this yaw rate [rad/s]");
  p.accel_lowpass_gain =
    declare<double>(node, "accel_lowpass_gain", 0.9, "Low-pass gain of the acceleration (0: none)");
  p.publish_particles =
    declare<bool>(node, "publish_particles", true, "Publish the particles on debug/particles");
  p.diagnostics_period =
    declare<double>(node, "diagnostics.period", 1.0, "Period of the statuses on /diagnostics [s]");
  if (!(p.diagnostics_period > 0.0)) {
    throw std::invalid_argument("parameter 'diagnostics.period' must be positive");
  }
  p.diagnostics = amcl_3d::declareDiagnosticsParams(node);
  p.scan_matching_diagnostic_name = declare<std::string>(
    node, "diagnostics.scan_matching_name", "ndt_scan_matcher: scan_matching_status",
    "Status of the scan matching (the one Autoware's diagnostic graph reads for NDT)");
  p.fusion_diagnostic_name = declare<std::string>(
    node, "diagnostics.fusion_name", "localization: ekf_localizer",
    "Status of the fusion (the one Autoware's diagnostic graph reads for the EKF)");
  p.max_twist_age = declare<double>(
    node, "diagnostics.max_twist_age", 1.0,
    "The fusion status warns when no velocity or IMU arrived for this long [s]");
  return p;
}

amcl_3d::LocalizerParams declareAlgorithmParams(
  rclcpp::Node & node, size_t thread_num, bool diagnostics)
{
  amcl_3d::LocalizerParams p = amcl_3d::declareLocalizerParams(node, thread_num);
  // the diagnostics ask the localizer for the scan constraints
  p.scan_constraints.enabled = diagnostics;
  return p;
}

amcl_3d::PoseWithCovariance withCovariance(
  amcl_3d::PoseWithCovariance pose, const amcl_3d::Vector6d & default_stddev)
{
  if (pose.covariance.diagonal().isZero()) {
    pose.covariance = default_stddev.cwiseAbs2().asDiagonal();
  }
  return pose;
}

/// How far apart all particles are: the horizontal position std dev (largest axis) and the yaw
/// std dev (circular), whatever their clusters.
struct Spread
{
  double position;
  double yaw;
};

Spread particleSpread(const amcl_3d::ParticleSet & particles)
{
  const Eigen::VectorXd weights = particles.weights();
  const Eigen::Vector2d mean = particles.positions().leftCols<2>().transpose() * weights;
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  Eigen::Vector2d heading = Eigen::Vector2d::Zero();  // weighted mean of the unit headings
  for (size_t i = 0; i < particles.size(); ++i) {
    const auto index = static_cast<Eigen::Index>(i);
    const Eigen::Vector2d d = particles.positions().row(index).head<2>().transpose() - mean;
    covariance += weights(index) * d * d.transpose();
    const Eigen::Vector3d x_axis = particles.pose(i).orientation * Eigen::Vector3d::UnitX();
    heading += weights(index) * x_axis.head<2>().normalized();
  }
  Spread spread;
  spread.position = std::sqrt(
    std::max(0.0, Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(covariance).eigenvalues()(1)));
  // circular std dev from the length of the mean heading
  const double length = std::clamp(heading.norm(), 1e-12, 1.0);
  spread.yaw = std::sqrt(-2.0 * std::log(length));
  return spread;
}

diagnostic_msgs::msg::KeyValue keyValue(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}

bool samePose(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
{
  constexpr double kTolerance = 1e-6;
  return std::abs(a.position.x - b.position.x) < kTolerance &&
         std::abs(a.position.y - b.position.y) < kTolerance &&
         std::abs(a.position.z - b.position.z) < kTolerance &&
         std::abs(a.orientation.x - b.orientation.x) < kTolerance &&
         std::abs(a.orientation.y - b.orientation.y) < kTolerance &&
         std::abs(a.orientation.z - b.orientation.z) < kTolerance &&
         std::abs(a.orientation.w - b.orientation.w) < kTolerance;
}
}  // namespace

AutowareAmcl3dNode::AutowareAmcl3dNode(const rclcpp::NodeOptions & options)
: Node("amcl_3d", options),
  thread_num_(amcl_3d::declareThreadNum(*this)),
  params_(declareNodeParams(*this, thread_num_)),
  likelihood_params_(amcl_3d::declarePointCloudLikelihoodParams(*this, thread_num_)),
  localizer_(std::make_unique<amcl_3d::Localizer>(declareAlgorithmParams(
    *this, thread_num_, params_.diagnostics.min_scan_constraint_ratio > 0.0))),
  diagnostics_(params_.diagnostics),
  acceleration_estimator_(params_.accel_lowpass_gain),
  tf_buffer_(get_clock()),
  tf_listener_(tf_buffer_),
  tf_broadcaster_(*this)
{
  if (params_.relocalization.enabled) {
    relocalization_.emplace(params_.relocalization.params);
  }
  using std::placeholders::_1;
  using std::placeholders::_2;
  namespace specs = autoware::component_interface_specs;
  using specs::localization::Acceleration;
  using specs::localization::KinematicState;

  kinematic_state_pub_ = create_publisher<nav_msgs::msg::Odometry>(
    "output/kinematic_state", specs::get_qos<KinematicState>());
  acceleration_pub_ = create_publisher<geometry_msgs::msg::AccelWithCovarianceStamped>(
    "output/acceleration", specs::get_qos<Acceleration>());
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("output/pose", 1);
  pose_with_covariance_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "output/pose_with_covariance", 1);
  twist_with_covariance_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
    "output/twist_with_covariance", 1);
  scan_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "debug/scan_pose_with_covariance", 1);
  particles_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("debug/particles", 1);
  diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

  points_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "input/pointcloud", rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&AutowareAmcl3dNode::onPointCloud, this, _1));
  twist_sub_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
    "input/twist", rclcpp::QoS(100), std::bind(&AutowareAmcl3dNode::onTwist, this, _1));
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "input/imu", rclcpp::SensorDataQoS().keep_last(100),
    std::bind(&AutowareAmcl3dNode::onImu, this, _1));
  initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "input/initialpose", 1, std::bind(&AutowareAmcl3dNode::onInitialPose, this, _1));

  align_srv_ = create_service<AlignService>(
    "ndt_align_srv",
    [this](
      std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<AlignService::Request> request) {
      onAlign(header, request);
    });
  ekf_trigger_srv_ = create_service<std_srvs::srv::SetBool>(
    "ekf_trigger_node", std::bind(&AutowareAmcl3dNode::onTrigger, this, _1, _2));
  ndt_trigger_srv_ = create_service<std_srvs::srv::SetBool>(
    "ndt_trigger_node", std::bind(&AutowareAmcl3dNode::onTrigger, this, _1, _2));
  map_client_ = create_client<DifferentialMap::Service>("pcd_loader_service");

  output_timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / params_.output_rate),
    [this]() { publishOutputs(); });
  map_timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(200), [this]() {
    updateMap();
    pollSearch();
    updateAlignment();
    pollRelocalization();
  });
  diagnostics_timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(params_.diagnostics_period),
    [this]() { publishDiagnostics(); });
}

std::optional<Eigen::Isometry3d> AutowareAmcl3dNode::lookupTransform(
  const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & stamp)
{
  if (target_frame == source_frame) {
    return Eigen::Isometry3d::Identity();
  }
  try {
    const auto transform = tf_buffer_.lookupTransform(
      target_frame, source_frame, stamp, rclcpp::Duration::from_seconds(params_.tf_timeout));
    return tf2::transformToEigen(transform);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kThrottleMs, "%s", e.what());
    return std::nullopt;
  }
}

// ---- inputs

void AutowareAmcl3dNode::onPointCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  diagnostics_.onInput("pointcloud", now().seconds());
  const bool searching = alignment_ && alignment_->stage == Alignment::Stage::kSearching;
  if (!searching && !localizer_->isInitialized()) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), kThrottleMs, "waiting for the initial pose");
    return;
  }
  if (!activated_ && !alignment_) {
    return;
  }
  const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
  const auto base_from_sensor = lookupTransform(params_.base_frame_id, msg->header.frame_id, stamp);
  if (!base_from_sensor) {
    return;
  }
  auto scan = std::make_shared<amcl_3d::PointCloud>();
  pcl::fromROSMsg(*msg, *scan);
  std::vector<int> kept;
  pcl::removeNaNFromPointCloud(*scan, *scan, kept);
  pcl::transformPointCloud(*scan, *scan, base_from_sensor->matrix().cast<float>());
  if (searching) {
    // no scan is fused meanwhile: the twists since the searched one stay buffered
    startSearch(scan, amcl_3d::fromMsg(msg->header.stamp));
    return;
  }

  const amcl_3d::LocalizerStatus status =
    localizer_->updateWithPointCloud(*scan, amcl_3d::fromMsg(msg->header.stamp));
  if (status != amcl_3d::LocalizerStatus::kOk) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs, "scan skipped: %s", amcl_3d::toString(status));
    return;
  }
  const std::optional<double> inlier_ratio =
    localizer_->lastScanInlierRatio(amcl_3d::Localizer::kPointCloudSensor);
  diagnostics_.onScan(inlier_ratio, localizer_->lastLikelihood().max, now().seconds());
  if (
    relocalization_ && !alignment_ &&
    relocalization_->onScan(
      *localizer_, inlier_ratio, search_, scan,
      gravity_.attitude().value_or(amcl_3d::attitudeOf(localizer_->estimate().pose.orientation)))) {
    RCLCPP_INFO(
      get_logger(),
      "scans fit poorly (%.0f %% of the points near the map): searching around the estimate",
      inlier_ratio.value_or(0.0) * 100.0);
  }
  publishScanEstimate();
  if (alignment_) {
    ++alignment_->scan_num;
    updateAlignment();
  }
}

void AutowareAmcl3dNode::onTwist(
  const geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr & msg)
{
  // the vehicle velocity is in the base frame (vehicle_velocity_converter)
  diagnostics_.onInput("vehicle velocity", now().seconds());
  vehicle_twist_ = *msg;
}

void AutowareAmcl3dNode::onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
{
  diagnostics_.onInput("imu", now().seconds());
  last_imu_time_ = now();
  if (!vehicle_twist_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), kThrottleMs, "waiting for the velocity");
    return;
  }
  if (!base_from_imu_) {
    const auto transform =
      lookupTransform(params_.base_frame_id, msg->header.frame_id, rclcpp::Time(0));
    if (!transform) {
      return;
    }
    base_from_imu_ = Eigen::Quaterniond(transform->rotation());
  }
  const Eigen::Matrix3d rotation = base_from_imu_->toRotationMatrix();
  angular_velocity_ =
    rotation *
    Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  angular_velocity_covariance_ = rotation *
                                 Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
                                   msg->angular_velocity_covariance.data()) *
                                 rotation.transpose();

  amcl_3d::Twist twist;
  const auto & linear = vehicle_twist_->twist.twist.linear;
  twist.linear = Eigen::Vector3d(linear.x, linear.y, linear.z);
  twist.angular = *angular_velocity_;
  // the specific force less the vehicle's own acceleration: the reaction to gravity
  gravity_.add(
    rotation *
      Eigen::Vector3d(
        msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z),
    twist, amcl_3d::fromMsg(msg->header.stamp));
  const amcl_3d::LocalizerStatus status =
    localizer_->addTwist(twist, amcl_3d::fromMsg(msg->header.stamp));
  if (status != amcl_3d::LocalizerStatus::kOk) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs, "twist skipped: %s", amcl_3d::toString(status));
  }
}

void AutowareAmcl3dNode::onInitialPose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg)
{
  if (aligned_pose_ && samePose(msg->pose.pose, *aligned_pose_)) {
    // pose_initializer passes on the answer of the alignment: the filter is already there
    aligned_pose_.reset();
    return;
  }
  aligned_pose_.reset();
  const auto map_from_msg =
    lookupTransform(params_.map_frame_id, msg->header.frame_id, rclcpp::Time(0));
  if (!map_from_msg) {
    RCLCPP_ERROR(
      get_logger(), "cannot transform the initial pose from %s", msg->header.frame_id.c_str());
    return;
  }
  const amcl_3d::PoseWithCovariance pose = withCovariance(
    amcl_3d::transform(amcl_3d::fromMsg(msg->pose), *map_from_msg),
    params_.default_initial_pose_stddev);
  rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
  if (stamp.nanoseconds() == 0) {
    stamp = now();
  }
  try {
    localizer_->initialize(pose, amcl_3d::Time{stamp.nanoseconds()});
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR(get_logger(), "initial pose rejected: %s", e.what());
    return;
  }
  onInitialized();
  RCLCPP_INFO(
    get_logger(), "initialized at (%.2f, %.2f, %.2f)", pose.pose.position.x(),
    pose.pose.position.y(), pose.pose.position.z());
}

void AutowareAmcl3dNode::onTrigger(
  const std_srvs::srv::SetBool::Request::SharedPtr request,
  std_srvs::srv::SetBool::Response::SharedPtr response)
{
  if (activated_ != request->data) {
    acceleration_estimator_.reset();
    RCLCPP_INFO(get_logger(), request->data ? "activated" : "deactivated");
  }
  activated_ = request->data;
  response->success = true;
}

// ---- alignment

void AutowareAmcl3dNode::onAlign(
  const std::shared_ptr<rmw_request_id_t> & header,
  const std::shared_ptr<AlignService::Request> & request)
{
  AlignService::Response response;
  response.success = false;
  if (alignment_) {
    RCLCPP_WARN(get_logger(), "alignment requested while one is running: rejected");
    align_srv_->send_response(*header, response);
    return;
  }
  const auto & guess_msg = request->pose_with_covariance;
  const auto map_from_msg =
    lookupTransform(params_.map_frame_id, guess_msg.header.frame_id, rclcpp::Time(0));
  if (!map_from_msg) {
    align_srv_->send_response(*header, response);
    return;
  }
  const amcl_3d::PoseWithCovariance guess = withCovariance(
    amcl_3d::transform(amcl_3d::fromMsg(guess_msg.pose), *map_from_msg),
    params_.default_initial_pose_stddev);
  if (!guess.pose.position.allFinite() || !guess.covariance.allFinite()) {
    RCLCPP_ERROR(get_logger(), "alignment guess rejected: not finite");
    align_srv_->send_response(*header, response);
    return;
  }
  const rclcpp::Time stamp = now();
  aligned_pose_.reset();
  amcl_3d::Time guess_stamp = amcl_3d::fromMsg(guess_msg.header.stamp);
  if (guess_stamp.nanoseconds == 0) {
    guess_stamp = amcl_3d::Time{stamp.nanoseconds()};
  }
  alignment_ = Alignment{
    Alignment::Stage::kSearching,
    guess,
    guess_stamp,
    header,
    stamp + rclcpp::Duration::from_seconds(params_.align.timeout),
    0};
  if (relocalization_) {
    relocalization_->reset();  // the particles start anew
  }
  map_center_.reset();  // load the map around the guess
  updateMap();
  RCLCPP_INFO(
    get_logger(), "aligning around (%.2f, %.2f, %.2f): searching the next scan",
    guess.pose.position.x(), guess.pose.position.y(), guess.pose.position.z());
}

void AutowareAmcl3dNode::startSearch(
  const std::shared_ptr<const amcl_3d::PointCloud> & scan, const amcl_3d::Time & stamp)
{
  const amcl_3d::PoseWithCovariance & guess = alignment_->guess;
  const bool map_around_guess = map_center_ &&
                                (*map_center_ - guess.pose.position.head<2>()).norm() < 1e-3 &&
                                !map_request_pending_ && !map_build_.valid();
  if (!search_ || !map_around_guess || search_task_.running()) {
    return;
  }
  const double stddev = std::sqrt(std::max(
    0.0, Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(guess.covariance.topLeftCorner<2, 2>())
           .eigenvalues()(1)));
  // driven since the guess, at the current speed
  const double driven = vehicle_twist_ ? std::abs(vehicle_twist_->twist.twist.linear.x) *
                                           std::max(0.0, stamp - alignment_->guess_stamp)
                                       : 0.0;
  const double radius =
    std::max(params_.align.search_min_radius, params_.align.search_sigmas * stddev) + driven;
  alignment_->driven = driven;
  // roll and pitch: gravity from the IMU, else the guess's
  const Eigen::Quaterniond attitude =
    gravity_.attitude().value_or(amcl_3d::attitudeOf(guess.pose.orientation));
  search_task_.start(
    search_, scan, attitude,
    amcl_3d::SearchRegion::around(guess.pose.position, radius, params_.align.search_half_height),
    stamp);
  const Eigen::Vector3d rpy = attitude.toRotationMatrix().eulerAngles(2, 1, 0);
  RCLCPP_INFO(
    get_logger(), "searching the scan %.0f m around the guess, roll %.2f pitch %.2f deg", radius,
    rpy(2) * 180.0 / M_PI, rpy(1) * 180.0 / M_PI);
}

void AutowareAmcl3dNode::pollSearch()
{
  std::optional<amcl_3d::GlobalSearchTask::Outcome> outcome;
  try {
    outcome = search_task_.poll();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "search failed: %s", e.what());
    return;
  }
  if (!outcome || !alignment_ || alignment_->stage != Alignment::Stage::kSearching) {
    return;
  }
  const amcl_3d::BranchAndBoundSearch::Result & result = outcome->result;
  // the candidates are proposals: the guess stays a prior of its own, so that wrong candidates
  // (a scan that fits elsewhere better) cannot take every particle away from it. Its horizontal
  // spread grows by the distance driven since, in an unknown direction.
  amcl_3d::PoseWithCovariance guess = alignment_->guess;
  guess.covariance(0, 0) += alignment_->driven * alignment_->driven;
  guess.covariance(1, 1) += alignment_->driven * alignment_->driven;
  std::vector<amcl_3d::MixturePoseSampler::Component> components =
    amcl_3d::candidateComponents(result.candidates, params_.align.search.candidate_stddev);
  const double candidate_num = static_cast<double>(components.size());
  for (auto & component : components) {
    component.weight = static_cast<double>(params_.align.search.particle_num) / candidate_num;
  }
  components.push_back(
    {guess.pose, guess.covariance, static_cast<double>(params_.align.particle_num)});
  const size_t particle_num = params_.align.particle_num +
                              (result.candidates.empty() ? 0 : params_.align.search.particle_num);
  try {
    const amcl_3d::MixturePoseSampler sampler(components);
    localizer_->initialize(
      [&](amcl_3d::RandomGenerator & rng) { return sampler.sample(rng); }, particle_num,
      outcome->stamp);
    if (result.candidates.empty()) {
      RCLCPP_WARN(
        get_logger(), "search found no pose with %.0f %% of the scan in the map (%.2f s)",
        params_.align.search.search.min_score * 100.0, result.seconds);
    } else {
      const amcl_3d::Pose & best = result.candidates.front().pose;
      RCLCPP_INFO(
        get_logger(),
        "search: %zu candidates in %.2f s%s, best at (%.2f, %.2f) with %.0f %% of the scan in "
        "the map",
        result.candidates.size(), result.seconds, result.timed_out ? " (timed out)" : "",
        best.position.x(), best.position.y(), result.candidates.front().score * 100.0);
    }
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR(get_logger(), "alignment failed: %s", e.what());
    AlignService::Response response;
    response.success = false;
    align_srv_->send_response(*alignment_->header, response);
    alignment_.reset();
    return;
  }
  diagnostics_.reset();
  acceleration_estimator_.reset();
  alignment_->stage = Alignment::Stage::kConverging;
}

void AutowareAmcl3dNode::updateAlignment()
{
  if (!alignment_) {
    return;
  }
  if (
    alignment_->stage == Alignment::Stage::kConverging &&
    alignment_->scan_num >= params_.align.min_scan_num) {
    const Spread spread = particleSpread(localizer_->particles());
    if (
      spread.position <= params_.align.max_position_stddev &&
      spread.yaw <= params_.align.max_yaw_stddev) {
      finishAlignment(true);
      return;
    }
  }
  if (now() > alignment_->deadline) {
    finishAlignment(false);
  }
}

void AutowareAmcl3dNode::finishAlignment(bool converged)
{
  const Alignment alignment = *alignment_;
  alignment_.reset();
  AlignService::Response response;
  if (alignment.scan_num == 0) {
    RCLCPP_ERROR(
      get_logger(), "alignment timed out without a scan (map %s)",
      has_map_ ? "loaded" : "not loaded");
    response.success = false;
    align_srv_->send_response(*alignment.header, response);
    return;
  }
  const amcl_3d::PoseWithCovariance estimate = localizer_->estimate();
  const std::optional<double> inlier_ratio =
    localizer_->lastScanInlierRatio(amcl_3d::Localizer::kPointCloudSensor);
  if (inlier_ratio && *inlier_ratio < params_.diagnostics.min_inlier_ratio) {
    // a pose the scans do not fit (e.g. another level, or the guess too far off): fail, so that
    // pose_initializer reports it and is asked again, rather than starting from it
    RCLCPP_ERROR(
      get_logger(),
      "alignment failed after %zu scans: only %.0f %% of the scan near the map at (%.2f, %.2f, "
      "%.2f)",
      alignment.scan_num, *inlier_ratio * 100.0, estimate.pose.position.x(),
      estimate.pose.position.y(), estimate.pose.position.z());
    response.success = false;
    align_srv_->send_response(*alignment.header, response);
    return;
  }
  response.success = true;
  response.reliable = converged;
  response.pose_with_covariance.header.stamp =
    rclcpp::Time(localizer_->stamp().nanoseconds, get_clock()->get_clock_type());
  response.pose_with_covariance.header.frame_id = params_.map_frame_id;
  response.pose_with_covariance.pose = amcl_3d::toMsg(estimate);
  // back to the usual particle number, around the estimate
  localizer_->initialize(estimate, localizer_->stamp());
  aligned_pose_ = response.pose_with_covariance.pose.pose;
  align_srv_->send_response(*alignment.header, response);
  RCLCPP_INFO(
    get_logger(),
    "alignment %s after %zu scans at (%.2f, %.2f, %.2f), %.0f %% of the scan near the map",
    converged ? "converged" : "timed out", alignment.scan_num, estimate.pose.position.x(),
    estimate.pose.position.y(), estimate.pose.position.z(), inlier_ratio.value_or(0.0) * 100.0);
}

void AutowareAmcl3dNode::pollRelocalization()
{
  if (!relocalization_ || alignment_) {
    return;
  }
  std::optional<amcl_3d::BackgroundRelocalization::Outcome> outcome;
  try {
    outcome = relocalization_->poll(*localizer_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "relocalization search failed: %s", e.what());
    return;
  }
  if (!outcome) {
    return;
  }
  if (!outcome->restarted()) {
    RCLCPP_INFO(get_logger(), "%s", outcome->description().c_str());
    return;
  }
  RCLCPP_WARN(get_logger(), "%s", outcome->description().c_str());
  // not onInitialized(): the map stays, the candidates being within the search radius of the
  // estimate
  diagnostics_.reset();
  relocalization_->reset();
}

void AutowareAmcl3dNode::onInitialized()
{
  diagnostics_.reset();
  if (relocalization_) {
    relocalization_->reset();
  }
  acceleration_estimator_.reset();
  map_center_.reset();  // initialized elsewhere: load there now
  updateMap();
}

// ---- map

void AutowareAmcl3dNode::updateMap()
{
  if (
    map_build_.valid() &&
    map_build_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    try {
      MapBuild build = map_build_.get();
      map_ = std::move(build.map);
      if (build.likelihood) {
        localizer_->setPointCloudLikelihood(build.likelihood);
        search_ = build.search;
        has_map_ = true;
        RCLCPP_INFO(
          get_logger(), "map of %zu cells set: %s", map_.cellNum(),
          build.likelihood->description().c_str());
      } else {
        RCLCPP_WARN(get_logger(), "no map cells around the estimate");
      }
    } catch (const std::exception & e) {
      // map_ keeps the cells it had: the next request asks for the others again
      RCLCPP_ERROR(get_logger(), "map not built: %s", e.what());
    }
  }
  const std::optional<Eigen::Vector2d> center = mapCenter();
  if (!center || map_request_pending_ || map_build_.valid()) {
    return;
  }
  const Eigen::Vector2d position = *center;
  if (map_center_ && (position - *map_center_).norm() < params_.map.update_distance) {
    return;
  }
  if (!map_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kThrottleMs, "map loading service not ready");
    return;
  }
  map_center_ = position;
  map_request_pending_ = true;
  map_client_->async_send_request(
    map_.request(position, params_.map.radius),
    [this](rclcpp::Client<DifferentialMap::Service>::SharedFuture future) {
      onMapResponse(future);
    });
}

std::optional<Eigen::Vector2d> AutowareAmcl3dNode::mapCenter() const
{
  if (alignment_ && alignment_->stage == Alignment::Stage::kSearching) {
    return alignment_->guess.pose.position.head<2>();
  }
  if (localizer_->isInitialized()) {
    return localizer_->estimate().pose.position.head<2>();
  }
  return std::nullopt;
}

void AutowareAmcl3dNode::onMapResponse(
  rclcpp::Client<DifferentialMap::Service>::SharedFuture future)
{
  map_request_pending_ = false;
  const auto response = future.get();
  if (response->new_pointcloud_with_ids.empty() && response->ids_to_remove.empty()) {
    return;
  }
  map_build_ = std::async(
    std::launch::async,
    [map = map_, response, params = likelihood_params_, search = params_.align.search]() mutable {
      map.apply(*response);
      MapBuild build{std::move(map), nullptr, nullptr};
      if (build.map.cellNum() > 0) {
        const amcl_3d::PointCloud::Ptr points = build.map.merged();
        build.likelihood = amcl_3d::createPointCloudLikelihood(points, params);
        build.search = std::make_shared<amcl_3d::BranchAndBoundSearch>(
          std::make_shared<amcl_3d::MultiResolutionVoxelMap>(*points, search.map), search.search);
      }
      return build;
    });
}

// ---- outputs

void AutowareAmcl3dNode::publishOutputs()
{
  if (!activated_ || !localizer_->isInitialized() || !vehicle_twist_ || !angular_velocity_) {
    return;
  }
  const rclcpp::Time stamp = now();
  const amcl_3d::PoseWithCovariance estimate =
    localizer_->extrapolate(amcl_3d::Time{stamp.nanoseconds()});

  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = params_.map_frame_id;
  pose.pose = amcl_3d::toMsg(estimate);
  pose_with_covariance_pub_->publish(pose);
  geometry_msgs::msg::PoseStamped pose_stamped;
  pose_stamped.header = pose.header;
  pose_stamped.pose = pose.pose.pose;
  pose_pub_->publish(pose_stamped);

  geometry_msgs::msg::TwistWithCovarianceStamped twist;
  twist.header.stamp = stamp;
  twist.header.frame_id = params_.base_frame_id;
  twist.twist.twist.linear = vehicle_twist_->twist.twist.linear;
  const Eigen::Vector3d angular = *angular_velocity_ - localizer_->angularVelocityBias();
  twist.twist.twist.angular.x = angular.x();
  twist.twist.twist.angular.y = angular.y();
  twist.twist.twist.angular.z = angular.z();
  using RowMajor6d = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  Eigen::Map<RowMajor6d> covariance(twist.twist.covariance.data());
  covariance.topLeftCorner<3, 3>() =
    Eigen::Map<const RowMajor6d>(vehicle_twist_->twist.covariance.data()).topLeftCorner<3, 3>();
  covariance.bottomRightCorner<3, 3>() = angular_velocity_covariance_;
  twist_with_covariance_pub_->publish(twist);

  nav_msgs::msg::Odometry odometry;
  odometry.header = pose.header;
  odometry.child_frame_id = params_.base_frame_id;
  odometry.pose = pose.pose;
  odometry.twist = twist.twist;
  if (isStopped(twist.twist.twist, params_.stop_vx_threshold, params_.stop_wz_threshold)) {
    odometry.twist.twist = geometry_msgs::msg::Twist();
  }
  kinematic_state_pub_->publish(odometry);
  auto acceleration = acceleration_estimator_.estimate(odometry.twist.twist, stamp);
  acceleration.header.frame_id = odometry.header.frame_id;
  acceleration_pub_->publish(acceleration);

  geometry_msgs::msg::TransformStamped transform =
    tf2::eigenToTransform(amcl_3d::toIsometry(estimate.pose));
  transform.header = pose.header;
  transform.child_frame_id = params_.base_frame_id;
  tf_broadcaster_.sendTransform(transform);
}

void AutowareAmcl3dNode::publishScanEstimate()
{
  const rclcpp::Time stamp(localizer_->stamp().nanoseconds, get_clock()->get_clock_type());
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = params_.map_frame_id;
  pose.pose = amcl_3d::toMsg(localizer_->estimate());
  scan_pose_pub_->publish(pose);

  if (params_.publish_particles && particles_pub_->get_subscription_count() > 0) {
    geometry_msgs::msg::PoseArray particles;
    particles.header = pose.header;
    const amcl_3d::ParticleSet & set = localizer_->particles();
    particles.poses.reserve(set.size());
    for (size_t i = 0; i < set.size(); ++i) {
      particles.poses.push_back(amcl_3d::toMsg(set.pose(i)));
    }
    particles_pub_->publish(particles);
  }
}

void AutowareAmcl3dNode::publishDiagnostics()
{
  const rclcpp::Time time = now();
  const char * activated = activated_ ? "True" : "False";
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = time;

  DiagnosticStatus scan_matching = diagnostics_.status(*localizer_, has_map_, time.seconds());
  scan_matching.name = params_.scan_matching_diagnostic_name;
  scan_matching.hardware_id = get_name();
  scan_matching.values.push_back(keyValue("is_activated", activated));
  array.status.push_back(scan_matching);

  DiagnosticStatus fusion;
  fusion.name = params_.fusion_diagnostic_name;
  fusion.hardware_id = get_name();
  std::vector<std::string> problems;
  const auto warn = [&](const std::string & problem) {
    fusion.level = DiagnosticStatus::WARN;
    problems.push_back(problem);
  };
  fusion.level = DiagnosticStatus::OK;
  if (!activated_) {
    warn("process is not activated");
  }
  if (!localizer_->isInitialized()) {
    warn("initial pose is not set");
  }
  const auto age = [&](const std::optional<rclcpp::Time> & last) {
    return last ? (time - *last).seconds() : std::numeric_limits<double>::infinity();
  };
  const std::optional<rclcpp::Time> velocity_time =
    vehicle_twist_ ? std::optional<rclcpp::Time>(
                       rclcpp::Time(vehicle_twist_->header.stamp, get_clock()->get_clock_type()))
                   : std::nullopt;
  if (age(velocity_time) > params_.max_twist_age) {
    warn("no vehicle velocity");
  }
  if (age(last_imu_time_) > params_.max_twist_age) {
    warn("no imu");
  }
  for (size_t i = 0; i < problems.size(); ++i) {
    fusion.message += (i > 0 ? "; " : "") + problems[i];
  }
  if (problems.empty()) {
    fusion.message = "OK";
  }
  fusion.values.push_back(keyValue("is_activated", activated));
  fusion.values.push_back(
    keyValue("is_set_initialpose", localizer_->isInitialized() ? "True" : "False"));
  array.status.push_back(fusion);
  diagnostics_pub_->publish(array);
}

}  // namespace autoware_amcl_3d

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware_amcl_3d::AutowareAmcl3dNode)

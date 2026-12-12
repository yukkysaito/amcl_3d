#include "amcl_3d/amcl_3d_node.hpp"

#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <vector>

#include "amcl_3d/conversions.hpp"

namespace amcl_3d
{
namespace
{
constexpr int kThrottleMs = 5000;

/// The finite points of `msg`; `kept` (if given) receives the index of each in `msg`.
PointCloud::Ptr toPointCloud(
  const sensor_msgs::msg::PointCloud2 & msg, std::vector<int> * kept = nullptr)
{
  PointCloud::Ptr cloud(new PointCloud);
  pcl::fromROSMsg(msg, *cloud);
  std::vector<int> indices;
  pcl::removeNaNFromPointCloud(*cloud, *cloud, indices);
  if (kept) {
    *kept = std::move(indices);
  }
  return cloud;
}

/// Times [s] after the header stamp of the points `indices` of `msg` from the field
/// `deskew.time_field`; nullopt if the field is missing or not numeric.
std::optional<std::vector<float>> readPointTimes(
  const sensor_msgs::msg::PointCloud2 & msg, const std::vector<int> & indices,
  const NodeParams::ScanDeskew & deskew)
{
  using sensor_msgs::msg::PointField;
  const auto field = std::find_if(msg.fields.begin(), msg.fields.end(), [&](const PointField & f) {
    return f.name == deskew.time_field;
  });
  if (field == msg.fields.end()) {
    return std::nullopt;
  }
  const auto read = [&](const uint8_t * data) -> std::optional<double> {
    const auto as = [data](auto value) {
      std::memcpy(&value, data, sizeof(value));
      return static_cast<double>(value);
    };
    switch (field->datatype) {
      case PointField::INT8:
        return as(int8_t{});
      case PointField::UINT8:
        return as(uint8_t{});
      case PointField::INT16:
        return as(int16_t{});
      case PointField::UINT16:
        return as(uint16_t{});
      case PointField::INT32:
        return as(int32_t{});
      case PointField::UINT32:
        return as(uint32_t{});
      case PointField::FLOAT32:
        return as(float{});
      case PointField::FLOAT64:
        return as(double{});
      default:
        return std::nullopt;
    }
  };
  const double header_stamp = rclcpp::Time(msg.header.stamp).seconds();
  std::vector<float> times;
  times.reserve(indices.size());
  for (const int index : indices) {
    const auto i = static_cast<size_t>(index);
    const uint8_t * point =
      msg.data.data() + (i / msg.width) * msg.row_step + (i % msg.width) * msg.point_step;
    const std::optional<double> value = read(point + field->offset);
    if (!value) {
      return std::nullopt;
    }
    const double seconds = *value * deskew.time_scale;
    times.push_back(static_cast<float>(deskew.time_absolute ? seconds - header_stamp : seconds));
  }
  return times;
}
}  // namespace

Amcl3dNode::Amcl3dNode(const rclcpp::NodeOptions & options)
: Node("amcl_3d", options),
  params_(declareParams(*this)),
  localizer_(std::make_unique<Localizer>(params_.localizer)),
  velocity_estimator_(params_.node.velocity_source.window),
  diagnostics_(params_.node.diagnostics),
  tf_buffer_(get_clock()),
  tf_listener_(tf_buffer_),
  tf_broadcaster_(*this)
{
  using std::placeholders::_1;
  using std::placeholders::_2;

  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/output/pose", rclcpp::QoS(10));
  pose_with_covariance_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "~/output/pose_with_covariance", rclcpp::QoS(10));
  particles_pub_ =
    create_publisher<geometry_msgs::msg::PoseArray>("~/debug/particles", rclcpp::QoS(1));

  const NodeParams::MapTiles & tiles = params_.node.map_tiles;
  if (!tiles.directory.empty()) {
    map_tiles_ = std::make_unique<MapTiles>(tiles.directory, tiles.metadata);
    RCLCPP_INFO(
      get_logger(), "%zu map tiles in %s, loaded within %.0f m of the estimate",
      map_tiles_->tiles().size(), tiles.directory.c_str(), tiles.load_radius);
    map_tiles_timer_ =
      create_wall_timer(std::chrono::milliseconds(200), [this]() { updateMapTiles(); });
  } else if (params_.node.map_pcd_file.empty()) {
    map_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "~/input/map", rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&Amcl3dNode::onMap, this, _1));
  } else {
    PointCloud::Ptr map(new PointCloud);
    if (pcl::io::loadPCDFile(params_.node.map_pcd_file, *map) != 0) {
      throw std::runtime_error("failed to load the map: " + params_.node.map_pcd_file);
    }
    setMapPoints(map);
  }
  initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "~/input/initialpose", rclcpp::QoS(1), std::bind(&Amcl3dNode::onInitialPose, this, _1));
  using VelocitySource = NodeParams::VelocitySource;
  const VelocitySource & velocity_source = params_.node.velocity_source;
  if (velocity_source.usesOdometry()) {
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/input/odom", rclcpp::SensorDataQoS().keep_last(100),
      std::bind(&Amcl3dNode::onOdometry, this, _1));
  }
  if (velocity_source.angular == VelocitySource::Angular::kImu) {
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "~/input/imu", rclcpp::SensorDataQoS().keep_last(100),
      std::bind(&Amcl3dNode::onImu, this, _1));
  }
  for (size_t i = 0; i < params_.node.point_cloud_topics.size(); ++i) {
    const std::string & topic = params_.node.point_cloud_topics[i];
    SensorId sensor = Localizer::kPointCloudSensor;
    if (i > 0) {
      SensorParams sensor_params = params_.localizer.point_cloud_sensor;
      sensor_params.name = topic;
      sensor = localizer_->addSensor(sensor_params);
    }
    scan_sensors_.push_back(sensor);
    points_subs_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS().keep_last(1),
      [this, sensor, topic](const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg) {
        diagnostics_.onInput(topic, now().seconds());
        onPointCloud(msg, sensor);
      }));
  }
  for (const NodeParams::PoseInput & input : params_.node.pose_inputs) {
    const SensorId sensor = localizer_->addSensor(input.sensor);
    pose_subs_.push_back(create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      input.topic, rclcpp::SensorDataQoS().keep_last(10),
      [this, &input,
       sensor](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg) {
        diagnostics_.onInput(input.name, now().seconds());
        onPose(msg, input, sensor);
      }));
  }
  global_localization_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/global_localization", std::bind(&Amcl3dNode::onGlobalLocalization, this, _1, _2));
  if (params_.node.relocalization.enabled) {
    relocalization_.emplace(params_.node.relocalization.params);
  }
  global_search_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
    pollGlobalSearch();
    pollRelocalization();
  });
  if (params_.node.diagnostics_period > 0.0) {
    diagnostics_pub_ =
      create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
    diagnostics_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(params_.node.diagnostics_period),
      [this]() { publishDiagnostics(); });
  }
}

std::optional<Eigen::Isometry3d> Amcl3dNode::lookupTransform(
  const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & stamp)
{
  if (target_frame == source_frame) {
    return Eigen::Isometry3d::Identity();
  }
  try {
    const auto transform = tf_buffer_.lookupTransform(
      target_frame, source_frame, stamp, rclcpp::Duration::from_seconds(params_.node.tf_timeout));
    return tf2::transformToEigen(transform);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kThrottleMs, "%s", e.what());
    return std::nullopt;
  }
}

Amcl3dNode::MapBuild Amcl3dNode::buildMap(const PointCloud::Ptr & map, const NodeParams & params)
{
  MapBuild build;
  build.point_num = map->size();
  build.likelihood = createPointCloudLikelihood(map, params.point_cloud_likelihood);
  const auto & global = params.global_localization;
  if (
    global.method == NodeParams::GlobalLocalization::Method::kSearch ||
    params.relocalization.enabled) {
    build.search = std::make_shared<BranchAndBoundSearch>(
      std::make_shared<MultiResolutionVoxelMap>(*map, global.search.map), global.search.search);
  }
  if (global.method == NodeParams::GlobalLocalization::Method::kUniform) {
    build.sampler = std::make_unique<GroundPoseSampler>(*map, global.sampler);
  }
  return build;
}

void Amcl3dNode::setMap(MapBuild build)
{
  RCLCPP_INFO(get_logger(), "%s", build.likelihood->description().c_str());
  localizer_->setPointCloudLikelihood(build.likelihood);
  global_sampler_ = std::move(build.sampler);
  global_search_ = std::move(build.search);
  RCLCPP_INFO(get_logger(), "map set: %zu points", build.point_num);
}

void Amcl3dNode::setMapPoints(const PointCloud::Ptr & map)
{
  try {
    setMap(buildMap(map, params_.node));
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR(get_logger(), "invalid map: %s", e.what());
  }
}

void Amcl3dNode::updateMapTiles()
{
  if (map_load_.valid()) {
    if (map_load_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return;
    }
    map_center_ = map_load_center_;  // also on failure: retried once the estimate moves on
    try {
      setMap(map_load_.get());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "map tiles not loaded: %s", e.what());
    }
  }
  if (!localizer_->isInitialized()) {
    return;
  }
  const NodeParams::MapTiles & params = params_.node.map_tiles;
  const Eigen::Vector2d position = localizer_->estimate().pose.position.head<2>();
  if (map_center_ && (position - *map_center_).norm() < params.update_distance) {
    return;
  }
  std::vector<MapTiles::Tile> tiles = map_tiles_->near(position, params.load_radius);
  if (tiles.empty()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs, "no map tiles within %.0f m of (%.1f, %.1f)",
      params.load_radius, position.x(), position.y());
    return;
  }
  RCLCPP_INFO(
    get_logger(), "loading %zu map tiles around (%.1f, %.1f)", tiles.size(), position.x(),
    position.y());
  map_load_center_ = position;
  map_load_ =
    std::async(std::launch::async, [tiles = std::move(tiles), node_params = params_.node]() {
      return buildMap(MapTiles::load(tiles), node_params);
    });
}

void Amcl3dNode::onMap(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  const auto global_from_map =
    lookupTransform(params_.node.global_frame_id, msg->header.frame_id, rclcpp::Time(0));
  if (!global_from_map) {
    RCLCPP_ERROR(get_logger(), "cannot transform the map from %s", msg->header.frame_id.c_str());
    return;
  }
  PointCloud::Ptr map = toPointCloud(*msg);
  pcl::transformPointCloud(*map, *map, global_from_map->matrix().cast<float>());
  setMapPoints(map);
}

void Amcl3dNode::onInitialPose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg)
{
  const auto global_from_msg =
    lookupTransform(params_.node.global_frame_id, msg->header.frame_id, rclcpp::Time(0));
  if (!global_from_msg) {
    RCLCPP_ERROR(
      get_logger(), "cannot transform the initial pose from %s", msg->header.frame_id.c_str());
    return;
  }
  PoseWithCovariance initial_pose = transform(fromMsg(msg->pose), *global_from_msg);
  if (initial_pose.covariance.diagonal().isZero()) {
    RCLCPP_WARN(get_logger(), "initial pose has no covariance, using default_initial_pose_stddev");
    initial_pose.covariance = params_.node.default_initial_pose_stddev.cwiseAbs2().asDiagonal();
  }
  // RViz stamps with its own clock, which may not be the node's (use_sim_time)
  rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
  if (stamp.nanoseconds() == 0 || isAhead(stamp)) {
    stamp = now();
  }
  try {
    localizer_->initialize(initial_pose, Time{stamp.nanoseconds()});
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR(get_logger(), "initial pose rejected: %s", e.what());
    return;
  }
  onInitialized();

  const Pose & pose = initial_pose.pose;
  RCLCPP_INFO(
    get_logger(), "initialized at (%.2f, %.2f, %.2f) with %zu particles", pose.position.x(),
    pose.position.y(), pose.position.z(), localizer_->particles().size());
  publishEstimate(stamp);
}

void Amcl3dNode::onGlobalLocalization(
  const std_srvs::srv::Trigger::Request::SharedPtr /*request*/,
  std_srvs::srv::Trigger::Response::SharedPtr response)
{
  response->success = false;
  if (params_.node.global_localization.method == NodeParams::GlobalLocalization::Method::kSearch) {
    if (!global_search_) {
      response->message = "no map";
    } else if (!last_scan_) {
      response->message = "no scan";
    } else if (global_search_task_.running()) {
      response->message = "a search is running";
    } else {
      // roll and pitch: gravity, else the estimate's, else level
      Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();
      if (gravity_.attitude()) {
        attitude = *gravity_.attitude();
      } else if (localizer_->isInitialized()) {
        attitude = attitudeOf(localizer_->estimate().pose.orientation);
      }
      const MultiResolutionVoxelMap & map = global_search_->map();
      SearchRegion region;
      region.positions = Eigen::AlignedBox3d(
        map.minIndex().cast<double>() * map.resolution(),
        (map.maxIndex() + Eigen::Vector3i::Ones()).cast<double>() * map.resolution());
      global_search_task_.start(global_search_, last_scan_, attitude, region, last_scan_stamp_);
      response->success = true;
      response->message = "searching the newest scan in the map";
      RCLCPP_INFO(get_logger(), "global localization: %s", response->message.c_str());
    }
    return;
  }
  if (!global_sampler_) {
    response->message = "no map";
    return;
  }
  const rclcpp::Time stamp = now();
  localizer_->initialize(
    [this](RandomGenerator & rng) { return global_sampler_->sample(rng); },
    params_.node.global_localization.particle_num, Time{stamp.nanoseconds()});
  onInitialized();
  if (params_.localizer.resampling.type != ResamplerType::kKld) {
    RCLCPP_WARN(
      get_logger(),
      "global localization with systematic resampling keeps all %zu particles; use kld",
      params_.node.global_localization.particle_num);
  }
  response->success = true;
  response->message = "spread " + std::to_string(localizer_->particles().size()) +
                      " particles over " + std::to_string(global_sampler_->cellNum()) + " cells";
  RCLCPP_INFO(get_logger(), "global localization: %s", response->message.c_str());
  publishEstimate(stamp);
}

void Amcl3dNode::pollGlobalSearch()
{
  std::optional<GlobalSearchTask::Outcome> outcome;
  try {
    outcome = global_search_task_.poll();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "global search failed: %s", e.what());
    return;
  }
  if (!outcome) {
    return;
  }
  const BranchAndBoundSearch::Result & result = outcome->result;
  if (result.candidates.empty()) {
    RCLCPP_ERROR(
      get_logger(), "global search: no pose with %.0f %% of the scan in the map (%.2f s)",
      params_.node.global_localization.search.search.min_score * 100.0, result.seconds);
    return;
  }
  const GlobalSearchParams & params = params_.node.global_localization.search;
  const MixturePoseSampler sampler(candidateComponents(result.candidates, params.candidate_stddev));
  // at the scan's stamp: the twists since move the particles to now
  localizer_->initialize(
    [&sampler](RandomGenerator & rng) { return sampler.sample(rng); }, params.particle_num,
    outcome->stamp);
  onInitialized();
  const Pose & best = result.candidates.front().pose;
  RCLCPP_INFO(
    get_logger(),
    "global search: %zu candidates in %.2f s%s, best at (%.2f, %.2f, %.2f) with %.0f %% of the "
    "scan in the map",
    result.candidates.size(), result.seconds, result.timed_out ? " (timed out)" : "",
    best.position.x(), best.position.y(), best.position.z(),
    result.candidates.front().score * 100.0);
  publishEstimate(rclcpp::Time(outcome->stamp.nanoseconds, get_clock()->get_clock_type()));
}

void Amcl3dNode::pollRelocalization()
{
  if (!relocalization_ || global_search_task_.running()) {
    return;
  }
  std::optional<BackgroundRelocalization::Outcome> outcome;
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
  onInitialized();
  publishEstimate(rclcpp::Time(localizer_->stamp().nanoseconds, get_clock()->get_clock_type()));
}

bool Amcl3dNode::isAhead(const rclcpp::Time & stamp)
{
  const rclcpp::Time clock = now();
  if ((stamp - clock).seconds() <= params_.node.max_stamp_lead) {
    return false;
  }
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), kThrottleMs,
    "input stamped %.3f s ahead of the clock (max_stamp_lead %.3f s): another time source?",
    (stamp - clock).seconds(), params_.node.max_stamp_lead);
  return true;
}

void Amcl3dNode::addTwist(const Twist & twist, const builtin_interfaces::msg::Time & stamp)
{
  if (isAhead(rclcpp::Time(stamp, get_clock()->get_clock_type()))) {
    return;
  }
  const Time time = fromMsg(stamp);
  const LocalizerStatus status = localizer_->addTwist(twist, time);
  if (status != LocalizerStatus::kOk) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs, "twist skipped: %s", toString(status));
    return;
  }
  if (
    params_.node.publish_on_twist && localizer_->isInitialized() && !(time < localizer_->stamp())) {
    publishPose(rclcpp::Time(stamp, get_clock()->get_clock_type()), localizer_->extrapolate(time));
  }
}

void Amcl3dNode::onOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  diagnostics_.onInput("odometry", now().seconds());
  // nav_msgs/Odometry twist is expressed in child_frame_id, which should be the base frame.
  if (!msg->child_frame_id.empty() && msg->child_frame_id != params_.node.base_frame_id) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs,
      "odometry child_frame_id '%s' differs from base_frame_id '%s'", msg->child_frame_id.c_str(),
      params_.node.base_frame_id.c_str());
  }
  using VelocitySource = NodeParams::VelocitySource;
  const VelocitySource & source = params_.node.velocity_source;
  Twist twist = fromMsg(msg->twist.twist);
  if (source.angular == VelocitySource::Angular::kImu) {
    odom_linear_velocity_ = twist.linear;  // combined with the angular velocity in onImu()
    return;
  }
  const Twist estimated = velocity_estimator_.twist();
  if (source.linear == VelocitySource::Linear::kEstimate) {
    twist.linear = estimated.linear;
  }
  if (source.angular == VelocitySource::Angular::kEstimate) {
    twist.angular = estimated.angular;
  }
  addTwist(twist, msg->header.stamp);
}

void Amcl3dNode::onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
{
  diagnostics_.onInput("imu", now().seconds());
  const bool linear_from_odometry =
    params_.node.velocity_source.linear == NodeParams::VelocitySource::Linear::kOdometry;
  if (linear_from_odometry && !odom_linear_velocity_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), kThrottleMs, "waiting for odometry");
    return;
  }
  if (!base_from_imu_) {
    const auto transform =
      lookupTransform(params_.node.base_frame_id, msg->header.frame_id, rclcpp::Time(0));
    if (!transform) {
      return;
    }
    base_from_imu_ = Eigen::Quaterniond(transform->rotation());
  }
  Twist twist;
  twist.linear = linear_from_odometry ? *odom_linear_velocity_ : velocity_estimator_.twist().linear;
  twist.angular =
    *base_from_imu_ *
    Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  // the specific force less the base's own acceleration: the reaction to gravity
  gravity_.add(
    *base_from_imu_ *
      Eigen::Vector3d(
        msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z),
    twist, fromMsg(msg->header.stamp));
  addTwist(twist, msg->header.stamp);
}

void Amcl3dNode::onPointCloud(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg, SensorId sensor)
{
  const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
  if (isAhead(stamp)) {
    return;
  }
  if (
    localizer_->isInitialized() &&
    localizer_->stamp().seconds() - stamp.seconds() > params_.node.time_jump_threshold) {
    // Time jumped back (looping rosbag, restarted simulation): every scan would be stale.
    const PoseWithCovariance estimate = localizer_->estimate();
    RCLCPP_WARN(
      get_logger(), "time jumped back by %.1f s, restarting at the estimate",
      localizer_->stamp().seconds() - stamp.seconds());
    localizer_->initialize(estimate, fromMsg(msg->header.stamp));
    onInitialized();
  }
  const auto base_from_sensor =
    lookupTransform(params_.node.base_frame_id, msg->header.frame_id, stamp);
  if (!base_from_sensor) {
    return;
  }
  std::vector<int> kept;
  PointCloud::Ptr scan = toPointCloud(*msg, &kept);
  pcl::transformPointCloud(*scan, *scan, base_from_sensor->matrix().cast<float>());
  last_scan_ = scan;
  last_scan_stamp_ = fromMsg(msg->header.stamp);
  if (global_search_task_.running()) {
    return;  // the twists since the searched scan stay buffered while no scan is fused
  }
  if (!localizer_->isInitialized()) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs,
      "waiting for the initial pose (or ~/global_localization)");
    return;
  }
  std::vector<float> point_times;
  if (!params_.node.scan_deskew.time_field.empty()) {
    auto times = readPointTimes(*msg, kept, params_.node.scan_deskew);
    if (!times) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kThrottleMs, "scan without a numeric field '%s': not deskewed",
        params_.node.scan_deskew.time_field.c_str());
    } else {
      point_times = std::move(*times);
    }
  }

  const LocalizerStatus status =
    localizer_->updateWithPointCloud(sensor, *scan, fromMsg(msg->header.stamp), point_times);
  if (status != LocalizerStatus::kOk) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs, "scan skipped: %s", toString(status));
    return;
  }
  const std::optional<double> inlier_ratio = localizer_->lastScanInlierRatio(sensor);
  diagnostics_.onScan(inlier_ratio, localizer_->lastLikelihood().max, now().seconds());
  if (
    relocalization_ &&
    relocalization_->onScan(
      *localizer_, inlier_ratio, global_search_, scan,
      gravity_.attitude().value_or(attitudeOf(localizer_->estimate().pose.orientation)))) {
    RCLCPP_INFO(
      get_logger(),
      "scans fit poorly (%.0f %% of the points near the map): searching around the estimate",
      inlier_ratio.value_or(0.0) * 100.0);
  }
  if (localizer_->expansionResetCount() > reported_expansion_resets_) {
    reported_expansion_resets_ = localizer_->expansionResetCount();
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs,
      "expansion reset (best per-point likelihood %.3f), %zu so far",
      localizer_->lastLikelihood().max, reported_expansion_resets_);
  }
  // A delayed scan updates the past and replays the newer measurements: the estimate is the one at
  // the newest measurement.
  onEstimated();
  publishEstimate(rclcpp::Time(localizer_->stamp().nanoseconds, get_clock()->get_clock_type()));
}

void Amcl3dNode::onPose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg,
  const NodeParams::PoseInput & input, SensorId sensor)
{
  if (!localizer_->isInitialized()) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), kThrottleMs, "waiting for the initial pose");
    return;
  }
  if (isAhead(rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type()))) {
    return;
  }
  const auto global_from_msg =
    lookupTransform(params_.node.global_frame_id, msg->header.frame_id, rclcpp::Time(0));
  if (!global_from_msg) {
    return;
  }
  PoseWithCovariance observation = transform(fromMsg(msg->pose), *global_from_msg);
  observation.covariance *= input.covariance_scale;
  for (Eigen::Index i = 0; i < 6; ++i) {
    if (input.stddev_override(i) > 0.0) {
      observation.covariance.row(i).setZero();
      observation.covariance.col(i).setZero();
      observation.covariance(i, i) = input.stddev_override(i) * input.stddev_override(i);
    }
  }

  const Time stamp = fromMsg(msg->header.stamp);
  const bool newest = !(stamp < localizer_->stamp());
  const LocalizerStatus status =
    localizer_->updateWithPose(sensor, observation, input.observation, stamp);
  if (status != LocalizerStatus::kOk) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs, "pose input '%s' skipped: %s", input.name.c_str(),
      toString(status));
    return;
  }
  if (localizer_->sensorResetCount() > reported_sensor_resets_) {
    reported_sensor_resets_ = localizer_->sensorResetCount();
    RCLCPP_WARN(
      get_logger(),
      "particles reset to pose input '%s', inconsistent with all of them; %zu resets so far",
      input.name.c_str(), reported_sensor_resets_);
  }
  // a delayed pose updates the past: the newest estimate was already published. At the newest
  // stamp, e.g. a second pose input of the same message, the estimate changed: publish it.
  if (newest) {
    onEstimated();
    publishEstimate(rclcpp::Time(localizer_->stamp().nanoseconds, get_clock()->get_clock_type()));
  }
}

void Amcl3dNode::onEstimated()
{
  using VelocitySource = NodeParams::VelocitySource;
  const VelocitySource & source = params_.node.velocity_source;
  if (!source.usesEstimate()) {
    return;
  }
  velocity_estimator_.add(localizer_->stamp(), localizer_->estimate().pose);
  if (
    source.linear == VelocitySource::Linear::kEstimate &&
    source.angular == VelocitySource::Angular::kEstimate) {
    // no odometry or IMU adds the twists: valid from this measurement on
    localizer_->addTwist(velocity_estimator_.twist(), localizer_->stamp());
  }
}

void Amcl3dNode::onInitialized()
{
  velocity_estimator_.reset();
  diagnostics_.reset();
  if (relocalization_) {
    relocalization_->reset();
  }
  reported_expansion_resets_ = 0;
  reported_sensor_resets_ = 0;
  if (map_tiles_) {
    updateMapTiles();  // initialized elsewhere: load there now
  }
}

void Amcl3dNode::publishDiagnostics()
{
  diagnostic_msgs::msg::DiagnosticStatus status = diagnostics_.status(
    *localizer_, localizer_->hasPointCloudLikelihood(), now().seconds(), scan_sensors_);
  status.name = std::string(get_name()) + ": " + status.name;
  status.hardware_id = get_fully_qualified_name();
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(std::move(status));
  diagnostics_pub_->publish(array);
}

void Amcl3dNode::publishEstimate(const rclcpp::Time & stamp)
{
  // with publish_on_twist, the next twist publishes the pose: a measurement is older than the
  // twists, so publishing it here would go back in time
  if (!params_.node.publish_on_twist) {
    publishPose(stamp, localizer_->estimate());
  }
  if (params_.node.publish_particles && particles_pub_->get_subscription_count() > 0) {
    geometry_msgs::msg::PoseArray particles_msg;
    particles_msg.header.stamp = stamp;
    particles_msg.header.frame_id = params_.node.global_frame_id;
    const ParticleSet & particles = localizer_->particles();
    particles_msg.poses.reserve(particles.size());
    for (size_t i = 0; i < particles.size(); ++i) {
      particles_msg.poses.push_back(toMsg(particles.pose(i)));
    }
    particles_pub_->publish(particles_msg);
  }
}

void Amcl3dNode::publishPose(const rclcpp::Time & stamp, const PoseWithCovariance & estimate)
{
  geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
  pose_msg.header.stamp = stamp;
  pose_msg.header.frame_id = params_.node.global_frame_id;
  pose_msg.pose = toMsg(estimate);
  pose_with_covariance_pub_->publish(pose_msg);

  geometry_msgs::msg::PoseStamped pose_stamped;
  pose_stamped.header = pose_msg.header;
  pose_stamped.pose = pose_msg.pose.pose;
  pose_pub_->publish(pose_stamped);

  if (params_.node.publish_tf) {
    publishMapToOdom(stamp, estimate.pose);
  }
}

void Amcl3dNode::publishMapToOdom(const rclcpp::Time & stamp, const Pose & base_in_map)
{
  const auto odom_from_base =
    lookupTransform(params_.node.odom_frame_id, params_.node.base_frame_id, stamp);
  if (!odom_from_base) {
    return;
  }
  // map_from_odom * odom_from_base = map_from_base
  const Eigen::Isometry3d map_from_odom = toIsometry(base_in_map) * odom_from_base->inverse();

  geometry_msgs::msg::TransformStamped transform = tf2::eigenToTransform(map_from_odom);
  transform.header.stamp = stamp + rclcpp::Duration::from_seconds(params_.node.transform_tolerance);
  transform.header.frame_id = params_.node.global_frame_id;
  transform.child_frame_id = params_.node.odom_frame_id;
  tf_broadcaster_.sendTransform(transform);
}

}  // namespace amcl_3d

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(amcl_3d::Amcl3dNode)

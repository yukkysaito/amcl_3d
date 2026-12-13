#include "amcl_3d/parameters.hpp"

#include "amcl_3d_core/motion_model/motion_model_factory.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

namespace amcl_3d
{
namespace
{
ResamplerType toResamplerType(const std::string & name)
{
  if (name == "systematic") {
    return ResamplerType::kSystematic;
  }
  if (name == "kld") {
    return ResamplerType::kKld;
  }
  throw std::invalid_argument("parameter 'resampling.type' must be 'systematic' or 'kld': " + name);
}

EstimateType toEstimateType(const std::string & name)
{
  if (name == "best_cluster") {
    return EstimateType::kBestCluster;
  }
  if (name == "mean") {
    return EstimateType::kMean;
  }
  throw std::invalid_argument(
    "parameter 'estimate.type' must be 'best_cluster' or 'mean': " + name);
}

NodeParams::PoseInput declarePoseInput(rclcpp::Node & node, const std::string & name)
{
  if (name.empty()) {
    throw std::invalid_argument("parameter 'pose_inputs.names' has an empty name");
  }
  const std::string prefix = "pose_inputs." + name + ".";
  NodeParams::PoseInput input;
  input.name = name;
  input.topic = declare<std::string>(
    node, prefix + "topic", "~/input/" + name, "geometry_msgs/PoseWithCovarianceStamped topic");
  const auto components = declare<std::vector<bool>>(
    node, prefix + "components", std::vector<bool>(6, true),
    "Components used: x, y, z, roll, pitch, yaw");
  if (components.size() != 6) {
    throw std::invalid_argument("parameter '" + prefix + "components' must have 6 elements");
  }
  std::copy(components.begin(), components.end(), input.observation.observed.begin());
  if (std::none_of(components.begin(), components.end(), [](bool used) { return used; })) {
    throw std::invalid_argument("parameter '" + prefix + "components' uses none");
  }
  input.covariance_scale = declare<double>(
    node, prefix + "covariance_scale", 1.0,
    "Multiplies the message covariance (errors correlated over time)");
  if (!(input.covariance_scale > 0.0)) {
    throw std::invalid_argument("parameter '" + prefix + "covariance_scale' must be positive");
  }
  input.stddev_override = declareVector6(
    node, prefix + "stddev_override", Vector6d::Zero(),
    "Per component, > 0 replaces the std dev of the message, 0 keeps it [m, rad]");
  if ((input.stddev_override.array() < 0.0).any()) {
    throw std::invalid_argument("parameter '" + prefix + "stddev_override' must not be negative");
  }
  input.observation.outlier_distance = declare<double>(
    node, prefix + "outlier_distance", 0.0,
    "Farther inputs count as outliers: the likelihood stops decreasing [std dev] (0: Gaussian)");
  if (!(input.observation.outlier_distance >= 0.0)) {
    throw std::invalid_argument("parameter '" + prefix + "outlier_distance' must not be negative");
  }

  input.sensor = LocalizerParams{}.pose_sensor;
  input.sensor.name = name;
  auto & reset = input.sensor.sensor_reset;
  reset.update_num = declareCount(
    node, prefix + "reset.update_num", 0,
    "Draw the particles from the input after this many inconsistent ones in a row (0: never)");
  const double reset_distance = declare<double>(
    node, prefix + "reset.mahalanobis_distance", 5.0,
    "An input this far from every particle is inconsistent [std dev]");
  if (!(reset_distance > 0.0)) {
    throw std::invalid_argument(
      "parameter '" + prefix + "reset.mahalanobis_distance' must be positive");
  }
  const double outlier_distance = input.observation.outlier_distance;
  if (reset.update_num > 0 && outlier_distance > 0.0 && !(reset_distance < outlier_distance)) {
    // beyond the outlier distance every particle has the same likelihood: nothing to detect
    throw std::invalid_argument(
      "parameter '" + prefix + "reset.mahalanobis_distance' must be below its outlier_distance");
  }
  // the per-observation likelihood of PoseMeasurementModel (Gaussian, the floor negligible below
  // the outlier distance)
  reset.likelihood_threshold = std::exp(-0.5 * reset_distance * reset_distance);
  return input;
}

NodeParams declareNodeParams(rclcpp::Node & node, size_t thread_num)
{
  NodeParams p;
  p.global_frame_id =
    declare<std::string>(node, "global_frame_id", "map", "Frame of the map and the estimated pose");
  p.odom_frame_id = declare<std::string>(node, "odom_frame_id", "odom", "Odometry frame");
  p.base_frame_id = declare<std::string>(node, "base_frame_id", "base_link", "Vehicle frame");
  p.map_pcd_file = declare<std::string>(
    node, "map_pcd_file", "", "PCD map loaded at startup (empty: subscribe to the map topic)");
  p.map_tiles.directory = declare<std::string>(
    node, "map_tiles.directory", "",
    "Directory of PCD map tiles loaded around the estimate (empty: map_pcd_file or the topic)");
  p.map_tiles.metadata = declare<std::string>(
    node, "map_tiles.metadata", "",
    "File of the tile bounds ('<file>: [min x, min y]', x_resolution, y_resolution); empty: "
    "read every tile once at startup");
  p.map_tiles.load_radius = declare<double>(
    node, "map_tiles.load_radius", 150.0, "Tiles within this of the estimate are loaded [m]");
  p.map_tiles.update_distance = declare<double>(
    node, "map_tiles.update_distance", 50.0,
    "The tiles are reloaded once the estimate is this far from the last center [m]");
  if (!p.map_tiles.directory.empty() && !p.map_pcd_file.empty()) {
    throw std::invalid_argument("set either 'map_pcd_file' or 'map_tiles.directory', not both");
  }
  if (!(p.map_tiles.update_distance > 0.0 &&
        p.map_tiles.update_distance < p.map_tiles.load_radius)) {
    throw std::invalid_argument(
      "parameter 'map_tiles.update_distance' must be positive and below 'map_tiles.load_radius'");
  }
  p.transform_tolerance = declare<double>(
    node, "transform_tolerance", 0.1, "Future dating of the map->odom transform [s]");
  p.tf_timeout = declare<double>(node, "tf_timeout", 0.1, "Timeout of transform lookups [s]");
  p.max_stamp_lead = declare<double>(
    node, "max_stamp_lead", 1.0,
    "Inputs stamped more than this ahead of the node clock are dropped [s]");
  if (!(p.max_stamp_lead >= 0.0)) {
    throw std::invalid_argument("parameter 'max_stamp_lead' must not be negative");
  }
  p.time_jump_threshold = declare<double>(
    node, "time_jump_threshold", 5.0,
    "A scan this much older than the newest one restarts the filter at its estimate [s]");
  p.publish_tf = declare<bool>(node, "publish_tf", true, "Publish the map->odom transform");
  p.publish_on_twist = declare<bool>(
    node, "publish_on_twist", false,
    "Publish the pose at each twist, extrapolated from the newest measurement");
  p.publish_particles =
    declare<bool>(node, "publish_particles", true, "Publish the particles on ~/debug/particles");
  p.default_initial_pose_stddev = declareVector6(
    node, "default_initial_pose_stddev", (Vector6d() << 0.5, 0.5, 0.1, 0.02, 0.02, 0.2).finished(),
    "Std dev used when the initial pose has no covariance: x, y, z [m], roll, pitch, yaw [rad]");
  if (node.get_node_parameters_interface()->get_parameter_overrides().count("use_imu") > 0) {
    throw std::invalid_argument(
      "parameter 'use_imu' was replaced by 'velocity_source.angular' (use_imu: true -> imu)");
  }
  using VelocitySource = NodeParams::VelocitySource;
  const std::string linear = declare<std::string>(
    node, "velocity_source.linear", "odometry", "'odometry' or 'estimate' (constant velocity)");
  if (linear == "odometry") {
    p.velocity_source.linear = VelocitySource::Linear::kOdometry;
  } else if (linear == "estimate") {
    p.velocity_source.linear = VelocitySource::Linear::kEstimate;
  } else {
    throw std::invalid_argument(
      "parameter 'velocity_source.linear' must be 'odometry' or 'estimate': " + linear);
  }
  const std::string angular = declare<std::string>(
    node, "velocity_source.angular", "odometry",
    "'odometry', 'imu' or 'estimate' (constant velocity)");
  if (angular == "odometry") {
    p.velocity_source.angular = VelocitySource::Angular::kOdometry;
  } else if (angular == "imu") {
    p.velocity_source.angular = VelocitySource::Angular::kImu;
  } else if (angular == "estimate") {
    p.velocity_source.angular = VelocitySource::Angular::kEstimate;
  } else {
    throw std::invalid_argument(
      "parameter 'velocity_source.angular' must be 'odometry', 'imu' or 'estimate': " + angular);
  }
  p.velocity_source.window = declare<double>(
    node, "velocity_source.window", 0.3, "Velocities from the estimates of this long [s]");
  if (!(p.velocity_source.window > 0.0)) {
    throw std::invalid_argument("parameter 'velocity_source.window' must be positive");
  }
  p.diagnostics_period = declare<double>(
    node, "diagnostics.period", 1.0, "Period of the health status on /diagnostics [s] (0: none)");
  if (!(p.diagnostics_period >= 0.0)) {
    throw std::invalid_argument("parameter 'diagnostics.period' must not be negative");
  }
  p.diagnostics = declareDiagnosticsParams(node);
  p.scan_deskew.time_field = declare<std::string>(
    node, "scan_deskew.time_field", "",
    "Per-point time field of the scans for motion compensation (empty: disabled)");
  p.scan_deskew.time_scale =
    declare<double>(node, "scan_deskew.time_scale", 1e-9, "Seconds per unit of the time field");
  if (!(p.scan_deskew.time_scale > 0.0)) {
    throw std::invalid_argument("parameter 'scan_deskew.time_scale' must be positive");
  }
  p.scan_deskew.time_absolute = declare<bool>(
    node, "scan_deskew.time_absolute", false,
    "The time field holds absolute times, not times after the header stamp");

  p.point_cloud_likelihood = declarePointCloudLikelihoodParams(node, thread_num);

  const std::string method = declare<std::string>(
    node, "global_localization.method", "search",
    "'search' (the newest scan in the map, BranchAndBoundSearch) or 'uniform' (particles over "
    "the whole map)");
  if (method == "search") {
    p.global_localization.method = NodeParams::GlobalLocalization::Method::kSearch;
  } else if (method == "uniform") {
    p.global_localization.method = NodeParams::GlobalLocalization::Method::kUniform;
  } else {
    throw std::invalid_argument(
      "parameter 'global_localization.method' must be 'search' or 'uniform': " + method);
  }
  p.global_localization.search =
    declareGlobalSearchParams(node, "global_localization.search", thread_num);
  p.relocalization = declareRelocalizationParams(
    node, "relocalization", p.global_localization.search.candidate_stddev);
  p.global_localization.particle_num = declareCount(
    node, "global_localization.particle_num", 20000, "Particles drawn over the whole map");
  p.global_localization.sampler.cell_size = declare<double>(
    node, "global_localization.cell_size", 1.0, "Grid cell size to find the ground [m]");
  p.global_localization.sampler.base_height = declare<double>(
    node, "global_localization.base_height", 0.0, "Height of the base frame above the ground [m]");

  p.point_cloud_topics = declare<std::vector<std::string>>(
    node, "point_cloud_topics", {"~/input/points"},
    "LiDAR scans, each fused on its own (several LiDARs without merging their scans)");
  if (p.point_cloud_topics.empty()) {
    throw std::invalid_argument("parameter 'point_cloud_topics' must not be empty");
  }
  for (const std::string & topic : p.point_cloud_topics) {
    if (std::count(p.point_cloud_topics.begin(), p.point_cloud_topics.end(), topic) > 1) {
      throw std::invalid_argument("parameter 'point_cloud_topics' has '" + topic + "' twice");
    }
  }
  const auto pose_input_names = declare<std::vector<std::string>>(
    node, "pose_inputs.names", {}, "Absolute pose inputs, each configured as pose_inputs.<name>");
  for (const std::string & name : pose_input_names) {
    if (std::count(pose_input_names.begin(), pose_input_names.end(), name) > 1) {
      throw std::invalid_argument("parameter 'pose_inputs.names' has '" + name + "' twice");
    }
    p.pose_inputs.push_back(declarePoseInput(node, name));
  }
  return p;
}

}  // namespace

size_t declareCount(
  rclcpp::Node & node, const std::string & name, size_t default_value,
  const std::string & description)
{
  const auto value = declare<int64_t>(node, name, static_cast<int64_t>(default_value), description);
  if (value < 0) {
    throw std::invalid_argument("parameter '" + name + "' must not be negative");
  }
  return static_cast<size_t>(value);
}

Vector6d declareVector6(
  rclcpp::Node & node, const std::string & name, const Vector6d & default_value,
  const std::string & description)
{
  const auto value = declare<std::vector<double>>(
    node, name, std::vector<double>(default_value.data(), default_value.data() + 6), description);
  if (value.size() != 6) {
    throw std::invalid_argument("parameter '" + name + "' must have 6 elements");
  }
  return Eigen::Map<const Vector6d>(value.data());
}

size_t declareThreadNum(rclcpp::Node & node)
{
  // One knob for every parallel step of the filter.
  return declareCount(
    node, "thread_num", LikelihoodField::Params{}.thread_num,
    "CPU threads of the filter (0: all hardware threads, often slower)");
}

GlobalSearchParams declareGlobalSearchParams(
  rclcpp::Node & node, const std::string & prefix, size_t thread_num)
{
  GlobalSearchParams p;
  const BranchAndBoundSearch::Params defaults;
  p.map.resolution =
    declare<double>(node, prefix + ".resolution", 1.0, "Voxel size of the finest search level [m]");
  p.map.level_num =
    declareCount(node, prefix + ".level_num", 6, "Search levels, each voxel twice as large");
  p.search.yaw_step = declare<double>(
    node, prefix + ".yaw_step", defaults.yaw_step,
    "Yaw step [rad] (0: the farthest scan point moves by one voxel)");
  p.search.max_range = declare<double>(
    node, prefix + ".max_range", 80.0,
    "Scan points farther are not searched [m] (0: all): roll and pitch errors move them most");
  p.search.max_point_num = declareCount(
    node, prefix + ".max_point_num", defaults.max_point_num, "Scan points searched at most");
  p.search.min_score = declare<double>(
    node, prefix + ".min_score", defaults.min_score,
    "Candidates have at least this fraction of the scan points in map voxels");
  p.search.max_candidate_num = declareCount(
    node, prefix + ".max_candidate_num", defaults.max_candidate_num,
    "Distinct candidates, a particle cluster each");
  p.search.min_candidate_distance = declare<double>(
    node, prefix + ".min_candidate_distance", defaults.min_candidate_distance,
    "Candidates are distinct this far apart [m] ...");
  p.search.min_candidate_yaw = declare<double>(
    node, prefix + ".min_candidate_yaw", defaults.min_candidate_yaw,
    "... or turned this much [rad]");
  p.search.timeout = declare<double>(
    node, prefix + ".timeout", defaults.timeout,
    "The candidates found so far after this long [s] (< 10 s: the twists are kept that long)");
  p.search.thread_num = thread_num;
  p.particle_num =
    declareCount(node, prefix + ".particle_num", 2000, "Particles around the candidates");
  p.candidate_stddev = declareVector6(
    node, prefix + ".candidate_stddev", (Vector6d() << 0.5, 0.5, 0.3, 0.03, 0.03, 0.05).finished(),
    "Particles around each candidate: x, y, z [m], roll, pitch, yaw [rad]");
  if (
    !(p.map.resolution > 0.0) || p.map.level_num == 0 || p.particle_num == 0 ||
    p.search.max_candidate_num == 0 || p.search.max_point_num == 0 ||
    !(p.search.timeout > 0.0 && p.search.timeout < 10.0)) {
    throw std::invalid_argument(
      "parameters '" + prefix +
      ".*': resolution, level_num, particle_num, max_candidate_num and max_point_num must be "
      "positive, timeout within (0, 10) s");
  }
  return p;
}

NodeParams::Relocalization declareRelocalizationParams(
  rclcpp::Node & node, const std::string & prefix, const Vector6d & candidate_stddev)
{
  NodeParams::Relocalization p;
  SearchRelocalization::Params & r = p.params;
  p.enabled = declare<bool>(
    node, prefix + ".enabled", true,
    "Search a poorly fitting scan around the estimate and restart at a clearly better pose");
  r.suspect_inlier_ratio = declare<double>(
    node, prefix + ".suspect_inlier_ratio", r.suspect_inlier_ratio,
    "A scan is suspect if fewer of its points are near the map at the estimate");
  r.poor_scan_num =
    declareCount(node, prefix + ".poor_scan_num", r.poor_scan_num, "Suspect scans in a row");
  r.search_interval = declare<double>(
    node, prefix + ".search_interval", r.search_interval, "Between searches at least [s]");
  r.min_score_gain = declare<double>(
    node, prefix + ".min_score_gain", r.min_score_gain,
    "A candidate restarts the particles if it scores this much more than the estimate");
  r.radius = declare<double>(
    node, prefix + ".radius", r.radius, "Searched around the estimate horizontally [m]");
  r.half_height =
    declare<double>(node, prefix + ".half_height", r.half_height, "... and vertically [m]");
  r.yaw_range =
    declare<double>(node, prefix + ".yaw_range", r.yaw_range, "... and in yaw [rad] (pi: all)");
  r.estimate_weight = declare<double>(
    node, prefix + ".estimate_weight", r.estimate_weight,
    "Fraction of the restarted particles around the estimate");
  r.candidate_stddev = candidate_stddev;
  try {
    SearchRelocalization::validate(r);
  } catch (const std::invalid_argument & e) {
    throw std::invalid_argument("parameters '" + prefix + ".*': " + e.what());
  }
  return p;
}

LocalizationDiagnostics::Params declareDiagnosticsParams(rclcpp::Node & node)
{
  LocalizationDiagnostics::Params p;
  p.min_inlier_ratio = declare<double>(
    node, "diagnostics.min_inlier_ratio", p.min_inlier_ratio,
    "ERROR when fewer of the points of poor_scan_num scans in a row are near the map");
  p.poor_scan_num =
    declareCount(node, "diagnostics.poor_scan_num", 5, "Poor scans in a row that make an ERROR");
  if (p.poor_scan_num == 0) {
    throw std::invalid_argument("parameter 'diagnostics.poor_scan_num' must be positive");
  }
  p.max_scan_age = declare<double>(
    node, "diagnostics.max_scan_age", 1.0,
    "WARN when no scan updated the filter for this long [s]");
  p.max_position_stddev = declare<double>(
    node, "diagnostics.max_position_stddev", 1.0,
    "WARN when the horizontal position std dev exceeds this [m]");
  p.min_scan_constraint_ratio = declare<double>(
    node, "diagnostics.min_scan_constraint_ratio", 0.01,
    "WARN when the scans constrain the least constrained direction of the position less than "
    "this fraction of the most constrained one, e.g. in a tunnel (0: not computed)");
  if (!(p.min_scan_constraint_ratio >= 0.0)) {
    throw std::invalid_argument(
      "parameter 'diagnostics.min_scan_constraint_ratio' must not be negative");
  }
  return p;
}

PointCloudLikelihoodParams declarePointCloudLikelihoodParams(rclcpp::Node & node, size_t thread_num)
{
  PointCloudLikelihoodParams likelihood;
  const PointCloudLikelihoodParams likelihood_defaults;
  likelihood.setThreadNum(thread_num);
  likelihood.type = toPointCloudLikelihoodType(declare<std::string>(
    node, "point_cloud_likelihood.type", "likelihood_field",
    "'likelihood_field' (distance to the nearest map point) or 'ndt' (voxel normal "
    "distributions, small map)"));

  auto & field = likelihood.likelihood_field;
  const auto & field_defaults = likelihood_defaults.likelihood_field;
  field.model.max_distance = declare<double>(
    node, "point_cloud_likelihood.likelihood_field.max_distance", field_defaults.model.max_distance,
    "Point-to-map distances are clipped here [m]");
  field.model.sigma = declare<double>(
    node, "point_cloud_likelihood.likelihood_field.sigma", field_defaults.model.sigma,
    "Std dev of the point-to-map distance [m]");
  field.map.type = toMapType(declare<std::string>(
    node, "point_cloud_likelihood.likelihood_field.map.type", "distance_field",
    "'distance_field' (fast) or 'kdtree' (exact, slow)"));
  field.map.device = toMapDevice(declare<std::string>(
    node, "point_cloud_likelihood.likelihood_field.map.device", "cpu",
    "'cpu' or 'cuda' (distance_field only, needs a CUDA build)"));
  field.map.resolution = declare<double>(
    node, "point_cloud_likelihood.likelihood_field.map.resolution", field_defaults.map.resolution,
    "Voxel size of the distance field [m]");

  auto & ndt = likelihood.ndt;
  const auto & ndt_likelihood_defaults = likelihood_defaults.ndt;
  ndt.map.resolution = declare<double>(
    node, "point_cloud_likelihood.ndt.resolution", ndt_likelihood_defaults.map.resolution,
    "Voxel size of the normal distributions [m]");
  ndt.map.min_resolution = declare<double>(
    node, "point_cloud_likelihood.ndt.min_resolution", ndt_likelihood_defaults.map.min_resolution,
    "Smallest voxel of the adaptive split, resolution / 2^n; 0: no split [m]");
  ndt.map.max_flatness = declare<double>(
    node, "point_cloud_likelihood.ndt.max_flatness", ndt_likelihood_defaults.map.max_flatness,
    "Voxels flatter than this (eigenvalue ratio, planar or linear) are not split");
  ndt.map.min_point_num = declareCount(
    node, "point_cloud_likelihood.ndt.min_point_num", ndt_likelihood_defaults.map.min_point_num,
    "Voxels with fewer map points are dropped");
  ndt.model.sigma = declare<double>(
    node, "point_cloud_likelihood.ndt.sigma", ndt_likelihood_defaults.model.sigma,
    "Measurement noise added to every distribution [m]");
  ndt.model.max_mahalanobis_distance = declare<double>(
    node, "point_cloud_likelihood.ndt.max_mahalanobis_distance",
    ndt_likelihood_defaults.model.max_mahalanobis_distance,
    "Per-point clipping of the Mahalanobis distance [std dev]");
  ndt.model.device = toMapDevice(declare<std::string>(
    node, "point_cloud_likelihood.ndt.device", "cpu",
    "'cpu' or 'cuda' (likelihood on the GPU, needs a CUDA build)"));

  validate(likelihood);  // fail at startup, not when the map arrives
  return likelihood;
}

LocalizerParams declareLocalizerParams(rclcpp::Node & node, size_t thread_num)
{
  const LocalizerParams defaults;
  LocalizerParams p;

  p.initial_particle_num = declareCount(
    node, "initial_particle_num", defaults.initial_particle_num,
    "Particles drawn at initialization");
  if (p.initial_particle_num == 0) {
    throw std::invalid_argument("parameter 'initial_particle_num' must be positive");
  }
  p.scan_sample_num = declareCount(
    node, "scan_sample_num", defaults.scan_sample_num, "Scan points used per update (0: all)");
  p.point_cloud_sensor.max_effective_observation_num = declareCount(
    node, "scan_max_effective_points", defaults.point_cloud_sensor.max_effective_observation_num,
    "A scan counts as at most this many independent points (tempering; 0: no limit)");
  auto & smc = p.point_cloud_sensor.tempered_smc;
  smc.enabled = declare<bool>(
    node, "scan_tempered_smc.enabled", smc.enabled,
    "Fuse scans by adaptive tempered SMC with MCMC moves (off: one importance update)");
  smc.max_stages = declareCount(
    node, "scan_tempered_smc.max_stages", smc.max_stages,
    "Most tempering stages per scan; the last one takes the rest of the likelihood");
  smc.mcmc_steps =
    declareCount(node, "scan_tempered_smc.mcmc_steps", smc.mcmc_steps, "MCMC steps per stage");
  {
    using Kernel = SensorParams::TemperedSmc::Kernel;
    const std::string kernel = declare<std::string>(
      node, "scan_tempered_smc.kernel", "random_walk", "MCMC move: random_walk or gauss_newton");
    if (kernel == "random_walk") {
      smc.kernel = Kernel::kRandomWalk;
    } else if (kernel == "gauss_newton") {
      smc.kernel = Kernel::kGaussNewton;
    } else {
      throw std::invalid_argument("parameter 'scan_tempered_smc.kernel' is unknown: " + kernel);
    }
  }
  smc.cess_ratio = declare<double>(
    node, "scan_tempered_smc.cess_ratio", smc.cess_ratio,
    "Conditional ESS / N kept by a tempering stage: lower takes fewer, larger stages");
  if (!(smc.cess_ratio > 0.0 && smc.cess_ratio < 1.0)) {
    throw std::invalid_argument("parameter 'scan_tempered_smc.cess_ratio' must be in (0, 1)");
  }
  smc.thread_num = thread_num;
  if (smc.enabled && smc.max_stages == 0) {
    throw std::invalid_argument("parameter 'scan_tempered_smc.max_stages' must be positive");
  }
  p.max_measurement_delay = declare<double>(
    node, "max_measurement_delay", defaults.max_measurement_delay,
    "Measurements and odometry up to this much older than the newest scan are fused at their "
    "own time by replaying the newer ones [s] (0: older inputs are dropped)");
  if (!(p.max_measurement_delay >= 0.0)) {
    throw std::invalid_argument("parameter 'max_measurement_delay' must not be negative");
  }
  const auto seed =
    declare<int64_t>(node, "random_seed", -1, "Seed of the random generator (-1: random)");
  p.random_seed = seed < 0 ? std::random_device()() : static_cast<uint64_t>(seed);

  auto & motion = p.motion_model;
  motion.type = toMotionModelType(declare<std::string>(
    node, "motion_model.type", "twist", "'twist' (generic 6-DoF) or 'vehicle' (car-like)"));
  auto & twist = motion.twist;
  const auto & twist_defaults = defaults.motion_model.twist;
  twist.thread_num = thread_num;
  twist.linear_noise_scale = declare<double>(
    node, "motion_model.twist.linear_noise_scale", twist_defaults.linear_noise_scale,
    "Linear velocity noise proportional to |v| [1/sqrt(s)]");
  twist.linear_noise_bias = declare<double>(
    node, "motion_model.twist.linear_noise_bias", twist_defaults.linear_noise_bias,
    "Constant linear velocity noise [m/s*sqrt(s)]");
  twist.angular_noise_scale = declare<double>(
    node, "motion_model.twist.angular_noise_scale", twist_defaults.angular_noise_scale,
    "Angular velocity noise proportional to |w| [1/sqrt(s)]");
  twist.angular_noise_bias = declare<double>(
    node, "motion_model.twist.angular_noise_bias", twist_defaults.angular_noise_bias,
    "Constant angular velocity noise [rad/s*sqrt(s)]");
  auto & vehicle = motion.vehicle;
  const auto & vehicle_defaults = defaults.motion_model.vehicle;
  vehicle.thread_num = thread_num;
  vehicle.speed_noise_scale = declare<double>(
    node, "motion_model.vehicle.speed_noise_scale", vehicle_defaults.speed_noise_scale,
    "Forward speed noise proportional to |v| [1/sqrt(s)]");
  vehicle.speed_noise_bias = declare<double>(
    node, "motion_model.vehicle.speed_noise_bias", vehicle_defaults.speed_noise_bias,
    "Constant forward speed noise while moving [m/s*sqrt(s)]");
  vehicle.yaw_rate_noise_scale = declare<double>(
    node, "motion_model.vehicle.yaw_rate_noise_scale", vehicle_defaults.yaw_rate_noise_scale,
    "Yaw rate noise proportional to |w| [1/sqrt(s)]");
  vehicle.yaw_rate_noise_bias = declare<double>(
    node, "motion_model.vehicle.yaw_rate_noise_bias", vehicle_defaults.yaw_rate_noise_bias,
    "Constant yaw rate noise while moving [rad/s*sqrt(s)]");
  vehicle.lateral_noise_scale = declare<double>(
    node, "motion_model.vehicle.lateral_noise_scale", vehicle_defaults.lateral_noise_scale,
    "Lateral slip velocity noise per |v| [1/sqrt(s)]");
  vehicle.vertical_noise_scale = declare<double>(
    node, "motion_model.vehicle.vertical_noise_scale", vehicle_defaults.vertical_noise_scale,
    "Vertical slip velocity noise per |v| (suspension, base frame misalignment) [1/sqrt(s)]");
  vehicle.attitude_noise_scale = declare<double>(
    node, "motion_model.vehicle.attitude_noise_scale", vehicle_defaults.attitude_noise_scale,
    "Roll / pitch rate noise per |v| (road grade and bank changes) [rad/m*sqrt(s)]");
  vehicle.min_noise_speed = declare<double>(
    node, "motion_model.vehicle.min_noise_speed", vehicle_defaults.min_noise_speed,
    "The noise is computed for at least this speed, so that the estimate refines while stopped "
    "[m/s]");

  auto & resampling = p.resampling;
  resampling.type = toResamplerType(
    declare<std::string>(node, "resampling.type", "systematic", "'systematic' or 'kld'"));
  resampling.ess_ratio_threshold = declare<double>(
    node, "resampling.ess_ratio_threshold", defaults.resampling.ess_ratio_threshold,
    "Resample when ESS / N is below this ratio");
  auto & kld = resampling.kld;
  kld.min_particle_num = declareCount(
    node, "resampling.kld.min_particle_num", defaults.resampling.kld.min_particle_num,
    "Minimum particle count");
  kld.max_particle_num = declareCount(
    node, "resampling.kld.max_particle_num", defaults.resampling.kld.max_particle_num,
    "Maximum particle count");
  kld.epsilon = declare<double>(
    node, "resampling.kld.epsilon", defaults.resampling.kld.epsilon, "Allowed KL divergence");
  kld.delta = declare<double>(
    node, "resampling.kld.delta", defaults.resampling.kld.delta,
    "Probability that the error exceeds epsilon");
  kld.bin_size_xyz = declare<double>(
    node, "resampling.kld.bin_size_xyz", defaults.resampling.kld.bin_size_xyz,
    "Histogram bin size in x, y, z [m]");
  kld.bin_size_yaw = declare<double>(
    node, "resampling.kld.bin_size_yaw", defaults.resampling.kld.bin_size_yaw,
    "Histogram bin size in yaw [rad]");

  auto & estimate = p.estimate;
  estimate.type = toEstimateType(declare<std::string>(
    node, "estimate.type", "best_cluster",
    "'best_cluster' (mean of the most likely cluster of particles) or 'mean' (of all particles)"));
  estimate.clustering.bin_size_xyz = declare<double>(
    node, "estimate.clustering.bin_size_xyz", defaults.estimate.clustering.bin_size_xyz,
    "Clustering grid in x, y, z [m]; particles in touching cells form a cluster");
  estimate.clustering.bin_size_yaw = declare<double>(
    node, "estimate.clustering.bin_size_yaw", defaults.estimate.clustering.bin_size_yaw,
    "Clustering grid in yaw [rad]");

  auto & filter = p.scan_filter;
  filter.min_range = declare<double>(node, "scan_filter.min_range", 1.0, "Minimum point range [m]");
  filter.max_range =
    declare<double>(node, "scan_filter.max_range", 100.0, "Maximum point range [m]");
  filter.min_z = declare<double>(
    node, "scan_filter.min_z", -100.0, "Minimum point height in the base frame [m]");
  filter.max_z =
    declare<double>(node, "scan_filter.max_z", 100.0, "Maximum point height in the base frame [m]");
  filter.voxel_size = declare<double>(
    node, "scan_filter.voxel_size", 0.5, "Downsampling voxel size [m] (0: disabled)");
  const Vector6d box = declareVector6(
    node, "scan_filter.exclude_box", Vector6d::Zero(),
    "Points inside are dropped (e.g. the vehicle body): min x, y, z, max x, y, z in the base "
    "frame [m] (all zero: none)");
  if (!box.isZero()) {
    if (!(box.head<3>().array() < box.tail<3>().array()).all()) {
      throw std::invalid_argument("parameter 'scan_filter.exclude_box' must have min < max");
    }
    filter.exclude_box = Eigen::AlignedBox3d(box.head<3>(), box.tail<3>());
  }

  auto & bias = p.angular_velocity_bias;
  bias.enabled = declare<bool>(
    node, "angular_velocity_bias.enabled", defaults.angular_velocity_bias.enabled,
    "Estimate the bias of the twist's angular velocity from the scan corrections");
  bias.time_constant = declare<double>(
    node, "angular_velocity_bias.time_constant", defaults.angular_velocity_bias.time_constant,
    "Time constant of the bias estimate [s]");
  {
    const Eigen::Vector3d & max_bias = defaults.angular_velocity_bias.max_bias;
    const auto value = declare<std::vector<double>>(
      node, "angular_velocity_bias.max_bias",
      std::vector<double>(max_bias.data(), max_bias.data() + 3),
      "Largest bias estimated about the body x, y, z axes [rad/s] (0: not estimated)");
    if (value.size() != 3) {
      throw std::invalid_argument(
        "parameter 'angular_velocity_bias.max_bias' must have 3 elements");
    }
    bias.max_bias = Eigen::Map<const Eigen::Vector3d>(value.data());
  }

  auto & expansion = p.expansion_reset;
  expansion.enabled = declare<bool>(
    node, "expansion_reset.enabled", defaults.expansion_reset.enabled,
    "Spread the particles when even the best one explains the scan poorly");
  // the scans are the only sensor of the node that drives recovery
  p.point_cloud_sensor.expansion_reset_threshold = declare<double>(
    node, "expansion_reset.likelihood_threshold",
    defaults.point_cloud_sensor.expansion_reset_threshold,
    "Per-point likelihood of the best particle below which the particles are spread");
  expansion.stddev = declareVector6(
    node, "expansion_reset.stddev", defaults.expansion_reset.stddev,
    "Spread: x, y, z [m], roll, pitch, yaw [rad]");

  auto & augmented = p.augmented_mcl;
  augmented.enabled = declare<bool>(
    node, "augmented_mcl.enabled", defaults.augmented_mcl.enabled,
    "Inject random particles on localization failure");
  augmented.alpha_slow = declare<double>(
    node, "augmented_mcl.alpha_slow", defaults.augmented_mcl.alpha_slow,
    "Decay rate of the long-term likelihood average");
  augmented.alpha_fast = declare<double>(
    node, "augmented_mcl.alpha_fast", defaults.augmented_mcl.alpha_fast,
    "Decay rate of the short-term likelihood average");
  augmented.injection_stddev = declareVector6(
    node, "augmented_mcl.injection_stddev", defaults.augmented_mcl.injection_stddev,
    "Perturbation std of injected particles: x, y, z [m], roll, pitch, yaw [rad]");

  return p;
}

Amcl3dParams declareParams(rclcpp::Node & node)
{
  const size_t thread_num = declareThreadNum(node);
  Amcl3dParams params{
    declareLocalizerParams(node, thread_num), declareNodeParams(node, thread_num)};
  // the diagnostics ask the localizer for the scan constraints
  params.localizer.scan_constraints.enabled =
    params.node.diagnostics_period > 0.0 && params.node.diagnostics.min_scan_constraint_ratio > 0.0;
  if (!(params.node.time_jump_threshold > params.localizer.max_measurement_delay)) {
    throw std::invalid_argument(
      "parameter 'time_jump_threshold' must be larger than 'max_measurement_delay'");
  }
  return params;
}

}  // namespace amcl_3d

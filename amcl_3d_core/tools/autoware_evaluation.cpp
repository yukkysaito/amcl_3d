// Evaluates the localizer on an Autoware rosbag against the bag's kinematic state.
//
//   autoware_evaluation <dataset_dir> <map_dir> [key=value ...]
//
// <dataset_dir> is extracted from the rosbag by extract_autoware_dataset.py; <map_dir> holds
// Autoware's divided point cloud map (pointcloud_map.pcd/*.pcd, 20 m tiles).
//
// Protocol (see docs/evaluation.md):
// - Every scan of the bag (by default /localization/util/downsample/pointcloud, the input of
//   Autoware's NDT; see scans=) is localized in time order with the real odometry.
// - The ground truth is /localization/kinematic_state (Autoware's EKF fusing NDT and odometry),
//   interpolated at the scan stamps; Autoware's NDT poses are reported against it as a reference.
// - Errors are in the vehicle frame (longitudinal, lateral, vertical; roll, pitch, yaw). Jitter is
//   the RMS of the change of the error from one scan to the next: the noise of the published pose
//   on top of its slowly varying bias. The ground truth lags roll and pitch vibrations: see
//   attitude_reference.py for those.
// - "at twists" is the output of the node's publish_on_twist: at each twist, the estimate of the
//   newest scan extrapolated with the twists since (Localizer::extrapolate).
// - The filter is initialized off the ground truth by `init_offset` (forward) and
//   `init_yaw_offset`, with a distribution of `init_stddev` / `init_yaw_stddev`.
//
// Options (defaults: the node configuration with the vehicle preset, amcl_3d/config/
// amcl_3d.param.yaml and vehicle.param.yaml):
// odometry=gyro_odometer|wheel_imu|wheel
// linear=odometry|estimate angular=odometry|estimate velocity_window=<s> (the twist from the
//   estimates, a constant velocity model: odometry=wheel_imu linear=estimate is an IMU alone,
//   linear=estimate angular=estimate no odometry at all)
// update=tsmc|importance kernel=rwm|gn cess=<r> max_stages=<n> mcmc_steps=<n>
// particles=<n> sample=<n> effective=<n> voxel=<m> sigma=<m> max_distance=<m> resolution=<m>
//   device=cpu|cuda (likelihood field or NDT)
// likelihood=field|ndt ndt_resolution=<m> ndt_min_resolution=<m> ndt_flatness= ndt_sigma=<m>
//   ndt_max_mahalanobis=
// motion=twist|vehicle
//   speed_noise_scale= speed_noise_bias= yaw_rate_noise_scale= yaw_rate_noise_bias=
//   lateral_noise_scale= vertical_noise_scale= attitude_noise_scale= (vehicle)
//   linear_noise_scale= linear_noise_bias= angular_noise_scale= angular_noise_bias= (twist)
// speed_scale=<factor> yaw_rate_bias=<rad/s> (corrupt the odometry)
// init_offset=<m> init_yaw_offset=<rad> init_stddev=<m> init_yaw_stddev=<rad>
// bias=0|1 bias_time_constant=<s> bias_roll_pitch=<rad/s> (angular velocity bias estimation;
//   max_bias about the body x and y axes, 0: yaw only)
// kidnap=<s> kidnap_offset=<m> kidnap_yaw=<rad> (re-initialize that far to the left and turned
//   by that angle at that time, tightly, to test the recovery; reports when the error falls below
//   0.3 m, and 1 degree with kidnap_yaw, again)
// gnss=<components> gnss_covariance_scale=<k> gnss_reset=<n> gnss_reset_distance=<std dev>
//   (fuse /sensing/gnss/pose_with_covariance, if extracted, by updateWithPose(): the components,
//   comma separated from x,y,z,roll,pitch,yaw, e.g. gnss=x,y; its covariance times k; sensor
//   resetting after n inconsistent fixes in a row, 0: never; like the node's pose_inputs)
// gnss_heading=<rad> gnss_heading_outlier=<std dev> (fuse the yaw of the same fixes as a second
//   sensor, with that std dev instead of the reported placeholder and that outlier distance, 0:
//   Gaussian; like a pose input of the yaw only)
// gap=<s> gap_duration=<s> (no scans for that long from that time: the filter only predicts, to
//   test dead reckoning and the recovery when the scans come back)
// scans=autoware|dense|raw deskew=0|1 (dense: the concatenated clouds, scans_dense/ of
//   autoware_dense_scans.py, for bags without Autoware's localization scans; raw: the LiDAR sweeps
//   decoded from the packets, raw_lidar/, as fired, merged per Autoware scan stamp, the vehicle
//   body in the scan filter's exclude box; deskewed to the stamp with the point times, or taken as
//   seen at the stamp)
// expansion_reset=0|1 expansion_threshold=<likelihood>
// relocalize=0|1 (recovery by global search, SearchRelocalization with its defaults: searched
//   synchronously at the scan that triggered it, leveled with the estimate's roll and pitch)
// map_drop=<fraction> (map changes: in that fraction of 10 m cells, drop the map points more than
//   0.5 m above the cell's lowest, as if the structures there were built after the map)
// scan_clutter=<n> (n car-sized boxes of points in each scan, 5-30 m around, not in the map)
// constraints=0|1 (scan constraints for diagnostics, as the node computes them: in output=)
// threads=<n> seed=<n> start=<s> duration=<s> map_margin=<m>
// output=<trajectory.csv> (stamp, true and estimated poses, errors, update time, per-point
//   likelihood of the best particle, covariance: xx, xy, yy, zz, roll, pitch, yaw, and the
//   scan constraints: ratio and least constrained direction in the map frame, see
//   weakestPositionDirection(), and the inlier ratio of the scan at the estimate)
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "amcl_3d_core/global_search/gravity_attitude.hpp"
#include "amcl_3d_core/global_search/search_relocalization.hpp"
#include "amcl_3d_core/localizer.hpp"
#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/point_cloud_likelihood/point_cloud_likelihood_factory.hpp"
#include "amcl_3d_core/velocity_estimator.hpp"
#include "autoware_dataset.hpp"
#include "statistics.hpp"

using namespace amcl_3d;
using namespace autoware_dataset;
using evaluation::summarize;

namespace
{
constexpr double kWarmup = 5.0;  // [s] excluded from the statistics
// The vehicle body in the base frame (J6 gen2 vehicle_info, 0.2 m margin): the exclude box of the
// scan filter for raw scans.
const Eigen::AlignedBox3d kVehicleBody(
  Eigen::Vector3d(-1.73, -1.43, -1.0), Eigen::Vector3d(5.91, 1.40, 3.3));
constexpr int64_t kRawSweepLatencyNs = 200'000'000;

struct Config
{
  std::string odometry = "gyro_odometer";
  std::string update = "tsmc";
  std::string kernel = "rwm";
  double cess = 0.15;
  size_t max_stages = 8;
  size_t mcmc_steps = 1;
  size_t particles = 500;
  size_t sample = 200;
  size_t effective = 10;
  double voxel = 3.0;  // [m] scan filter
  double sigma = 0.2;
  double max_distance = 0.7;       // the vehicle preset
  std::string likelihood = "ndt";  // field|ndt, the vehicle preset's
  GaussianVoxelMap::Params ndt_map = [] {
    GaussianVoxelMap::Params p;
    p.resolution = 2.0;
    p.min_resolution = 1.0;
    return p;
  }();
  NdtLikelihood::Params ndt = [] {
    NdtLikelihood::Params p;
    p.sigma = 0.1;
    return p;
  }();
  double resolution = 0.2;
  std::string device = "cpu";
  std::string motion = "twist";
  VehicleMotionModel::Params vehicle;
  TwistMotionModel::Params twist;
  double speed_scale = 1.0;
  double yaw_rate_bias = 0.0;
  double init_offset = 0.5;
  double init_yaw_offset = 0.03;
  double init_stddev = 0.7;
  double init_yaw_stddev = 0.1;
  bool bias = true;
  std::string linear = "odometry";
  std::string angular = "odometry";
  double velocity_window = 0.3;
  double bias_time_constant = LocalizerParams::AngularVelocityBias{}.time_constant;
  double bias_roll_pitch = LocalizerParams::AngularVelocityBias{}.max_bias.x();
  double kidnap = -1.0;
  double kidnap_offset = 3.0;
  double kidnap_yaw = 0.0;
  double gap = -1.0;
  double gap_duration = 0.0;
  std::string gnss;  // components, empty: not used
  double gnss_covariance_scale = 1.0;
  size_t gnss_reset = 0;
  double gnss_reset_distance = 5.0;
  double gnss_heading = 0.0;  // yaw std dev [rad], 0: not used
  double gnss_heading_outlier = 0.0;
  std::string scans = "autoware";
  bool deskew = true;
  bool expansion_reset = false;
  bool relocalize = false;
  double expansion_threshold = SensorParams{}.expansion_reset_threshold;
  size_t threads = 4;
  uint64_t seed = 1;
  double start = 0.0;
  double duration = 0.0;  // 0: to the end
  double map_margin = 120.0;
  double map_drop = 0.0;
  size_t scan_clutter = 0;
  bool constraints = true;
  std::string output;

  Config()
  {
    // vehicle.param.yaml: the noise of a vehicle's wheel speed and gyro
    vehicle.speed_noise_scale = 0.005;
    vehicle.speed_noise_bias = 0.01;
    vehicle.yaw_rate_noise_scale = 0.005;
    vehicle.yaw_rate_noise_bias = 0.005;
    vehicle.lateral_noise_scale = 0.01;
    vehicle.vertical_noise_scale = 0.01;
    vehicle.attitude_noise_scale = 0.002;
    twist.linear_noise_scale = 0.01;
    twist.linear_noise_bias = 0.01;
    twist.angular_noise_scale = 0.01;
    twist.angular_noise_bias = 0.005;
  }
};

Config parseConfig(int argc, char ** argv)
{
  Config c;
  std::map<std::string, std::string> options;
  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto eq = arg.find('=');
    if (eq == std::string::npos) {
      throw std::invalid_argument("expected key=value: " + arg);
    }
    options[arg.substr(0, eq)] = arg.substr(eq + 1);
  }
  auto take = [&options](const std::string & key, auto & value) {
    if (const auto it = options.find(key); it != options.end()) {
      std::istringstream(it->second) >> value;
      options.erase(it);
    }
  };
  take("odometry", c.odometry);
  take("update", c.update);
  take("kernel", c.kernel);
  take("cess", c.cess);
  take("max_stages", c.max_stages);
  take("mcmc_steps", c.mcmc_steps);
  take("particles", c.particles);
  take("sample", c.sample);
  take("effective", c.effective);
  take("voxel", c.voxel);
  take("sigma", c.sigma);
  take("max_distance", c.max_distance);
  take("likelihood", c.likelihood);
  take("ndt_resolution", c.ndt_map.resolution);
  take("ndt_min_resolution", c.ndt_map.min_resolution);
  take("ndt_flatness", c.ndt_map.max_flatness);
  take("ndt_sigma", c.ndt.sigma);
  take("ndt_max_mahalanobis", c.ndt.max_mahalanobis_distance);
  take("resolution", c.resolution);
  take("device", c.device);
  take("motion", c.motion);
  take("speed_noise_scale", c.vehicle.speed_noise_scale);
  take("speed_noise_bias", c.vehicle.speed_noise_bias);
  take("yaw_rate_noise_scale", c.vehicle.yaw_rate_noise_scale);
  take("yaw_rate_noise_bias", c.vehicle.yaw_rate_noise_bias);
  take("lateral_noise_scale", c.vehicle.lateral_noise_scale);
  take("vertical_noise_scale", c.vehicle.vertical_noise_scale);
  take("attitude_noise_scale", c.vehicle.attitude_noise_scale);
  take("linear_noise_scale", c.twist.linear_noise_scale);
  take("linear_noise_bias", c.twist.linear_noise_bias);
  take("angular_noise_scale", c.twist.angular_noise_scale);
  take("angular_noise_bias", c.twist.angular_noise_bias);
  take("speed_scale", c.speed_scale);
  take("yaw_rate_bias", c.yaw_rate_bias);
  take("init_offset", c.init_offset);
  take("init_yaw_offset", c.init_yaw_offset);
  take("init_stddev", c.init_stddev);
  take("init_yaw_stddev", c.init_yaw_stddev);
  take("bias", c.bias);
  take("linear", c.linear);
  take("angular", c.angular);
  take("velocity_window", c.velocity_window);
  take("bias_time_constant", c.bias_time_constant);
  take("bias_roll_pitch", c.bias_roll_pitch);
  take("kidnap", c.kidnap);
  take("kidnap_offset", c.kidnap_offset);
  take("kidnap_yaw", c.kidnap_yaw);
  take("gap", c.gap);
  take("gap_duration", c.gap_duration);
  take("gnss", c.gnss);
  take("gnss_covariance_scale", c.gnss_covariance_scale);
  take("gnss_reset", c.gnss_reset);
  take("gnss_reset_distance", c.gnss_reset_distance);
  take("gnss_heading", c.gnss_heading);
  take("gnss_heading_outlier", c.gnss_heading_outlier);
  take("scans", c.scans);
  take("deskew", c.deskew);
  take("expansion_reset", c.expansion_reset);
  take("expansion_threshold", c.expansion_threshold);
  take("relocalize", c.relocalize);
  take("threads", c.threads);
  take("seed", c.seed);
  take("start", c.start);
  take("duration", c.duration);
  take("map_margin", c.map_margin);
  take("map_drop", c.map_drop);
  take("scan_clutter", c.scan_clutter);
  take("constraints", c.constraints);
  take("output", c.output);
  for (const std::string * source : {&c.linear, &c.angular}) {
    if (*source != "odometry" && *source != "estimate") {
      throw std::invalid_argument("linear and angular must be odometry or estimate: " + *source);
    }
  }
  if (!options.empty()) {
    throw std::invalid_argument("unknown option: " + options.begin()->first);
  }
  if (c.update != "tsmc" && c.update != "importance") {
    throw std::invalid_argument("update must be tsmc or importance: " + c.update);
  }
  if (c.kernel != "rwm" && c.kernel != "gn") {
    throw std::invalid_argument("kernel must be rwm or gn: " + c.kernel);
  }
  return c;
}

/// "x,y,yaw" -> the PoseComponents x, y and yaw.
PoseComponents toPoseComponents(const std::string & names)
{
  static const std::array<std::string, 6> kNames{"x", "y", "z", "roll", "pitch", "yaw"};
  PoseComponents components{};
  std::stringstream stream(names);
  std::string name;
  while (std::getline(stream, name, ',')) {
    const auto it = std::find(kNames.begin(), kNames.end(), name);
    if (it == kNames.end()) {
      throw std::invalid_argument("unknown pose component: " + name);
    }
    components[static_cast<size_t>(it - kNames.begin())] = true;
  }
  return components;
}

LocalizerParams localizerParams(const Config & config)
{
  LocalizerParams params;
  params.random_seed = config.seed;
  params.initial_particle_num = config.particles;
  params.scan_sample_num = config.sample;
  params.scan_filter.min_range = 1.0;
  params.scan_filter.max_range = 100.0;
  params.scan_filter.voxel_size = config.voxel;
  params.scan_constraints.enabled = config.constraints;
  if (config.scans == "raw") {
    params.scan_filter.exclude_box = kVehicleBody;
  }
  params.point_cloud_sensor.max_effective_observation_num = config.effective;
  if (config.update == "tsmc") {
    auto & smc = params.point_cloud_sensor.tempered_smc;
    smc.enabled = true;
    smc.cess_ratio = config.cess;
    smc.max_stages = config.max_stages;
    smc.mcmc_steps = config.mcmc_steps;
    smc.kernel = config.kernel == "gn" ? SensorParams::TemperedSmc::Kernel::kGaussNewton
                                       : SensorParams::TemperedSmc::Kernel::kRandomWalk;
    smc.thread_num = config.threads;
  }
  params.angular_velocity_bias.enabled = config.bias;
  params.angular_velocity_bias.time_constant = config.bias_time_constant;
  params.angular_velocity_bias.max_bias.head<2>().setConstant(config.bias_roll_pitch);
  params.expansion_reset.enabled = config.expansion_reset;
  params.point_cloud_sensor.expansion_reset_threshold = config.expansion_threshold;
  params.pose_sensor.sensor_reset.update_num = config.gnss_reset;
  params.pose_sensor.sensor_reset.likelihood_threshold =
    std::exp(-0.5 * config.gnss_reset_distance * config.gnss_reset_distance);
  params.motion_model.type = toMotionModelType(config.motion);
  params.motion_model.vehicle = config.vehicle;
  params.motion_model.vehicle.thread_num = config.threads;
  params.motion_model.twist = config.twist;
  params.motion_model.twist.thread_num = config.threads;
  return params;
}

/// Error of `estimate` in the frame of `truth`: longitudinal, lateral, vertical [m], then the
/// rotation from `truth` to `estimate` in the frame of `truth` (roll, pitch, yaw for small angles)
/// [rad].
Vector6d errorOf(const Pose & estimate, const Pose & truth)
{
  Vector6d error;
  error.head<3>() = truth.orientation.conjugate() * (estimate.position - truth.position);
  error.tail<3>() = logMap(truth.orientation.conjugate() * estimate.orientation);
  return error;
}

void report(const char * name, const std::vector<Vector6d> & errors)
{
  constexpr double kDegrees = 180.0 / M_PI;
  std::vector<double> horizontal;
  std::vector<std::vector<double>> axis(6), jitter(6);
  for (size_t i = 0; i < errors.size(); ++i) {
    horizontal.push_back(errors[i].head<2>().norm());
    for (int k = 0; k < 6; ++k) {
      const double scale = k < 3 ? 1.0 : kDegrees;
      axis[k].push_back(scale * errors[i](k));
      if (i > 0) {
        jitter[k].push_back(scale * (errors[i](k) - errors[i - 1](k)));
      }
    }
  }
  auto rmse = [](const std::vector<double> & v) { return summarize(v).rmse; };
  const auto h = summarize(horizontal);
  std::printf(
    "  %-13s horizontal rmse %.3f p95 %.3f max %.3f | lon %.3f lat %.3f z %.3f [m] | roll %.3f "
    "pitch %.3f yaw %.3f [deg]\n",
    name, h.rmse, h.p95, h.max, rmse(axis[0]), rmse(axis[1]), rmse(axis[2]), rmse(axis[3]),
    rmse(axis[4]), rmse(axis[5]));
  std::printf(
    "  %-13s jitter lon %.4f lat %.4f z %.4f [m] | roll %.4f pitch %.4f yaw %.4f [deg]\n", "",
    rmse(jitter[0]), rmse(jitter[1]), rmse(jitter[2]), rmse(jitter[3]), rmse(jitter[4]),
    rmse(jitter[5]));
}

/// Drops, in `fraction` of the 10 m cells, the points more than 0.5 m above the cell's lowest.
size_t dropMapStructures(PointCloud & map, double fraction, uint64_t seed)
{
  constexpr double kCell = 10.0;
  const auto key = [](const pcl::PointXYZ & p) {
    return (static_cast<int64_t>(std::floor(p.x / kCell)) << 32) ^
           (static_cast<int64_t>(std::floor(p.y / kCell)) & 0xffffffff);
  };
  std::unordered_map<int64_t, float> lowest;
  for (const auto & p : map) {
    const auto [it, inserted] = lowest.emplace(key(p), p.z);
    if (!inserted) {
      it->second = std::min(it->second, p.z);
    }
  }
  std::unordered_map<int64_t, bool> dropped;
  for (const auto & cell : lowest) {
    std::mt19937_64 rng(seed ^ static_cast<uint64_t>(cell.first));  // per cell: order-independent
    dropped[cell.first] = std::bernoulli_distribution(fraction)(rng);
  }
  PointCloud kept;
  for (const auto & p : map) {
    if (!(dropped[key(p)] && p.z > lowest[key(p)] + 0.5f)) {
      kept.push_back(p);
    }
  }
  const size_t removed = map.size() - kept.size();
  map.swap(kept);
  return removed;
}

/// Adds `num` car-sized boxes (4.5 x 1.8 x 1.5 m surfaces, 0.1 m spacing) 5-30 m around, in the base
/// frame (on the ground).
void addClutter(RawScan & scan, size_t num, std::mt19937_64 & rng)
{
  std::uniform_real_distribution<double> distance(5.0, 30.0), angle(-M_PI, M_PI);
  const bool timed = !scan.times.empty();
  for (size_t k = 0; k < num; ++k) {
    const double r = distance(rng), a = angle(rng), heading = angle(rng);
    const Eigen::Vector2d center(r * std::cos(a), r * std::sin(a));
    const Eigen::Rotation2Dd rotation(heading);
    for (double z = 0.2; z <= 1.7; z += 0.1) {
      for (double u = -2.25; u <= 2.25; u += 0.1) {
        for (const double v : {-0.9, 0.9}) {
          for (const Eigen::Vector2d & q :
               {Eigen::Vector2d(u, v), Eigen::Vector2d(v * 2.5, u * 0.4)}) {
            const Eigen::Vector2d p = center + rotation * q;
            scan.points.push_back(pcl::PointXYZ(
              static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(z)));
            if (timed) {
              scan.times.push_back(0.0f);
            }
          }
        }
      }
    }
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: autoware_evaluation <dataset_dir> <map_dir> [key=value ...]\n";
    return 1;
  }
  const Config config = parseConfig(argc, argv);
  const bool raw_scans = config.scans == "raw";
  if (config.scans != "autoware" && config.scans != "dense" && !raw_scans) {
    throw std::invalid_argument("scans must be autoware, dense or raw: " + config.scans);
  }
  Dataset dataset =
    load(argv[1], toOdometry(config.odometry), config.scans == "dense" ? "scans_dense" : "scans");
  const PoseComponents gnss_components = toPoseComponents(config.gnss);
  if (raw_scans && dataset.raw_sweeps.empty()) {
    throw std::runtime_error("no decoded LiDAR sweeps (raw_lidar/) in " + dataset.directory);
  }
  const bool use_gnss = !config.gnss.empty() || config.gnss_heading > 0.0;
  if (use_gnss && dataset.gnss.empty()) {
    throw std::runtime_error("no GNSS (gnss_*.csv) in " + dataset.directory);
  }
  const bool linear_from_estimate = config.linear == "estimate";
  const bool angular_from_estimate = config.angular == "estimate";
  if (linear_from_estimate && angular_from_estimate) {
    dataset.twists.clear();  // the estimates' twist is added at each scan
  }
  for (auto & [stamp, twist] : dataset.twists) {
    twist.linear *= config.speed_scale;
    twist.angular.z() += config.yaw_rate_bias;
  }

  // scans of the evaluated interval
  const int64_t first = dataset.scan_stamps.front() + static_cast<int64_t>(config.start * 1e9);
  const int64_t last = config.duration > 0.0 ? first + static_cast<int64_t>(config.duration * 1e9)
                                             : dataset.scan_stamps.back();
  std::vector<int64_t> stamps;
  for (const int64_t stamp : dataset.scan_stamps) {
    if (stamp >= first && stamp <= last && dataset.ground_truth.covers(stamp)) {
      stamps.push_back(stamp);
    }
  }
  if (stamps.size() < 2) {
    throw std::runtime_error("no scans with ground truth in the interval");
  }

  // ---- map tiles along the path ----
  const auto map_start = std::chrono::steady_clock::now();
  std::vector<Eigen::Vector2d> path;
  for (const auto & [stamp, pose] : dataset.ground_truth.poses()) {
    if (
      stamp >= stamps.front() && stamp <= stamps.back() &&
      (path.empty() || (pose.position.head<2>() - path.back()).norm() > 5.0)) {
      path.push_back(pose.position.head<2>());
    }
  }
  size_t tile_num = 0;
  const PointCloud::Ptr map = loadMap(argv[2], dataset.origin, path, config.map_margin, &tile_num);
  size_t dropped_map_points = 0;
  if (config.map_drop > 0.0) {
    dropped_map_points = dropMapStructures(*map, config.map_drop, config.seed);
  }
  std::mt19937_64 clutter_rng(config.seed);

  Localizer localizer(localizerParams(config));
  SensorParams heading_sensor_params = localizerParams(config).pose_sensor;
  heading_sensor_params.name = "gnss_heading";
  heading_sensor_params.sensor_reset = {};
  const SensorId heading_sensor = localizer.addSensor(heading_sensor_params);
  PoseObservationParams heading_params;
  heading_params.observed = toPoseComponents("yaw");
  heading_params.outlier_distance = config.gnss_heading_outlier;
  PointCloudLikelihoodParams likelihood_params;
  likelihood_params.setThreadNum(config.threads);
  likelihood_params.likelihood_field.map.resolution = config.resolution;
  likelihood_params.likelihood_field.map.device = toMapDevice(config.device);
  likelihood_params.likelihood_field.model.sigma = config.sigma;
  likelihood_params.likelihood_field.model.max_distance = config.max_distance;
  if (config.likelihood == "ndt") {
    likelihood_params.type = PointCloudLikelihoodParams::Type::kNdt;
    likelihood_params.ndt.map = config.ndt_map;
    likelihood_params.ndt.model = config.ndt;
    likelihood_params.ndt.model.thread_num = config.threads;
    likelihood_params.ndt.model.device = toMapDevice(config.device);
  }
  const auto likelihood = createPointCloudLikelihood(map, likelihood_params);
  localizer.setPointCloudLikelihood(likelihood);
  std::unique_ptr<BranchAndBoundSearch> search;
  SearchRelocalization relocalization(SearchRelocalization::Params{});
  if (config.relocalize) {
    BranchAndBoundSearch::Params search_params;
    search_params.max_range = 80.0;  // global_localization.search.max_range of the node
    search_params.thread_num = config.threads;
    search = std::make_unique<BranchAndBoundSearch>(
      std::make_shared<MultiResolutionVoxelMap>(*map, MultiResolutionVoxelMap::Params{}),
      search_params);
  }
  size_t relocalization_num = 0, search_num = 0;
  const double map_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - map_start).count();

  PoseWithCovariance initial;
  initial.pose = dataset.ground_truth.at(stamps.front());
  initial.pose.position += initial.pose.orientation * Eigen::Vector3d(config.init_offset, 0, 0);
  initial.pose.orientation =
    expMap(Eigen::Vector3d(0, 0, config.init_yaw_offset)) * initial.pose.orientation;
  const double xy_variance = config.init_stddev * config.init_stddev;
  initial.covariance.diagonal() << xy_variance, xy_variance, 0.05, 0.001, 0.001,
    config.init_yaw_stddev * config.init_yaw_stddev;
  localizer.initialize(initial, Time{stamps.front()});

  // ---- localize every scan ----
  std::ofstream csv;
  if (!config.output.empty()) {
    csv.open(config.output);
    csv << "stamp,gt_x,gt_y,gt_z,gt_qx,gt_qy,gt_qz,gt_qw,est_x,est_y,est_z,est_qx,est_qy,est_qz,"
           "est_qw,lon,lat,z,roll,pitch,yaw,ms,likelihood,cxx,cxy,cyy,czz,crr,cpp,cyaw,"
           "constraint_ratio,weak_x,weak_y,weak_z,inlier_ratio\n";
    csv.precision(10);
  }
  std::vector<Vector6d> errors, ndt_errors, twist_errors;
  std::vector<double> update_ms;
  auto twist = std::lower_bound(
    dataset.twists.begin(), dataset.twists.end(), stamps.front() - 1'000'000'000,
    [](const auto & entry, int64_t stamp) { return entry.first < stamp; });
  const int64_t kidnap_stamp =
    config.kidnap >= 0.0 ? stamps.front() + static_cast<int64_t>(config.kidnap * 1e9) : -1;
  bool kidnapped = false;
  double recovery_seconds = -1.0;  // after the kidnapping, until the error is below 0.3 m
  size_t expansion_reset_num = 0;
  double gap_max_error = 0.0, gap_end_error = -1.0;  // horizontal [m]
  auto gnss = std::upper_bound(
    dataset.gnss.begin(), dataset.gnss.end(), stamps.front(),
    [](int64_t stamp, const auto & entry) { return stamp < entry.first; });
  size_t gnss_num = 0, gnss_heading_num = 0;
  VelocityEstimator velocity_estimator(config.velocity_window);
  const auto run_start = std::chrono::steady_clock::now();
  for (size_t k = 1; k < stamps.size(); ++k) {
    const int64_t stamp = stamps[k];
    // a raw scan arrives after its sweep: the odometry of the sweep is there by then
    const int64_t twist_lookahead = raw_scans ? kRawSweepLatencyNs : 0;
    for (; twist != dataset.twists.end() && twist->first <= stamp + twist_lookahead; ++twist) {
      Twist measured = twist->second;
      const Twist estimated = velocity_estimator.twist();
      if (linear_from_estimate) {
        measured.linear = estimated.linear;
      }
      if (angular_from_estimate) {
        measured.angular = estimated.angular;
      }
      localizer.addTwist(measured, Time{twist->first});
      if (
        static_cast<double>(twist->first - stamps.front()) * 1e-9 >= kWarmup &&
        dataset.ground_truth.covers(twist->first)) {
        twist_errors.push_back(errorOf(
          localizer.extrapolate(Time{twist->first}).pose, dataset.ground_truth.at(twist->first)));
      }
    }
    if (kidnap_stamp >= 0 && !kidnapped && stamp >= kidnap_stamp) {
      // a localization failure: confident, but off to the left
      PoseWithCovariance wrong = localizer.estimate();
      wrong.pose.position += wrong.pose.orientation * Eigen::Vector3d(0, config.kidnap_offset, 0);
      wrong.pose.orientation =
        Eigen::Quaterniond(Eigen::AngleAxisd(config.kidnap_yaw, Eigen::Vector3d::UnitZ())) *
        wrong.pose.orientation;
      wrong.covariance.setZero();
      wrong.covariance.diagonal() << 0.01, 0.01, 0.01, 1e-4, 1e-4, 1e-4;
      expansion_reset_num += localizer.expansionResetCount();
      localizer.initialize(wrong, localizer.stamp());
      kidnapped = true;
    }
    for (; use_gnss && gnss != dataset.gnss.end() && gnss->first <= stamp; ++gnss) {
      if (!config.gnss.empty()) {
        PoseWithCovariance fix = gnss->second;
        fix.covariance *= config.gnss_covariance_scale;
        if (
          localizer.updateWithPose(
            Localizer::kPoseSensor, fix, {gnss_components}, Time{gnss->first}) ==
          LocalizerStatus::kOk) {
          ++gnss_num;
        }
      }
      if (config.gnss_heading > 0.0) {
        PoseWithCovariance heading = gnss->second;
        heading.covariance.setZero();
        heading.covariance(5, 5) = config.gnss_heading * config.gnss_heading;
        if (
          localizer.updateWithPose(heading_sensor, heading, heading_params, Time{gnss->first}) ==
          LocalizerStatus::kOk) {
          ++gnss_heading_num;
        }
      }
    }
    const double since_start = static_cast<double>(stamp - stamps.front()) * 1e-9;
    const bool in_gap = since_start >= config.gap && since_start < config.gap + config.gap_duration;
    // loaded before the clock starts: the update time excludes reading the files
    RawScan scan;
    if (!in_gap) {
      if (raw_scans) {
        scan = loadRawScan(dataset, stamp);
        if (!config.deskew) {
          scan.times.clear();
        }
      } else {
        scan.points = loadScan(dataset, stamp);
      }
      addClutter(scan, config.scan_clutter, clutter_rng);
    }
    const auto start = std::chrono::steady_clock::now();
    const LocalizerStatus status =
      in_gap ? localizer.predict(Time{stamp})
             : localizer.updateWithPointCloud(
                 Localizer::kPointCloudSensor, scan.points, Time{stamp}, scan.times);
    const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (status != LocalizerStatus::kOk) {
      std::cerr << "scan " << stamp << ": " << toString(status) << "\n";
      continue;
    }
    if (
      search && !in_gap &&
      relocalization.addScan(
        localizer.lastScanInlierRatio(Localizer::kPointCloudSensor), Time{stamp})) {
      const PoseWithCovariance lost = localizer.estimate();
      const double estimate_score = search->score(scan.points, lost.pose);
      const BranchAndBoundSearch::Result found = search->search(
        scan.points, attitudeOf(lost.pose.orientation), relocalization.region(lost.pose),
        relocalization.minCandidateScore(estimate_score));
      const std::vector<PoseCandidate> & better = found.candidates;
      std::fprintf(
        stderr,
        "t=%.1f search: %zu candidates (best %.2f, estimate %.2f) in %.2f s, error %.2f m%s\n",
        since_start, found.candidates.size(),
        found.candidates.empty() ? 0.0 : found.candidates.front().score, estimate_score,
        found.seconds, errorOf(lost.pose, dataset.ground_truth.at(stamp)).head<2>().norm(),
        better.empty() ? "" : ": restarted");
      ++search_num;
      if (!better.empty()) {
        const MixturePoseSampler sampler(relocalization.restartComponents(better, lost.pose, lost));
        expansion_reset_num += localizer.expansionResetCount();
        localizer.initialize(
          [&](RandomGenerator & rng) { return sampler.sample(rng); }, config.particles,
          Time{stamp});
        ++relocalization_num;
      }
    }
    const Pose estimate = localizer.estimate().pose;
    if (linear_from_estimate || angular_from_estimate) {
      velocity_estimator.add(Time{stamp}, estimate);
      if (linear_from_estimate && angular_from_estimate) {
        localizer.addTwist(velocity_estimator.twist(), Time{stamp});
      }
    }
    const Pose truth = dataset.ground_truth.at(stamp);
    const Vector6d error = errorOf(estimate, truth);
    if (in_gap) {
      gap_max_error = std::max(gap_max_error, error.head<2>().norm());
      gap_end_error = error.head<2>().norm();
    }
    const bool recovered = error.head<2>().norm() < 0.3 &&
                           (config.kidnap_yaw == 0.0 || std::abs(error(5)) < M_PI / 180.0);
    if (kidnapped && recovery_seconds < 0.0 && recovered) {
      recovery_seconds = static_cast<double>(stamp - kidnap_stamp) * 1e-9;
    }
    if (since_start >= kWarmup) {
      errors.push_back(error);
      if (!in_gap) {
        update_ms.push_back(ms);
      }
      if (dataset.ndt.covers(stamp)) {
        ndt_errors.push_back(errorOf(dataset.ndt.at(stamp), truth));
      }
    }
    if (csv) {
      csv << stamp;
      for (const Pose * pose : {&truth, &estimate}) {
        const Eigen::Quaterniond & q = pose->orientation;
        csv << ',' << pose->position.x() << ',' << pose->position.y() << ',' << pose->position.z()
            << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
      }
      for (int k = 0; k < 6; ++k) {
        csv << ',' << error(k);
      }
      csv << ',' << ms << ',' << localizer.lastLikelihood().max;
      const Matrix6d cov = localizer.estimate().covariance;
      csv << ',' << cov(0, 0) << ',' << cov(0, 1) << ',' << cov(1, 1) << ',' << cov(2, 2) << ','
          << cov(3, 3) << ',' << cov(4, 4) << ',' << cov(5, 5);
      const auto constraints = localizer.lastScanConstraints(Localizer::kPointCloudSensor);
      const WeakestDirection weak =
        constraints ? weakestPositionDirection(*constraints) : WeakestDirection{};
      const Eigen::Vector3d weak_direction = estimate.orientation * weak.direction;
      csv << ',' << (constraints ? weak.ratio : -1.0) << ',' << weak_direction.x() << ','
          << weak_direction.y() << ',' << weak_direction.z() << ','
          << localizer.lastScanInlierRatio(Localizer::kPointCloudSensor).value_or(-1.0) << '\n';
    }
  }
  const double run_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - run_start).count();

  // ---- report ----
  std::printf(
    "odometry=%s update=%s kernel=%s motion=%s particles=%zu sample=%zu effective=%zu "
    "seed=%lu scans=%s%s\n",
    config.odometry.c_str(), config.update.c_str(), config.kernel.c_str(), config.motion.c_str(),
    config.particles, config.sample, config.effective, static_cast<unsigned long>(config.seed),
    config.scans.c_str(), raw_scans ? (config.deskew ? " (deskewed)" : " (not deskewed)") : "");
  std::printf(
    "  map: %zu tiles, %zu points, %.1f s, %s\n", tile_num, map->size(), map_seconds,
    likelihood->description().c_str());
  if (config.map_drop > 0.0 || config.scan_clutter > 0) {
    std::printf(
      "  map changes: %zu points dropped (%.0f %% of the 10 m cells), %zu boxes in each scan\n",
      dropped_map_points, config.map_drop * 100.0, config.scan_clutter);
  }
  report("amcl_3d", errors);
  report("autoware ndt", ndt_errors);
  report("at twists", twist_errors);
  if (config.bias) {
    const Eigen::Vector3d & bias = localizer.angularVelocityBias();
    std::printf(
      "  angular velocity bias at the end [rad/s]: %.5f %.5f %.5f\n", bias.x(), bias.y(), bias.z());
  }
  expansion_reset_num += localizer.expansionResetCount();
  if (config.expansion_reset) {
    std::printf("  expansion resets: %zu\n", expansion_reset_num);
  }
  if (config.relocalize) {
    std::printf("  relocalizations: %zu of %zu searches\n", relocalization_num, search_num);
  }
  if (use_gnss) {
    std::printf(
      "  GNSS (%s): %zu fixes, %zu headings, %zu sensor resets\n", config.gnss.c_str(), gnss_num,
      gnss_heading_num, localizer.sensorResetCount());
  }
  if (gap_end_error >= 0.0) {
    std::printf(
      "  without scans for %.0f s from %.0f s: error at the end %.3f m, max %.3f m\n",
      config.gap_duration, config.gap, gap_end_error, gap_max_error);
  }
  if (kidnapped) {
    std::printf("  recovered from the kidnapping after %.1f s (-1: never)\n", recovery_seconds);
  }
  const auto time = summarize(update_ms);
  std::printf(
    "  update [ms] mean %.1f p95 %.1f max %.1f, %zu scans in %.1f s\n", time.mean, time.p95,
    time.max, stamps.size(), run_seconds);
  return 0;
}

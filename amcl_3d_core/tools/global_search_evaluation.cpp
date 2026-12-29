// Evaluates BranchAndBoundSearch (global localization) on an Autoware rosbag dataset.
//
//   global_search_evaluation <dataset_dir> <map_dir> [key=value ...]
//
// Every `step` seconds of the drive, one scan (scans=autoware: /localization/util/downsample/
// pointcloud; scans=dense: the concatenated clouds of autoware_dense_scans.py) is searched in the map tiles within `map_radius` of a guess: the ground truth (Autoware's
// kinematic state) moved by a horizontal Gaussian of `guess_stddev` per axis, as a GNSS fix
// would be. The region is `radius` around the guess horizontally, `half_height` vertically, every
// yaw. The scan is leveled with the ground truth's roll and pitch (attitude=truth), with the IMU's
// gravity over the 3 s before it (GravityAttitude) with the acceleration of the wheel speed and the
// gyro removed (attitude=imu) or not (attitude=imu_raw), or not at all (attitude=level).
//
// A candidate is correct within `max_distance` horizontally and `max_yaw` (the particle filter
// refines it). Reported: how often the best candidate is correct, how often any is, the rank of
// the correct one, the scores, and the time (map build and search).
//
// Options: step=<s> start=<s> duration=<s> radius=<m> half_height=<m> map_radius=<m>
// guess_stddev=<m> guess_z=<m> (vertical error of the guess, e.g. on another level)
// resolution=<m> levels=<n> min_score=<r> candidates=<n> max_points=<n> max_range=<m>
// yaw_step=<rad> timeout=<s> threads=<n> attitude=truth|imu|imu_raw|level max_distance=<m> max_yaw=<rad>
// seed=<n> verbose=0|1 scans=autoware|dense
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "amcl_3d_core/global_search/branch_and_bound_search.hpp"
#include "amcl_3d_core/global_search/gravity_attitude.hpp"
#include "amcl_3d_core/global_search/multi_resolution_voxel_map.hpp"
#include "autoware_dataset.hpp"
#include "statistics.hpp"

namespace
{
using amcl_3d::attitudeOf;
using amcl_3d::BranchAndBoundSearch;
using amcl_3d::MultiResolutionVoxelMap;
using amcl_3d::PointCloud;
using amcl_3d::Pose;
using amcl_3d::SearchRegion;
using evaluation::yawOf;

struct Config
{
  double step = 10.0;
  double start = 0.0;
  double duration = 0.0;
  double radius = 10.0;
  double half_height = 3.0;
  double map_radius = 150.0;
  double guess_stddev = 1.0;
  double guess_z = 0.0;  // [m] vertical error of the guess (e.g. on another level)
  double resolution = 1.0;
  int levels = 6;
  double min_score = 0.3;
  int candidates = 5;
  int max_points = 1000;
  double max_range = 0.0;
  double yaw_step = 0.015;
  double timeout = 5.0;
  int threads = 16;
  std::string attitude = "truth";
  double max_distance = 2.0;
  double max_yaw = 0.05;
  int seed = 0;
  int verbose = 0;
  std::string scans = "autoware";
};

Config parseConfig(int argc, char ** argv)
{
  std::map<std::string, std::string> options;
  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto eq = arg.find('=');
    if (eq == std::string::npos) {
      throw std::invalid_argument("expected key=value: " + arg);
    }
    options[arg.substr(0, eq)] = arg.substr(eq + 1);
  }
  Config c;
  const auto take = [&options](const std::string & key, auto & value) {
    const auto it = options.find(key);
    if (it == options.end()) {
      return;
    }
    if constexpr (std::is_same_v<std::decay_t<decltype(value)>, std::string>) {
      value = it->second;
    } else if constexpr (std::is_same_v<std::decay_t<decltype(value)>, int>) {
      value = std::stoi(it->second);
    } else {
      value = std::stod(it->second);
    }
    options.erase(it);
  };
  take("step", c.step);
  take("start", c.start);
  take("duration", c.duration);
  take("radius", c.radius);
  take("half_height", c.half_height);
  take("map_radius", c.map_radius);
  take("guess_stddev", c.guess_stddev);
  take("guess_z", c.guess_z);
  take("resolution", c.resolution);
  take("levels", c.levels);
  take("min_score", c.min_score);
  take("candidates", c.candidates);
  take("max_points", c.max_points);
  take("max_range", c.max_range);
  take("yaw_step", c.yaw_step);
  take("timeout", c.timeout);
  take("threads", c.threads);
  take("attitude", c.attitude);
  take("max_distance", c.max_distance);
  take("max_yaw", c.max_yaw);
  take("seed", c.seed);
  take("verbose", c.verbose);
  take("scans", c.scans);
  if (!options.empty()) {
    throw std::invalid_argument("unknown option: " + options.begin()->first);
  }
  if (
    c.attitude != "truth" && c.attitude != "imu" && c.attitude != "imu_raw" &&
    c.attitude != "level") {
    throw std::invalid_argument("attitude must be truth, imu, imu_raw or level");
  }
  if (c.scans != "autoware" && c.scans != "dense") {
    throw std::invalid_argument("scans must be autoware or dense: " + c.scans);
  }
  return c;
}

double percentile(std::vector<double> values, double p)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  return values[std::min(values.size() - 1, static_cast<size_t>(p * values.size()))];
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: global_search_evaluation <dataset_dir> <map_dir> [key=value ...]\n";
    return 1;
  }
  const Config config = parseConfig(argc, argv);
  const autoware_dataset::Dataset dataset = autoware_dataset::load(
    argv[1], autoware_dataset::Odometry::kGyroOdometer,
    config.scans == "dense" ? "scans_dense" : "scans");
  const int64_t first = dataset.scan_stamps.front() + static_cast<int64_t>(config.start * 1e9);
  const int64_t last = config.duration > 0.0 ? first + static_cast<int64_t>(config.duration * 1e9)
                                             : dataset.scan_stamps.back();

  MultiResolutionVoxelMap::Params map_params;
  map_params.resolution = config.resolution;
  map_params.level_num = static_cast<size_t>(config.levels);
  BranchAndBoundSearch::Params search_params;
  search_params.min_score = config.min_score;
  search_params.max_candidate_num = static_cast<size_t>(config.candidates);
  search_params.max_point_num = static_cast<size_t>(config.max_points);
  search_params.max_range = config.max_range;
  search_params.yaw_step = config.yaw_step;
  search_params.timeout = config.timeout;
  search_params.thread_num = static_cast<size_t>(config.threads);

  // IMU (angular velocity, specific force) and wheel speed for attitude=imu
  std::vector<autoware_dataset::Row> imu;
  std::vector<autoware_dataset::Row> velocity;
  if (config.attitude == "imu" || config.attitude == "imu_raw") {
    imu = autoware_dataset::loadRows(argv[1], "imu");
    velocity = autoware_dataset::loadRows(argv[1], "velocity");
  }
  const auto imuAttitude = [&](int64_t stamp) {
    amcl_3d::GravityAttitude gravity(1.0);
    const auto by_stamp = [](const autoware_dataset::Row & row, int64_t t) {
      return row.stamp < t;
    };
    auto v = velocity.begin();
    for (auto it = std::lower_bound(imu.begin(), imu.end(), stamp - 3'000'000'000LL, by_stamp);
         it != imu.end() && it->stamp <= stamp; ++it) {
      while (v + 1 < velocity.end() && (v + 1)->stamp <= it->stamp) {
        ++v;
      }
      amcl_3d::Twist twist;
      if (config.attitude == "imu" && v != velocity.end()) {
        twist.linear.x() = v->values[0];
        twist.angular = Eigen::Vector3d(it->values[0], it->values[1], it->values[2]);
      }
      gravity.add(
        Eigen::Vector3d(it->values[3], it->values[4], it->values[5]), twist,
        amcl_3d::Time{it->stamp});
    }
    return gravity.attitude().value_or(Eigen::Quaterniond::Identity());
  };
  std::vector<double> attitude_errors;

  std::mt19937 rng(static_cast<uint32_t>(config.seed));
  std::normal_distribution<double> noise(0.0, config.guess_stddev);
  std::vector<double> build_seconds, search_seconds, best_scores, true_scores;
  size_t trials = 0, best_correct = 0, any_correct = 0, none = 0, timeouts = 0;
  std::map<size_t, size_t> ranks;
  int64_t next = first;
  for (const int64_t stamp : dataset.scan_stamps) {
    if (stamp < next || stamp > last || !dataset.ground_truth.covers(stamp)) {
      continue;
    }
    next = stamp + static_cast<int64_t>(config.step * 1e9);
    const Pose truth = dataset.ground_truth.at(stamp);
    Eigen::Vector3d guess = truth.position;
    guess.x() += noise(rng);
    guess.y() += noise(rng);
    guess.z() += config.guess_z;

    auto t0 = std::chrono::steady_clock::now();
    const PointCloud::Ptr tiles =
      autoware_dataset::loadMap(argv[2], dataset.origin, {guess.head<2>()}, config.map_radius);
    if (tiles->empty()) {
      continue;
    }
    const auto t1 = std::chrono::steady_clock::now();
    const auto voxels = std::make_shared<MultiResolutionVoxelMap>(*tiles, map_params);
    const auto t2 = std::chrono::steady_clock::now();
    const BranchAndBoundSearch search(voxels, search_params);
    Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();
    if (config.attitude == "truth") {
      attitude = attitudeOf(truth.orientation);
    } else if (config.attitude != "level") {
      attitude = imuAttitude(stamp);
    }
    attitude_errors.push_back(attitude.angularDistance(attitudeOf(truth.orientation)));
    const auto result = search.search(
      autoware_dataset::loadScan(dataset, stamp), attitude,
      SearchRegion::around(guess, config.radius, config.half_height));
    ++trials;
    build_seconds.push_back(std::chrono::duration<double>(t2 - t1).count());
    search_seconds.push_back(result.seconds);
    timeouts += result.timed_out ? 1 : 0;

    std::optional<size_t> rank;
    for (size_t i = 0; i < result.candidates.size() && !rank; ++i) {
      const Pose & pose = result.candidates[i].pose;
      const double d = yawOf(pose.orientation) - yawOf(truth.orientation);
      if (
        (pose.position - truth.position).head<2>().norm() < config.max_distance &&
        std::abs(std::atan2(std::sin(d), std::cos(d))) < config.max_yaw) {
        rank = i;
      }
    }
    if (result.candidates.empty()) {
      ++none;
    } else {
      best_scores.push_back(result.candidates.front().score);
    }
    if (rank) {
      ++any_correct;
      best_correct += *rank == 0 ? 1 : 0;
      ++ranks[*rank];
      true_scores.push_back(result.candidates[*rank].score);
    }
    if (config.verbose || !rank || *rank > 0) {
      const double t = static_cast<double>(stamp - dataset.scan_stamps.front()) * 1e-9;
      std::printf(
        "t=%7.1f %s rank %s, %zu candidates, best %.2f%s, %zu points, %zu yaws, %zu nodes, "
        "%.2f s (+ map %.2f s load %.2f s)\n",
        t, rank ? "found" : "MISSED", rank ? std::to_string(*rank).c_str() : "-",
        result.candidates.size(), result.candidates.empty() ? 0.0 : result.candidates[0].score,
        result.timed_out ? " TIMEOUT" : "", result.point_num, result.yaw_num, result.node_num,
        result.seconds, std::chrono::duration<double>(t2 - t1).count(),
        std::chrono::duration<double>(t1 - t0).count());
      if (!rank && !result.candidates.empty()) {
        const Pose & best = result.candidates[0].pose;
        const double d = yawOf(best.orientation) - yawOf(truth.orientation);
        std::printf(
          "          best off by %.2f m, %.1f deg\n",
          (best.position - truth.position).head<2>().norm(),
          std::abs(std::atan2(std::sin(d), std::cos(d))) * 180.0 / M_PI);
      }
    }
  }
  if (trials == 0) {
    std::cerr << "no scan with ground truth in the interval\n";
    return 1;
  }
  const auto pct = [trials](size_t n) { return 100.0 * static_cast<double>(n) / trials; };
  std::printf(
    "\n%zu scans, region %.0f m (guess stddev %.1f m) x %.0f m, resolution %.2f m x %d levels, "
    "attitude %s\n",
    trials, config.radius, config.guess_stddev, 2.0 * config.half_height, config.resolution,
    config.levels, config.attitude.c_str());
  std::printf(
    "  best correct %.1f %%, any correct %.1f %%, no candidate %.1f %%, timeouts %zu\n",
    pct(best_correct), pct(any_correct), pct(none), timeouts);
  std::printf("  rank of the correct one:");
  for (const auto & [rank, n] : ranks) {
    std::printf(" %zu: %zu", rank, n);
  }
  std::printf(
    "\n  score: best median %.2f, correct median %.2f (p5 %.2f)\n", percentile(best_scores, 0.5),
    percentile(true_scores, 0.5), percentile(true_scores, 0.05));
  std::printf(
    "  attitude error: median %.2f deg, p95 %.2f deg\n",
    percentile(attitude_errors, 0.5) * 180.0 / M_PI,
    percentile(attitude_errors, 0.95) * 180.0 / M_PI);
  std::printf(
    "  search: median %.2f s, p95 %.2f s, max %.2f s; map build median %.2f s\n",
    percentile(search_seconds, 0.5), percentile(search_seconds, 0.95),
    percentile(search_seconds, 1.0), percentile(build_seconds, 0.5));
  return 0;
}

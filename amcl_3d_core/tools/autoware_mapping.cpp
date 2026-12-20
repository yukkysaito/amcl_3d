// Builds a map from a dataset extracted from an Autoware rosbag (extract_autoware_dataset.py):
// LiDAR odometry aided by the vehicle's odometry (mapping::LidarOdometry), submaps, and an Autoware
// divided point cloud map; compares the trajectory with the bag's localization.
//
//   autoware_mapping <dataset_dir> <output_dir> [key=value ...]
//
//   scans=scans_dense    scan subdirectory (the concatenated clouds; scans: Autoware's NDT input)
//   odometry=wheel_imu   wheel_imu | gyro_odometer | wheel
//   start=0 duration=0   [s] after the first scan; 0: to the end
//   backend=cpu          cpu | cuda
//   threads=8
//   map=true             write the tile map (<output_dir>/map)
//
// Writes <output_dir>/trajectory.csv (stamp, x, y, z, qx, qy, qz, qw, inlier ratio, iterations,
// time [ms], keyframe, the alignment's correction of the prediction: 6 values, see
// LidarOdometry::Estimate), <output_dir>/submaps (see mapping/submap_store.hpp) and the map; prints
// the drift over 100 m of the path against the bag's /localization/kinematic_state, of the LiDAR
// odometry and of the vehicle's odometry alone.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "amcl_3d_core/mapping/lidar_odometry.hpp"
#include "amcl_3d_core/mapping/submap_store.hpp"
#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/twist_history.hpp"
#include "autoware_dataset.hpp"

using amcl_3d::Pose;
using amcl_3d::Time;
namespace mapping = amcl_3d::mapping;

namespace
{
struct Config
{
  std::string scans = "scans_dense";
  std::string odometry = "wheel_imu";
  double start = 0.0;
  double duration = 0.0;
  std::string backend = "cpu";
  size_t threads = 8;
  bool map = true;
};

Config parseConfig(int argc, char ** argv)
{
  Config config;
  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto eq = arg.find('=');
    if (eq == std::string::npos) {
      throw std::invalid_argument("expected key=value: " + arg);
    }
    const std::string key = arg.substr(0, eq);
    const std::string value = arg.substr(eq + 1);
    if (key == "scans") {
      config.scans = value;
    } else if (key == "odometry") {
      config.odometry = value;
    } else if (key == "start") {
      config.start = std::stod(value);
    } else if (key == "duration") {
      config.duration = std::stod(value);
    } else if (key == "backend") {
      config.backend = value;
    } else if (key == "threads") {
      config.threads = std::stoul(value);
    } else if (key == "map") {
      config.map = value == "true";
    } else {
      throw std::invalid_argument("unknown option: " + key);
    }
  }
  return config;
}

/// Drift over `segment` of the path (KITTI's metric): for each start frame, the frame `segment`
/// metres further along the reference path; the relative pose error between the two, translation
/// [% of the segment] and rotation [deg per 100 m], averaged.
struct Drift
{
  double translation = 0.0;  // [%]
  double rotation = 0.0;     // [deg / 100 m]
  size_t pairs = 0;
};
Drift drift(const std::vector<Pose> & reference, const std::vector<Pose> & estimate, double segment)
{
  std::vector<double> path(reference.size(), 0.0);
  for (size_t i = 1; i < reference.size(); ++i) {
    path[i] = path[i - 1] + (reference[i].position - reference[i - 1].position).norm();
  }
  Drift result;
  size_t j = 0;
  for (size_t i = 0; i < reference.size(); i += 10) {
    j = std::max(j, i);
    while (j < reference.size() && path[j] - path[i] < segment) {
      ++j;
    }
    if (j >= reference.size()) {
      break;
    }
    const amcl_3d::Vector6d truth = amcl_3d::localDifference(reference[j], reference[i]);
    const amcl_3d::Vector6d moved = amcl_3d::localDifference(estimate[j], estimate[i]);
    const Pose truth_pose = amcl_3d::retract(Pose{}, truth);
    const Pose moved_pose = amcl_3d::retract(Pose{}, moved);
    const amcl_3d::Vector6d error = amcl_3d::localDifference(moved_pose, truth_pose);
    result.translation += error.head<3>().norm() / segment * 100.0;
    result.rotation += error.tail<3>().norm() * 180.0 / M_PI / segment * 100.0;
    ++result.pairs;
  }
  if (result.pairs > 0) {
    result.translation /= static_cast<double>(result.pairs);
    result.rotation /= static_cast<double>(result.pairs);
  }
  return result;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: autoware_mapping <dataset_dir> <output_dir> [key=value ...]\n";
    return 1;
  }
  try {
    const Config config = parseConfig(argc, argv);
    const std::string output = argv[2];
    std::filesystem::create_directories(output);
    const autoware_dataset::Dataset dataset =
      autoware_dataset::load(argv[1], autoware_dataset::toOdometry(config.odometry), config.scans);

    amcl_3d::TwistHistory twists;
    for (const auto & [stamp, twist] : dataset.twists) {
      twists.insert(Time{stamp}, twist);
    }
    // the motion over [from, to) in the body frame at `from`
    auto integrate = [&](int64_t from, int64_t to) {
      Pose motion;
      twists.integrate(Time{from}, Time{to}, [&](const amcl_3d::Twist & twist, double dt) {
        amcl_3d::Vector6d eps;
        eps << twist.linear * dt, twist.angular * dt;
        motion = amcl_3d::retract(motion, eps);
      });
      return motion;
    };

    const int64_t first = dataset.scan_stamps.front();
    std::vector<int64_t> stamps;
    for (const int64_t stamp : dataset.scan_stamps) {
      const double t = static_cast<double>(stamp - first) * 1e-9;
      if (
        t >= config.start && (config.duration <= 0.0 || t < config.start + config.duration) &&
        dataset.ground_truth.covers(stamp)) {
        stamps.push_back(stamp);
      }
    }
    if (stamps.empty()) {
      throw std::runtime_error("no scan in the range with a reference pose");
    }

    mapping::LidarOdometry::Params params;
    params.registration.backend = config.backend == "cuda"
                                    ? mapping::ScanRegistration::Backend::kCuda
                                    : mapping::ScanRegistration::Backend::kCpu;
    params.registration.thread_num = config.threads;
    mapping::LidarOdometry odometry(params);
    odometry.setInitialPose(dataset.ground_truth.at(stamps.front()));
    mapping::SubmapWriter submaps(
      mapping::SubmapWriter::Params{}, output + "/submaps", dataset.origin);

    std::ofstream trajectory(output + "/trajectory.csv");
    trajectory << std::setprecision(12);
    std::vector<Pose> reference, estimate, dead_reckoning;
    std::vector<double> times;
    size_t keyframes = 0;
    Pose dead = dataset.ground_truth.at(stamps.front());
    for (size_t k = 0; k < stamps.size(); ++k) {
      const int64_t stamp = stamps[k];
      const Pose motion = k == 0 ? Pose{} : integrate(stamps[k - 1], stamp);
      const amcl_3d::PointCloud scan = autoware_dataset::loadScan(dataset, stamp);
      const auto begin = std::chrono::steady_clock::now();
      const mapping::LidarOdometry::Estimate result = odometry.process(scan, motion);
      const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
      if (k > 0) {
        times.push_back(ms);
        dead = amcl_3d::compose(dead, motion);
      }
      if (result.keyframe) {
        submaps.add(stamp, result.pose, scan);
        ++keyframes;
      }
      reference.push_back(dataset.ground_truth.at(stamp));
      estimate.push_back(result.pose);
      dead_reckoning.push_back(dead);
      const Pose & p = result.pose;
      trajectory << stamp << ',' << p.position.x() << ',' << p.position.y() << ',' << p.position.z()
                 << ',' << p.orientation.x() << ',' << p.orientation.y() << ',' << p.orientation.z()
                 << ',' << p.orientation.w() << ',' << result.inlier_ratio << ','
                 << result.iterations << ',' << ms << ',' << (result.keyframe ? 1 : 0);
      for (int i = 0; i < 6; ++i) {
        trajectory << ',' << result.correction(i);
      }
      trajectory << '\n';
      if (k % 500 == 0) {
        std::cerr << "scan " << k << "/" << stamps.size() << "  " << std::fixed
                  << std::setprecision(2) << ms << " ms  inliers " << result.inlier_ratio
                  << "  error " << (p.position - reference.back().position).norm() << " m\n";
      }
    }
    submaps.finish();

    double path = 0.0;
    for (size_t i = 1; i < reference.size(); ++i) {
      path += (reference[i].position - reference[i - 1].position).norm();
    }
    std::sort(times.begin(), times.end());
    double mean = 0.0;
    for (const double t : times) {
      mean += t;
    }
    mean /= std::max<size_t>(times.size(), 1);
    std::cout << std::fixed << std::setprecision(3) << "scans " << stamps.size() << "  path "
              << path << " m  keyframes " << keyframes << "  submaps " << submaps.submapNum()
              << "\nper scan: mean " << mean << " ms  p99 "
              << (times.empty() ? 0.0 : times[times.size() * 99 / 100]) << " ms  max "
              << (times.empty() ? 0.0 : times.back()) << " ms\n";
    for (const double segment : {100.0, 400.0}) {
      const Drift lidar = drift(reference, estimate, segment);
      const Drift vehicle = drift(reference, dead_reckoning, segment);
      std::cout << "drift over " << segment << " m: lidar odometry " << lidar.translation << " % "
                << lidar.rotation << " deg/100m, vehicle odometry " << vehicle.translation << " % "
                << vehicle.rotation << " deg/100m (" << lidar.pairs << " pairs)\n";
    }
    std::cout << "final position error: lidar odometry "
              << (estimate.back().position - reference.back().position).norm()
              << " m, vehicle odometry "
              << (dead_reckoning.back().position - reference.back().position).norm() << " m\n";

    if (config.map) {
      const auto begin = std::chrono::steady_clock::now();
      const mapping::TileMapStatistics statistics =
        mapping::writeTileMap(output + "/submaps", output + "/map", mapping::TileMapParams{});
      const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
      std::cout << "map: " << statistics.tile_num << " tiles, " << statistics.point_num
                << " points, " << seconds << " s\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

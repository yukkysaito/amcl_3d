// Builds a map of a KITTI odometry sequence (no wheel speed, IMU or GNSS): LiDAR odometry with a
// constant velocity prediction, submaps, the back end with and without loop closure; compares the
// keyframes with the ground truth. The scans' vertical angle error is corrected (they are motion
// compensated already).
//
//   kitti_mapping <dataset_dir> <sequence> <output_dir> [key=value ...]
//
//   backend=cpu   cpu | cuda (the alignments)
//   threads=8
//   map=false     write the tile map of the loop-closed submaps (<output_dir>/map)
//
// Writes <output_dir>/submaps (see mapping/submap_store.hpp), keyframes_odometry.csv and
// keyframes_loops.csv (stamp [ns], frame, x, y, z, qx, qy, qz, qw), loops.csv (from, to, score,
// inlier ratio, the relative pose: x, y, z, qx, qy, qz, qw).
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

#include "amcl_3d_core/math.hpp"
#include "amcl_3d_mapping/lidar_odometry.hpp"
#include "amcl_3d_mapping/loop_closure.hpp"
#include "amcl_3d_mapping/submap_optimization.hpp"
#include "amcl_3d_mapping/submap_store.hpp"
#include "kitti_dataset.hpp"
#include "options.hpp"
#include "trajectory_metrics.hpp"

using amcl_3d::Pose;
namespace mapping = amcl_3d::mapping;

namespace
{
/// KITTI's scans have a vertical angle error: each point turned up by 0.205 deg about the
/// horizontal axis perpendicular to it (the correction of KISS-ICP and others).
amcl_3d::PointCloud correctKittiScan(const amcl_3d::PointCloud & scan)
{
  constexpr double kVerticalAngleOffset = 0.205 * M_PI / 180.0;
  amcl_3d::PointCloud corrected;
  corrected.reserve(scan.size());
  for (const auto & p : scan) {
    const Eigen::Vector3d point(p.x, p.y, p.z);
    const Eigen::Vector3d axis = point.cross(Eigen::Vector3d::UnitZ());
    const Eigen::Vector3d q = axis.norm() > 1e-9
                                ? Eigen::AngleAxisd(kVerticalAngleOffset, axis.normalized()) * point
                                : point;
    corrected.push_back(pcl::PointXYZ(
      static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z())));
  }
  return corrected;
}

struct Config
{
  std::string backend = "cpu";
  size_t threads = 8;
  bool map = false;
};

Config parseConfig(int argc, char ** argv)
{
  Config config;
  for (int i = 4; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto eq = arg.find('=');
    if (eq == std::string::npos) {
      throw std::invalid_argument("expected key=value: " + arg);
    }
    const std::string key = arg.substr(0, eq);
    const std::string value = arg.substr(eq + 1);
    if (key == "backend") {
      config.backend = mapping::options::parseChoice(key, value, {"cpu", "cuda"});
    } else if (key == "threads") {
      config.threads = mapping::options::parseCount(key, value);
    } else if (key == "map") {
      config.map = mapping::options::parseBool(key, value);
    } else {
      throw std::invalid_argument("unknown option: " + key);
    }
  }
  return config;
}

/// Errors of the keyframes against the ground truth: the absolute trajectory error (RMSE of the
/// positions, both starting at the same pose; and after the best rigid alignment) and the drift
/// over 100 and 400 m.
void printErrors(
  const std::string & name, const std::vector<mapping::Keyframe> & keyframes,
  const std::unordered_map<int64_t, size_t> & frame_of, const kitti::Sequence & sequence)
{
  std::vector<Pose> truth, estimate;
  double squared = 0.0;
  double largest = 0.0;
  for (const auto & k : keyframes) {
    const Pose & t = sequence.poses[frame_of.at(k.stamp)];
    truth.push_back(t);
    estimate.push_back(k.pose);
    const double e = (k.pose.position - t.position).norm();
    squared += e * e;
    largest = std::max(largest, e);
  }
  std::printf(
    "%-9s ATE rmse %.3f m max %.3f m (aligned %.3f m)", name.c_str(),
    std::sqrt(squared / static_cast<double>(keyframes.size())), largest,
    trajectory_metrics::alignedRmse(truth, estimate));
  for (const double segment : {100.0, 400.0}) {
    const auto d = trajectory_metrics::drift(truth, estimate, segment);
    std::printf("  drift/%.0fm %.3f %% %.3f deg/100m", segment, d.translation, d.rotation);
  }
  std::printf("\n");
}

void writeKeyframes(
  const std::string & path, const std::vector<mapping::Keyframe> & keyframes,
  const std::unordered_map<int64_t, size_t> & frame_of)
{
  std::ofstream file(path);
  file << std::setprecision(10);
  for (const auto & k : keyframes) {
    file << k.stamp << ',' << frame_of.at(k.stamp) << ',' << k.pose.position.x() << ','
         << k.pose.position.y() << ',' << k.pose.position.z() << ',' << k.pose.orientation.x()
         << ',' << k.pose.orientation.y() << ',' << k.pose.orientation.z() << ','
         << k.pose.orientation.w() << '\n';
  }
  mapping::options::checkWritten(file, path);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::cerr << "usage: kitti_mapping <dataset_dir> <sequence> <output_dir> [key=value ...]\n";
    return 1;
  }
  try {
    const Config config = parseConfig(argc, argv);
    const std::string output = argv[3];
    const std::string submap_directory = output + "/submaps";
    std::filesystem::create_directories(output);
    const kitti::Sequence sequence = kitti::loadSequence(argv[1], argv[2]);
    const auto backend = config.backend == "cuda" ? mapping::ScanRegistration::Backend::kCuda
                                                  : mapping::ScanRegistration::Backend::kCpu;

    // front end: the motion of the previous scan predicts the next (constant velocity)
    mapping::LidarOdometry::Params odometry_params;
    odometry_params.registration.backend = backend;
    odometry_params.registration.thread_num = config.threads;
    odometry_params.translation_noise = 0.1;
    odometry_params.translation_noise_ratio = 0.05;
    odometry_params.rotation_noise = 0.01;
    odometry_params.rotation_noise_ratio = 0.01;
    mapping::LidarOdometry odometry(odometry_params);
    odometry.setInitialPose(sequence.poses.front());
    std::unordered_map<int64_t, size_t> frame_of;
    {
      mapping::SubmapWriter writer({}, submap_directory, Eigen::Vector3d::Zero());
      Pose previous;
      Pose motion;
      const auto start = std::chrono::steady_clock::now();
      for (size_t frame = 0; frame < sequence.times.size(); ++frame) {
        const auto scan = correctKittiScan(kitti::loadScan(sequence, frame));
        const auto estimate = odometry.process(scan, motion);
        if (frame > 0) {
          motion = amcl_3d::compose(amcl_3d::inverse(previous), estimate.pose);
        }
        previous = estimate.pose;
        const auto stamp = static_cast<int64_t>(std::llround(sequence.times[frame] * 1e9));
        frame_of[stamp] = frame;
        if (estimate.keyframe) {
          writer.add(stamp, estimate.pose, scan);
        }
      }
      writer.finish();
      const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      std::printf(
        "front end: %zu scans, %zu submaps, %.1f ms per scan\n", sequence.times.size(),
        writer.submapNum(), 1e3 * seconds / static_cast<double>(sequence.times.size()));
    }

    // back end: the odometry alone, then with loops
    const auto submaps = mapping::readSubmaps(submap_directory, nullptr);
    const auto keyframes = mapping::readKeyframes(submap_directory);
    mapping::SubmapOptimizationParams params;
    params.gravity = false;
    const auto plain = mapping::optimizeSubmaps(submaps, keyframes, {}, params);
    mapping::LoopDetector::Params loop_params;
    loop_params.alignment.registration.backend = backend;
    loop_params.alignment.registration.thread_num = config.threads;
    loop_params.alignment.search.thread_num = config.threads;
    mapping::LoopDetector detector(submap_directory, submaps, loop_params);
    mapping::SubmapMeasurements aligned;
    const auto start = std::chrono::steady_clock::now();
    const auto closed = mapping::optimizeSubmapsWithAlignments(
      submaps, keyframes, {}, params, {&detector, nullptr}, 3, &aligned);
    const auto & loops = aligned.loops;
    std::printf(
      "loops: %zu (inliers %zu), %.1f s\n", closed.loop_num, closed.loop_inliers,
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
    {
      std::ofstream file(output + "/loops.csv");
      for (const auto & loop : loops) {
        const Pose & r = loop.relative;
        file << loop.from << ',' << loop.to << ',' << loop.score << ',' << loop.inlier_ratio << ','
             << r.position.x() << ',' << r.position.y() << ',' << r.position.z() << ','
             << r.orientation.x() << ',' << r.orientation.y() << ',' << r.orientation.z() << ','
             << r.orientation.w() << '\n';
      }
      mapping::options::checkWritten(file, output + "/loops.csv");
    }
    const auto odometry_keyframes = mapping::moveKeyframes(submaps, plain.poses, keyframes);
    const auto loop_keyframes = mapping::moveKeyframes(submaps, closed.poses, keyframes);
    printErrors("odometry", odometry_keyframes, frame_of, sequence);
    printErrors("loops", loop_keyframes, frame_of, sequence);
    writeKeyframes(output + "/keyframes_odometry.csv", odometry_keyframes, frame_of);
    writeKeyframes(output + "/keyframes_loops.csv", loop_keyframes, frame_of);
    if (config.map) {
      std::unordered_map<int, Pose> poses;
      for (size_t i = 0; i < submaps.size(); ++i) {
        poses[submaps[i].id] = closed.poses[i];
      }
      mapping::writeTileMap(submap_directory, output + "/map", {}, &poses);
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

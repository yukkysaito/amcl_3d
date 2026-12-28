// Builds a map of a Newer College sequence (2020, a handheld Ouster OS1-64 and its IMU; no wheel
// speed or GNSS), from a dataset of extract_newer_college.py: LiDAR odometry with the gyro's
// rotation and a constant velocity as the prediction, each scan deskewed by them to its middle
// (its points' times), submaps, the back end without and with loop closure.
//
//   newer_college_mapping <dataset_dir> <output_dir> [key=value ...]
//
//   backend=cpu   cpu | cuda (the alignments)
//   threads=8
//   start=0 duration=0   [s] the part of the sequence (0: to the end)
//   deskew=true
//   poses=        a trajectory (stamp [ns], x, y, z, qx, qy, qz, qw: the LiDAR's) instead of the
//                 odometry, e.g. the ground truth's or another estimator's: its submaps alone, with
//                 the same scans and keyframes, for map_quality
//
// Writes <output_dir>/submaps, scans_odometry.csv and scans_loops.csv (each scan's pose at its
// middle, its stamp + 50 ms: stamp [ns], x, y, z, qx, qy, qz, qw), submap_poses_loops.csv (id, x, y, z, qx, qy, qz, qw: for
// map_quality poses=).
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "amcl_3d_core/math.hpp"
#include "amcl_3d_mapping/lidar_odometry.hpp"
#include "amcl_3d_mapping/loop_closure.hpp"
#include "amcl_3d_mapping/submap_optimization.hpp"
#include "amcl_3d_mapping/submap_store.hpp"
#include "options.hpp"

namespace fs = std::filesystem;
using amcl_3d::Pose;
namespace mapping = amcl_3d::mapping;

namespace
{
struct Config
{
  std::string backend = "cpu";
  size_t threads = 8;
  std::string poses;
  double start = 0.0;     // [s] after the first scan
  double duration = 0.0;  // [s] 0: to the end
  bool deskew = true;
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
    if (key == "backend") {
      config.backend = mapping::options::parseChoice(key, value, {"cpu", "cuda"});
    } else if (key == "threads") {
      config.threads = mapping::options::parseCount(key, value);
    } else if (key == "poses") {
      config.poses = value;
    } else if (key == "start") {
      config.start = mapping::options::parseDouble(key, value);
    } else if (key == "duration") {
      config.duration = mapping::options::parseDouble(key, value);
    } else if (key == "deskew") {
      config.deskew = mapping::options::parseBool(key, value);
    } else {
      throw std::invalid_argument("unknown option: " + key);
    }
  }
  return config;
}

std::vector<std::vector<double>> readCsv(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot read " + path);
  }
  std::vector<std::vector<double>> rows;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::vector<double> row;
    std::stringstream stream(line);
    std::string cell;
    while (std::getline(stream, cell, ',')) {
      row.push_back(std::stod(cell));
    }
    rows.push_back(row);
  }
  return rows;
}

struct StampedPose
{
  int64_t stamp;
  Pose pose;
};

std::vector<StampedPose> readPoses(const std::string & path)
{
  std::vector<StampedPose> poses;
  for (const auto & r : readCsv(path)) {
    Pose pose;
    pose.position = Eigen::Vector3d(r.at(1), r.at(2), r.at(3));
    pose.orientation = Eigen::Quaterniond(r.at(7), r.at(4), r.at(5), r.at(6)).normalized();
    poses.push_back({static_cast<int64_t>(r[0]), pose});
  }
  return poses;
}

/// The trajectory at `stamp`, interpolated (clamped at its ends).
Pose interpolate(const std::vector<StampedPose> & poses, int64_t stamp)
{
  auto after = std::lower_bound(
    poses.begin(), poses.end(), stamp,
    [](const StampedPose & p, int64_t s) { return p.stamp < s; });
  if (after == poses.begin()) {
    return after->pose;
  }
  if (after == poses.end()) {
    return poses.back().pose;
  }
  const auto before = std::prev(after);
  const double f =
    static_cast<double>(stamp - before->stamp) / static_cast<double>(after->stamp - before->stamp);
  Pose pose;
  pose.position = before->pose.position + f * (after->pose.position - before->pose.position);
  pose.orientation = before->pose.orientation.slerp(f, after->pose.orientation);
  return pose;
}

/// The gyro's angular velocity in the LiDAR frame: the OS1's IMU frame is its sensor frame, and
/// its LiDAR frame that frame turned by 180 deg about z.
class Gyro
{
public:
  explicit Gyro(const std::string & path)
  {
    for (const auto & r : readCsv(path)) {
      stamps_.push_back(static_cast<int64_t>(r.at(0)));
      rates_.emplace_back(-r.at(1), -r.at(2), r.at(3));
    }
    if (stamps_.size() < 2) {
      throw std::runtime_error("no IMU samples in " + path);
    }
  }

  /// The rotation from `from` to `to` [ns] (of the frame at `to` in the frame at `from`).
  Eigen::Quaterniond rotation(int64_t from, int64_t to) const
  {
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    size_t i = std::upper_bound(stamps_.begin(), stamps_.end(), from) - stamps_.begin();
    int64_t t = from;
    while (t < to) {
      const int64_t next = i < stamps_.size() ? std::min(stamps_[i], to) : to;
      const Eigen::Vector3d rate = rates_[std::min(i == 0 ? 0 : i - 1, rates_.size() - 1)];
      const Eigen::Vector3d angle = rate * (static_cast<double>(next - t) * 1e-9);
      if (angle.norm() > 0.0) {
        q = q * Eigen::Quaterniond(Eigen::AngleAxisd(angle.norm(), angle.normalized()));
      }
      t = next;
      ++i;
    }
    return q.normalized();
  }

private:
  std::vector<int64_t> stamps_;
  std::vector<Eigen::Vector3d> rates_;
};

struct Scan
{
  int64_t stamp;
  std::string path;
};

std::vector<Scan> listScans(const std::string & dataset)
{
  std::vector<Scan> scans;
  for (const auto & entry : fs::directory_iterator(dataset + "/scans")) {
    if (entry.path().extension() == ".bin") {
      scans.push_back({std::stoll(entry.path().stem().string()), entry.path().string()});
    }
  }
  std::sort(
    scans.begin(), scans.end(), [](const Scan & a, const Scan & b) { return a.stamp < b.stamp; });
  if (scans.size() < 2) {
    throw std::runtime_error("no scans in " + dataset + "/scans");
  }
  return scans;
}

/// A scan of 10 Hz: its stamp is its start, its points' times after it.
constexpr int64_t kScanPeriod = 100000000;  // [ns]

/// The scan's points in the frame at its middle (stamp + kScanPeriod / 2): each point (x, y, z, its
/// time after the stamp [s]) moved by the rotation (the gyro) and `velocity` [m/s] (the LiDAR
/// frame) from its time to the middle. At the middle, an error of the velocity stretches the scan
/// but does not shift it, so the velocity estimated from the last scans does not feed back on
/// itself (at the start, the shift it makes changes the next estimate as much as the error).
amcl_3d::PointCloud deskew(
  const Scan & scan, const Gyro & gyro, const Eigen::Vector3d & velocity, bool enabled)
{
  std::vector<float> data(fs::file_size(scan.path) / sizeof(float));
  std::ifstream in(scan.path, std::ios::binary);
  if (!in.read(
        reinterpret_cast<char *>(data.data()),
        static_cast<std::streamsize>(data.size() * sizeof(float)))) {
    throw std::runtime_error("cannot read " + scan.path);
  }
  constexpr int64_t kStep = 1000000;  // [ns] the rotation's steps
  // the rotation since the start at each step
  std::vector<Eigen::Quaterniond> rotations{Eigen::Quaterniond::Identity()};
  while (static_cast<int64_t>(rotations.size()) * kStep <= kScanPeriod) {
    const int64_t t = static_cast<int64_t>(rotations.size()) * kStep;
    rotations.push_back(rotations.back() * gyro.rotation(scan.stamp + t - kStep, scan.stamp + t));
  }
  const Eigen::Quaterniond middle_inverse = rotations[rotations.size() / 2].conjugate();
  const double period = static_cast<double>(kScanPeriod) * 1e-9;
  amcl_3d::PointCloud cloud;
  cloud.reserve(data.size() / 4);
  for (size_t i = 0; i + 3 < data.size(); i += 4) {
    Eigen::Vector3d p(data[i], data[i + 1], data[i + 2]);
    if (enabled) {
      const double dt = std::clamp(static_cast<double>(data[i + 3]), 0.0, period);
      const size_t step = static_cast<size_t>(std::lround(dt * 1e9 / kStep));
      p = middle_inverse * (rotations[step] * p + velocity * (dt - 0.5 * period));
    }
    cloud.push_back(pcl::PointXYZ(
      static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())));
  }
  return cloud;
}

void writePose(std::ostream & out, int64_t stamp, const Pose & pose)
{
  out << stamp << ',' << pose.position.x() << ',' << pose.position.y() << ',' << pose.position.z()
      << ',' << pose.orientation.x() << ',' << pose.orientation.y() << ',' << pose.orientation.z()
      << ',' << pose.orientation.w() << '\n';
}

void writeScans(const std::string & path, const std::vector<StampedPose> & poses)
{
  std::ofstream out(path);
  out << std::setprecision(10);
  for (const auto & p : poses) {
    writePose(out, p.stamp, p.pose);
  }
  mapping::options::checkWritten(out, path);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: newer_college_mapping <dataset_dir> <output_dir> [key=value ...]\n";
    return 1;
  }
  try {
    const std::string dataset = argv[1];
    const std::string output = argv[2];
    const Config config = parseConfig(argc, argv);
    const std::string submap_directory = output + "/submaps";
    fs::create_directories(output);
    auto scans = listScans(dataset);
    {
      const int64_t first = scans.front().stamp + static_cast<int64_t>(config.start * 1e9);
      const int64_t last = config.duration > 0.0
                             ? first + static_cast<int64_t>(config.duration * 1e9)
                             : scans.back().stamp;
      scans.erase(
        std::remove_if(
          scans.begin(), scans.end(),
          [&](const Scan & s) { return s.stamp < first || s.stamp > last; }),
        scans.end());
    }
    const Gyro gyro(dataset + "/imu.csv");
    const auto truth = readPoses(dataset + "/ground_truth.csv");
    const auto given = config.poses.empty() ? std::vector<StampedPose>{} : readPoses(config.poses);
    const auto backend = config.backend == "cuda" ? mapping::ScanRegistration::Backend::kCuda
                                                  : mapping::ScanRegistration::Backend::kCpu;

    // front end: the gyro's rotation and the last velocity predict the motion
    mapping::LidarOdometry::Params odometry_params;
    odometry_params.registration.backend = backend;
    odometry_params.registration.thread_num = config.threads;
    odometry_params.scan_filter.min_range = 1.0;
    odometry_params.translation_noise = 0.05;
    odometry_params.translation_noise_ratio = 0.05;
    odometry_params.rotation_noise = 0.005;
    odometry_params.rotation_noise_ratio = 0.01;
    mapping::LidarOdometry odometry(odometry_params);
    odometry.setInitialPose(interpolate(truth, scans.front().stamp + kScanPeriod / 2));
    std::vector<StampedPose> estimated;
    {
      mapping::SubmapWriter writer({}, submap_directory, Eigen::Vector3d::Zero());
      Pose motion;  // the last scan's motion since the one before
      Pose last_keyframe;
      const auto start = std::chrono::steady_clock::now();
      for (size_t i = 0; i < scans.size(); ++i) {
        const int64_t stamp = scans[i].stamp + kScanPeriod / 2;  // the pose's: the scan's middle
        const double interval =                                  // [s] since the previous pose
          i > 0 ? static_cast<double>(stamp - estimated.back().stamp) * 1e-9 : 0.1;
        Pose predicted;  // since the previous scan
        if (i > 0) {
          predicted.orientation = gyro.rotation(estimated.back().stamp, stamp);
          predicted.position = motion.position;
        }
        Pose pose;
        bool keyframe = false;
        if (given.empty()) {
          const auto cloud = deskew(scans[i], gyro, motion.position / interval, config.deskew);
          const auto estimate = odometry.process(cloud, predicted);
          pose = estimate.pose;
          keyframe = estimate.keyframe;
          if (keyframe) {
            writer.add(stamp, pose, cloud);
          }
        } else {
          pose = interpolate(given, stamp);
          const Pose difference = amcl_3d::compose(amcl_3d::inverse(last_keyframe), pose);
          keyframe =
            i == 0 || difference.position.norm() >= odometry_params.keyframe_distance ||
            Eigen::AngleAxisd(difference.orientation).angle() >= odometry_params.keyframe_angle;
          if (keyframe) {
            const Pose before = interpolate(given, stamp - kScanPeriod / 2);
            const Pose after = interpolate(given, stamp + kScanPeriod / 2);
            const Eigen::Vector3d velocity = pose.orientation.conjugate() *
                                             (after.position - before.position) /
                                             (static_cast<double>(kScanPeriod) * 1e-9);
            writer.add(stamp, pose, deskew(scans[i], gyro, velocity, config.deskew));
            last_keyframe = pose;
          }
        }
        if (i > 0) {
          motion = amcl_3d::compose(amcl_3d::inverse(estimated.back().pose), pose);
        }
        estimated.push_back({stamp, pose});
      }
      writer.finish();
      const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      std::printf(
        "front end: %zu scans, %zu submaps, %.1f ms per scan\n", scans.size(), writer.submapNum(),
        1e3 * seconds / static_cast<double>(scans.size()));
    }
    writeScans(output + "/scans_odometry.csv", estimated);
    if (!given.empty()) {
      return 0;
    }

    // back end: with loops
    const auto submaps = mapping::readSubmaps(submap_directory, nullptr);
    const auto keyframes = mapping::readKeyframes(submap_directory);
    mapping::SubmapOptimizationParams params;
    params.gravity = false;
    mapping::LoopDetector::Params loop_params;
    loop_params.alignment.registration.backend = backend;
    loop_params.alignment.registration.thread_num = config.threads;
    loop_params.alignment.search.thread_num = config.threads;
    mapping::LoopDetector detector(submap_directory, submaps, loop_params);
    const auto start = std::chrono::steady_clock::now();
    const auto closed = mapping::optimizeSubmapsWithAlignments(
      submaps, keyframes, {}, params, {&detector, nullptr}, 3, nullptr);
    std::printf(
      "loops: %zu (inliers %zu), %.1f s\n", closed.loop_num, closed.loop_inliers,
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
    // each scan moved with its submap (the last one starting at or before it)
    std::vector<StampedPose> looped;
    size_t s = 0;
    for (const auto & e : estimated) {
      while (s + 1 < submaps.size() && submaps[s + 1].first_stamp <= e.stamp) {
        ++s;
      }
      const Pose correction =
        amcl_3d::compose(closed.poses[s], amcl_3d::inverse(submaps[s].origin));
      looped.push_back({e.stamp, amcl_3d::compose(correction, e.pose)});
    }
    writeScans(output + "/scans_loops.csv", looped);
    {
      const std::string path = output + "/submap_poses_loops.csv";
      std::ofstream out(path);
      out << std::setprecision(10);
      for (size_t i = 0; i < submaps.size(); ++i) {
        writePose(out, submaps[i].id, closed.poses[i]);
      }
      mapping::options::checkWritten(out, path);
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

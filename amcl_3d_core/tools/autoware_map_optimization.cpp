// Optimizes the submaps written by autoware_mapping against the odometry and the GNSS of the
// dataset (mapping::optimizeSubmaps), writes the map at the optimized poses and compares the
// keyframes with the bag's localization. With moving, what moved through the new map (seen
// through by the scans at the other keyframes, mapping::MapChangeDetector) is left out of it.
//
//   autoware_map_optimization <dataset_dir> <submap_dir> <output_dir> [key=value ...]
//
//   gnss=true            use /sensing/gnss/pose_with_covariance (gnss_*.csv of the dataset)
//   gravity=true         use the IMU (imu_*.csv) and the wheel speed (velocity_*.csv)
//   loops=true           close loops (mapping::LoopDetector)
//   backend=cpu          cpu | cuda (the loops' alignments)
//   anchor=true          hold the first submap at its pose
//   moving=false         remove moving objects from the new map (mapping::MapChangeDetector)
//   region=500           [m] moving runs region by region (mapping::detectByRegion)
//   sensor=0,0,2         [m] the rays' origin in the base frame (the LiDARs'), for moving
//   scans=autoware       autoware | raw: the scans of the rays (raw: the LiDAR sweeps decoded
//                        from the packets, raw_lidar/, deskewed with the dataset's twists;
//                        Autoware's localization input is sampled down to too few points to
//                        tell a surface)
//   bias_sigma=0,0,0     [m] prior deviation of the GNSS offset per axis (0: fixed at bias_mean)
//   bias_mean=0,0,0      [m]
//   map=true             write the tile map (<output_dir>/map)
//
// Writes <output_dir>/submaps.csv (the optimized origins, the layout of the submap directory's)
// and <output_dir>/keyframes.csv (moved with their submaps).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "amcl_3d_core/mapping/map_change.hpp"
#include "amcl_3d_core/mapping/submap_optimization.hpp"
#include "amcl_3d_core/mapping/submap_store.hpp"
#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/scan_deskew.hpp"
#include "amcl_3d_core/twist_history.hpp"
#include "autoware_dataset.hpp"
#include "trajectory_metrics.hpp"

using amcl_3d::Pose;
namespace mapping = amcl_3d::mapping;

namespace
{
struct Config
{
  bool gnss = true;
  bool gravity = true;
  bool loops = true;
  std::string backend = "cpu";
  bool anchor = true;
  bool moving = false;
  double region = 500.0;
  Eigen::Vector3d sensor = Eigen::Vector3d(0.0, 0.0, 2.0);
  std::string scans = "autoware";
  Eigen::Vector3d bias_sigma = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias_mean = Eigen::Vector3d::Zero();
  bool map = true;
};

Eigen::Vector3d parseVector(const std::string & value)
{
  Eigen::Vector3d v;
  std::stringstream stream(value);
  std::string field;
  for (int i = 0; i < 3; ++i) {
    if (!std::getline(stream, field, ',')) {
      throw std::invalid_argument("expected x,y,z: " + value);
    }
    v[i] = std::stod(field);
  }
  return v;
}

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
    if (key == "gnss") {
      config.gnss = value == "true";
    } else if (key == "gravity") {
      config.gravity = value == "true";
    } else if (key == "loops") {
      config.loops = value == "true";
    } else if (key == "backend") {
      config.backend = value;
    } else if (key == "anchor") {
      config.anchor = value == "true";
    } else if (key == "region") {
      config.region = std::stod(value);
    } else if (key == "moving") {
      config.moving = value == "true";
    } else if (key == "scans") {
      if (value != "autoware" && value != "raw") {
        throw std::invalid_argument("scans must be autoware or raw: " + value);
      }
      config.scans = value;
    } else if (key == "sensor") {
      config.sensor = parseVector(value);
    } else if (key == "bias_sigma") {
      config.bias_sigma = parseVector(value);
    } else if (key == "bias_mean") {
      config.bias_mean = parseVector(value);
    } else if (key == "map") {
      config.map = value == "true";
    } else {
      throw std::invalid_argument("unknown option: " + key);
    }
  }
  return config;
}

double percentile(std::vector<double> values, double p)
{
  if (values.empty()) {
    return 0.0;
  }
  const size_t k = std::min(values.size() - 1, static_cast<size_t>(p * values.size()));
  std::nth_element(values.begin(), values.begin() + k, values.end());
  return values[k];
}

/// Position errors of the keyframes against the reference: horizontal and vertical.
void printErrors(
  const std::string & name, const std::vector<mapping::Keyframe> & keyframes,
  const autoware_dataset::Trajectory & reference)
{
  std::vector<double> horizontal, vertical;
  std::vector<Pose> truth, estimate;
  for (const auto & k : keyframes) {
    if (!reference.covers(k.stamp)) {
      continue;
    }
    const Pose r = reference.at(k.stamp);
    const Eigen::Vector3d e = k.pose.position - r.position;
    horizontal.push_back(e.head<2>().norm());
    vertical.push_back(std::abs(e.z()));
    truth.push_back(r);
    estimate.push_back(k.pose);
  }
  std::printf(
    "%-10s horizontal median %.3f p95 %.3f max %.3f  vertical median %.3f p95 %.3f max %.3f [m]\n",
    name.c_str(), percentile(horizontal, 0.5), percentile(horizontal, 0.95),
    percentile(horizontal, 1.0), percentile(vertical, 0.5), percentile(vertical, 0.95),
    percentile(vertical, 1.0));
  for (const double segment : {100.0, 400.0}) {
    const auto d = trajectory_metrics::drift(truth, estimate, segment);
    std::printf(
      "%-10s drift over %.0f m: %.3f %% %.3f deg/100m\n", name.c_str(), segment, d.translation,
      d.rotation);
  }
}

/// The rays of the scans at the keyframes (map frame), from `sensor` (base frame).
class KeyframeRays
{
public:
  KeyframeRays(
    const autoware_dataset::Dataset & dataset, const std::vector<mapping::Keyframe> & keyframes,
    const Eigen::Vector3d & sensor, const std::string & scans)
  : dataset_(dataset), keyframes_(keyframes), sensor_(sensor), scans_(scans)
  {
    if (scans == "raw" && dataset.raw_sweeps.empty()) {
      throw std::runtime_error("no decoded LiDAR sweeps (raw_lidar/) in " + dataset.directory);
    }
    for (const auto & [stamp, twist] : dataset.twists) {
      twists_.insert(amcl_3d::Time{stamp}, twist);
    }
  }

  size_t size() const { return keyframes_.size(); }

  std::vector<Eigen::Vector3d> origins() const
  {
    std::vector<Eigen::Vector3d> origins;
    for (const auto & k : keyframes_) {
      origins.push_back(k.pose.position + k.pose.orientation * sensor_);
    }
    return origins;
  }

  mapping::ScanRays operator()(size_t i) const
  {
    const Pose & pose = keyframes_[i].pose;
    const int64_t stamp = keyframes_[i].stamp;
    amcl_3d::PointCloud points;
    if (scans_ == "autoware") {
      points = autoware_dataset::loadScan(dataset_, stamp);
    } else {
      const auto raw = autoware_dataset::loadRawScan(dataset_, stamp);
      points = amcl_3d::deskewScan(
        raw.points, raw.times, amcl_3d::Time{stamp}, twists_, Eigen::Vector3d::Zero());
    }
    mapping::ScanRays rays;
    rays.origin = pose.position + pose.orientation * sensor_;
    rays.points.reserve(points.size());
    for (const auto & p : points) {
      rays.points.push_back(pose.position + pose.orientation * Eigen::Vector3d(p.x, p.y, p.z));
    }
    return rays;
  }

private:
  const autoware_dataset::Dataset & dataset_;
  const std::vector<mapping::Keyframe> & keyframes_;
  Eigen::Vector3d sensor_;
  std::string scans_;
  amcl_3d::TwistHistory twists_;
};

double secondsSince(const std::chrono::steady_clock::time_point & start)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

/// The new map of the submaps at `poses`; with `rays`, without what they see through (moving
/// objects), region by region.
void writeMap(
  const std::string & submap_directory, const std::vector<mapping::SubmapInfo> & submaps,
  const std::vector<Pose> & poses, const KeyframeRays * rays, double region_size,
  const std::string & output)
{
  const auto start = std::chrono::steady_clock::now();
  std::unordered_map<int, Pose> by_id;
  for (size_t i = 0; i < submaps.size(); ++i) {
    by_id[submaps[i].id] = poses[i];
  }
  mapping::MapChangeDetector::Params params;
  params.voxel_size = 0.25;
  params.max_removed_occupancy = 0.2;
  const mapping::MapChangeDetector voxels(params);
  std::unordered_set<Eigen::Vector3i, mapping::VoxelKeyHash> removed;
  if (rays != nullptr) {
    auto pointsOf = [&](size_t i) {
      std::vector<Eigen::Vector3d> points;
      for (const auto & p : mapping::readSubmapPoints(submap_directory, submaps[i].id)) {
        points.push_back(poses[i].position + poses[i].orientation * p.cast<double>());
      }
      return points;
    };
    std::vector<Eigen::AlignedBox2d> extents(submaps.size());  // of each submap's points
    for (size_t i = 0; i < submaps.size(); ++i) {
      for (const auto & p : pointsOf(i)) {
        extents[i].extend(p.head<2>());
      }
    }
    auto points = [&](const Eigen::AlignedBox2d & box) {
      std::vector<Eigen::Vector3d> points;
      for (size_t i = 0; i < submaps.size(); ++i) {
        if (extents[i].intersects(box)) {
          for (const auto & p : pointsOf(i)) {
            if (box.contains(p.head<2>())) {
              points.push_back(p);
            }
          }
        }
      }
      return points;
    };
    const auto changes =
      mapping::detectByRegion(params, region_size, rays->origins(), points, *rays);
    removed.insert(changes.removed.begin(), changes.removed.end());
    std::printf("moving: %zu voxels removed, %.1f s\n", removed.size(), secondsSince(start));
  }
  auto keep = [&](const Eigen::Vector3d & p) { return removed.count(voxels.voxelOf(p)) == 0; };
  const auto map = mapping::writeTileMap(
    submap_directory, output, mapping::TileMapParams{}, &by_id,
    removed.empty() ? std::function<bool(const Eigen::Vector3d &)>() : keep);
  std::printf(
    "map: %zu tiles, %zu points, %.1f s\n", map.tile_num, map.point_num, secondsSince(start));
}

std::string poseColumns(const Pose & pose)
{
  std::ostringstream row;
  row << std::setprecision(10) << pose.position.x() << ',' << pose.position.y() << ','
      << pose.position.z() << ',' << pose.orientation.x() << ',' << pose.orientation.y() << ','
      << pose.orientation.z() << ',' << pose.orientation.w();
  return row.str();
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::cerr << "usage: autoware_map_optimization <dataset_dir> <submap_dir> <output_dir> "
                 "[key=value ...]\n";
    return 1;
  }
  try {
    const Config config = parseConfig(argc, argv);
    const std::string submap_directory = argv[2];
    const std::string output = argv[3];
    std::filesystem::create_directories(output);
    const auto dataset = autoware_dataset::load(argv[1], autoware_dataset::Odometry::kGyroOdometer);
    Eigen::Vector3d origin;
    const auto submaps = mapping::readSubmaps(submap_directory, &origin);
    const auto keyframes = mapping::readKeyframes(submap_directory);

    // GNSS and the reference in the submaps' frame (positions relative to `origin`)
    const Eigen::Vector3d shift = dataset.origin - origin;
    autoware_dataset::Trajectory reference;
    for (const auto & [stamp, pose] : dataset.ground_truth.poses()) {
      Pose p = pose;
      p.position += shift;
      reference.add(stamp, p);
    }
    mapping::SubmapMeasurements measurements;
    if (config.gnss) {
      for (const auto & [stamp, g] : dataset.gnss) {
        mapping::GnssMeasurement m;
        m.stamp = stamp;
        m.position = g.pose.position + shift;
        m.covariance = g.covariance.topLeftCorner<3, 3>();
        measurements.gnss.push_back(m);
      }
    }
    for (const auto & row : autoware_dataset::loadRows(argv[1], "imu")) {
      measurements.imu.push_back(
        {row.stamp, Eigen::Vector3d(row.values[0], row.values[1], row.values[2]),
         Eigen::Vector3d(row.values[3], row.values[4], row.values[5])});
    }
    for (const auto & row : autoware_dataset::loadRows(argv[1], "velocity")) {
      measurements.speed.push_back({row.stamp, row.values[0]});
    }

    mapping::SubmapOptimizationParams params;
    params.anchor = config.anchor;
    params.gravity = config.gravity;
    params.gnss_bias_mean = config.bias_mean;
    params.gnss_bias_sigma = config.bias_sigma;
    const auto backend = config.backend == "cuda" ? mapping::ScanRegistration::Backend::kCuda
                                                  : mapping::ScanRegistration::Backend::kCpu;
    mapping::LoopDetector::Params loop_params;
    loop_params.alignment.registration.backend = backend;
    mapping::LoopDetector detector(submap_directory, submaps, loop_params);
    const auto result =
      config.loops
        ? mapping::optimizeSubmapsWithLoops(submaps, keyframes, measurements, params, detector)
        : mapping::optimizeSubmaps(submaps, keyframes, measurements, params);
    const auto moved = mapping::moveKeyframes(submaps, result.poses, keyframes);
    const auto & s = result.summary;
    const Eigen::Vector3d alignment = amcl_3d::logMap(result.gravity_alignment) * 180.0 / M_PI;
    std::printf(
      "gravity %zu (inliers %zu)  alignment roll %.2f pitch %.2f deg  loops %zu (inliers %zu)\n",
      result.gravity_num, result.gravity_inliers, alignment.x(), alignment.y(), result.loop_num,
      result.loop_inliers);
    std::printf(
      "submaps %zu  gnss %zu (inliers %zu)  bias %.3f %.3f %.3f\n"
      "optimization: %d rounds, %d iterations, cost %.1f -> %.1f, %.3f s (solve %.3f s)\n",
      submaps.size(), result.gnss_num, result.gnss_inliers, result.gnss_bias.x(),
      result.gnss_bias.y(), result.gnss_bias.z(), s.rounds, s.iterations, s.initial_cost,
      s.final_cost, s.total_time, s.solve_time);
    printErrors("odometry", keyframes, reference);
    printErrors("optimized", moved, reference);

    {
      std::ofstream file(output + "/submaps.csv");
      for (size_t i = 0; i < submaps.size(); ++i) {
        const auto & m = submaps[i];
        file << m.id << ',' << poseColumns(result.poses[i]) << ',' << m.first_stamp << ','
             << m.last_stamp << ',' << m.keyframe_num << ',' << m.point_num << '\n';
      }
      std::ofstream keyframe_file(output + "/keyframes.csv");
      for (const auto & k : moved) {
        keyframe_file << k.stamp << ',' << k.submap << ',' << poseColumns(k.pose) << '\n';
      }
    }
    if (config.map) {
      std::unique_ptr<KeyframeRays> rays;
      if (config.moving) {
        rays = std::make_unique<KeyframeRays>(dataset, moved, config.sensor, config.scans);
      }
      writeMap(submap_directory, submaps, result.poses, rays.get(), config.region, output + "/map");
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

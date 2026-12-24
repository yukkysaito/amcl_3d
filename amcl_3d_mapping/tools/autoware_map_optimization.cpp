// Optimizes the submaps written by autoware_mapping against the odometry and the GNSS of the
// dataset (mapping::optimizeSubmaps), writes the map at the optimized poses and compares the
// keyframes with the bag's localization. With reference_map, updates that map instead: the
// submaps are aligned to it (mapping::MapMatcher), and the changes the dataset's scans see
// (mapping::MapChangeDetector) are applied to its tiles. With moving, what moved through the new
// map (seen through by the scans at the other keyframes) is left out of it.
//
//   autoware_map_optimization <dataset_dir> <submap_dir> <output_dir> [key=value ...]
//
//   gnss=true            use /sensing/gnss/pose_with_covariance (gnss_*.csv of the dataset)
//   gravity=true         use the IMU (imu_*.csv) and the wheel speed (velocity_*.csv)
//   loops=true           close loops (mapping::LoopDetector)
//   backend=cpu          cpu | cuda (the alignments of the loops and to the reference map)
//   anchor=true          hold the first submap at its pose (default false with reference_map)
//   reference_map=       an Autoware map directory to update (written to <output_dir>/map)
//   moving=false         remove moving objects from the new map (mapping::MapChangeDetector)
//   region=500           [m] the update and moving run region by region (mapping::detectByRegion)
//   sensor=0,0,2         [m] the rays' origin in the base frame (the LiDARs'), for the update
//                        and moving
//   scans=autoware       autoware | dense | raw: the scans of the rays (dense: the concatenated
//                        clouds, scans_dense/; raw: the LiDAR sweeps decoded from the packets,
//                        raw_lidar/, deskewed with the dataset's twists; Autoware's localization
//                        input is sampled down to too few points to tell a surface)
//   bias_sigma=0,0,0     [m] prior deviation of the GNSS offset per axis (0: fixed at bias_mean)
//   bias_mean=0,0,0      [m]
//   height=ellipsoidal   ellipsoidal | geoid: the GNSS heights as measured, or less the geoid
//                        height at each (geoid_model=egm2008-1; autoware_map_database's)
//   map=true             write the tile map (<output_dir>/map)
//
// Writes <output_dir>/submaps.csv (the optimized origins, the layout of the submap directory's)
// and <output_dir>/keyframes.csv (moved with their submaps); with reference_map also
// <output_dir>/map/changes.csv (see mapping::updateTileMap).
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
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "amcl_3d_core/math.hpp"
#include "amcl_3d_mapping/map_change.hpp"
#include "amcl_3d_mapping/submap_optimization.hpp"
#include "amcl_3d_mapping/submap_store.hpp"
#include "autoware_dataset.hpp"
#include "geoid.hpp"
#include "options.hpp"
#include "scan_reader.hpp"
#include "trajectory_metrics.hpp"

using amcl_3d::Pose;
namespace mapping = amcl_3d::mapping;
namespace options = amcl_3d::mapping::options;

namespace
{
struct Config
{
  bool gnss = true;
  bool gravity = true;
  bool loops = true;
  std::string backend = "cpu";
  std::optional<bool> anchor;
  std::string reference_map;
  bool moving = false;
  double region = 500.0;
  Eigen::Vector3d sensor = Eigen::Vector3d(0.0, 0.0, 2.0);
  std::string scans = "autoware";
  Eigen::Vector3d bias_sigma = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias_mean = Eigen::Vector3d::Zero();
  std::string height = "ellipsoidal";
  std::string geoid_model = "egm2008-1";
  bool map = true;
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
    if (key == "gnss") {
      config.gnss = options::parseBool(key, value);
    } else if (key == "gravity") {
      config.gravity = options::parseBool(key, value);
    } else if (key == "loops") {
      config.loops = options::parseBool(key, value);
    } else if (key == "backend") {
      config.backend = options::parseChoice(key, value, {"cpu", "cuda"});
    } else if (key == "anchor") {
      config.anchor = options::parseBool(key, value);
    } else if (key == "reference_map") {
      config.reference_map = value;
    } else if (key == "region") {
      config.region = options::parseDouble(key, value);
    } else if (key == "moving") {
      config.moving = options::parseBool(key, value);
    } else if (key == "scans") {
      config.scans = options::parseChoice(key, value, {"autoware", "dense", "raw"});
    } else if (key == "sensor") {
      config.sensor = options::parseVector(key, value);
    } else if (key == "bias_sigma") {
      config.bias_sigma = options::parseVector(key, value);
    } else if (key == "bias_mean") {
      config.bias_mean = options::parseVector(key, value);
    } else if (key == "height") {
      config.height = options::parseChoice(key, value, {"ellipsoidal", "geoid"});
    } else if (key == "geoid_model") {
      config.geoid_model = value;
    } else if (key == "map") {
      config.map = options::parseBool(key, value);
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
  : keyframes_(keyframes), sensor_(sensor), scans_(dataset, scans == "raw")
  {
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
    const amcl_3d::PointCloud points = scans_(keyframes_[i].stamp);
    mapping::ScanRays rays;
    rays.origin = pose.position + pose.orientation * sensor_;
    rays.points.reserve(points.size());
    for (const auto & p : points) {
      rays.points.push_back(pose.position + pose.orientation * Eigen::Vector3d(p.x, p.y, p.z));
    }
    return rays;
  }

private:
  const std::vector<mapping::Keyframe> & keyframes_;
  Eigen::Vector3d sensor_;
  autoware_dataset::ScanReader scans_;
};

double secondsSince(const std::chrono::steady_clock::time_point & start)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

/// The reference map updated with what the scans at the keyframes see, region by region.
void updateMap(
  const Eigen::Vector3d & origin, const KeyframeRays & rays, const mapping::TileMap & map,
  double region_size, const std::string & output)
{
  const auto start = std::chrono::steady_clock::now();
  const mapping::MapChangeDetector::Params params;
  // the points of the tiles that overlap the box, a tile at a time
  auto points = [&](
                  const Eigen::AlignedBox2d & box,
                  const std::function<void(const std::vector<Eigen::Vector3d> &)> & add) {
    const Eigen::Vector2d center = box.center() + origin.head<2>();
    for (const size_t tile : map.tilesNear(center, 0.5 * box.diagonal().norm())) {
      std::vector<Eigen::Vector3d> points;
      for (const auto & p : map.read(tile)) {
        if (box.contains((p - origin).head<2>())) {
          points.push_back(p - origin);
        }
      }
      add(points);
    }
  };
  const auto changes = mapping::detectByRegion(params, region_size, rays.origins(), points, rays);
  const auto statistics = mapping::updateTileMap(
    map, origin, mapping::MapChangeDetector(params), changes, output, mapping::MapUpdateParams{});
  std::printf(
    "update: %zu voxels removed, %zu added; %zu of %zu tiles updated (%zu new), %zu points "
    "removed, %zu added, %.1f s\n",
    changes.removed.size(), changes.added.size(), statistics.updated_tiles, statistics.tiles,
    statistics.new_tiles, statistics.removed_points, statistics.added_points, secondsSince(start));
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
    auto points = [&](
                    const Eigen::AlignedBox2d & box,
                    const std::function<void(const std::vector<Eigen::Vector3d> &)> & add) {
      for (size_t i = 0; i < submaps.size(); ++i) {
        if (extents[i].intersects(box)) {
          add(pointsOf(i));
        }
      }
    };
    const auto changes =
      mapping::detectByRegion(params, region_size, rays->origins(), points, *rays, false);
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
    const auto dataset = autoware_dataset::load(
      argv[1], autoware_dataset::Odometry::kGyroOdometer,
      autoware_dataset::scanDirectory(argv[1], config.scans));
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
      if (config.height == "geoid") {
        const auto [low, high] =
          mapping::subtractGeoid(argv[1], config.geoid_model, measurements.gnss);
        std::printf("geoid %s: %.3f to %.3f m\n", config.geoid_model.c_str(), low, high);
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
    params.anchor = config.anchor.value_or(config.reference_map.empty());
    params.gravity = config.gravity;
    params.gnss_bias_mean = config.bias_mean;
    params.gnss_bias_sigma = config.bias_sigma;
    const auto backend = config.backend == "cuda" ? mapping::ScanRegistration::Backend::kCuda
                                                  : mapping::ScanRegistration::Backend::kCpu;
    mapping::LoopDetector::Params loop_params;
    loop_params.alignment.registration.backend = backend;
    mapping::LoopDetector detector(submap_directory, submaps, loop_params);
    std::unique_ptr<mapping::TileMap> reference_map;
    std::unique_ptr<mapping::MapMatcher> matcher;
    if (!config.reference_map.empty()) {
      reference_map = std::make_unique<mapping::TileMap>(config.reference_map);
      mapping::MapMatcher::Params match_params;
      match_params.alignment.registration.backend = backend;
      matcher = std::make_unique<mapping::MapMatcher>(
        submap_directory, submaps, origin, *reference_map, match_params);
    }
    mapping::SubmapMeasurements aligned;
    const auto result = mapping::optimizeSubmapsWithAlignments(
      submaps, keyframes, measurements, params, {config.loops ? &detector : nullptr, matcher.get()},
      3, &aligned);
    const auto moved = mapping::moveKeyframes(submaps, result.poses, keyframes);
    const auto & s = result.summary;
    const Eigen::Vector3d alignment = amcl_3d::logMap(result.gravity_alignment) * 180.0 / M_PI;
    std::printf(
      "gravity %zu (inliers %zu)  alignment roll %.2f pitch %.2f deg  loops %zu (inliers %zu)  "
      "map matches %zu (inliers %zu)\n",
      result.gravity_num, result.gravity_inliers, alignment.x(), alignment.y(), result.loop_num,
      result.loop_inliers, result.map_match_num, result.map_match_inliers);
    std::printf(
      "submaps %zu  gnss %zu (inliers %zu)  bias %.3f %.3f %.3f\n"
      "optimization: %d rounds, %d iterations (%s), cost %.1f -> %.1f, %.3f s (solve %.3f s)\n",
      submaps.size(), result.gnss_num, result.gnss_inliers, result.gnss_bias.x(),
      result.gnss_bias.y(), result.gnss_bias.z(), s.rounds, s.iterations,
      mapping::PoseGraph::toString(s.termination), s.initial_cost, s.final_cost, s.total_time,
      s.solve_time);
    printErrors("odometry", keyframes, reference);
    printErrors("optimized", moved, reference);

    {
      std::ofstream file(output + "/submaps.csv");
      for (size_t i = 0; i < submaps.size(); ++i) {
        const auto & m = submaps[i];
        file << m.id << ',' << poseColumns(result.poses[i]) << ',' << m.first_stamp << ','
             << m.last_stamp << ',' << m.keyframe_num << ',' << m.point_num << '\n';
      }
      options::checkWritten(file, output + "/submaps.csv");
      std::ofstream keyframe_file(output + "/keyframes.csv");
      for (const auto & k : moved) {
        keyframe_file << k.stamp << ',' << k.submap << ',' << poseColumns(k.pose) << '\n';
      }
      options::checkWritten(keyframe_file, output + "/keyframes.csv");
    }
    if (config.map) {
      if (reference_map) {
        // only the keyframes of the submaps held to the map (by a match within 0.3 m and 0.01 rad
        // of the optimized pose): the others rest on the odometry alone, and a drive off the map
        // would write its points where they are not
        std::set<int> held;
        for (const auto & m : aligned.map_matches) {
          const Pose & pose = result.poses[m.submap];
          if (
            (pose.position - m.pose.position).norm() <= 0.3 &&
            pose.orientation.angularDistance(m.pose.orientation) <= 0.01) {
            held.insert(submaps[m.submap].id);
          }
        }
        std::vector<mapping::Keyframe> used;
        std::copy_if(moved.begin(), moved.end(), std::back_inserter(used), [&](const auto & k) {
          return held.count(k.submap) > 0;
        });
        if (used.empty()) {
          throw std::runtime_error("no submap is aligned to the reference map: not updated");
        }
        std::printf(
          "update from the %zu keyframes of the %zu submaps held to the map\n", used.size(),
          held.size());
        const KeyframeRays rays(dataset, used, config.sensor, config.scans);
        updateMap(origin, rays, *reference_map, config.region, output + "/map");
      } else {
        std::unique_ptr<KeyframeRays> rays;
        if (config.moving) {
          rays = std::make_unique<KeyframeRays>(dataset, moved, config.sensor, config.scans);
        }
        writeMap(
          submap_directory, submaps, result.poses, rays.get(), config.region, output + "/map");
      }
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

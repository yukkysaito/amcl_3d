// A map of many drives, kept up to date as drives are added (mapping::MapDatabase): each drive's
// submaps (autoware_mapping) added with its GNSS and gravity, its loops to the earlier drives
// found, all the drives optimized from where they were, and the tiles that changed rewritten.
//
//   autoware_map_database <database_dir> add <submap_dir> [key=value ...]
//   autoware_map_database <database_dir> map
//   autoware_map_database <database_dir> freeze [update=true]
//   autoware_map_database <database_dir> reference <map_dir>
//   autoware_map_database <database_dir> preview [voxel=0.5]
//   autoware_map_database <database_dir> optimize [bias_sigma=... bias_mean=... map=true]
//   autoware_map_database <database_dir> remove <name> [map=true]
//
// add optimizes the session and the submaps within local_radius of it, the others held;
// optimize frees all the submaps, the GNSS offset and the accelerometer's alignment. freeze writes
// the map, then finalizes it: its submaps and tiles never change again, and the drives added
// after it are joined to it, the GNSS offset estimated against it (mapping::MapDatabase);
// freeze update=true also rewrites its tiles that the drives added since reach (what changed).
// reference, before the first drive: a finalized map that the database did not build (e.g.
// Autoware's tile map, in the same map frame), to which each drive added is aligned; the
// database writes only the tiles beyond it. preview writes the map, the reference map and what
// the drives saw through, thinned to a voxel each, for a viewer (<database_dir>/preview/). remove
// takes a drive not finalized out of the database (e.g. one that went wrong), optimizes the
// others as optimize does and rewrites the tiles it was in; its submap directory is left, so it
// can be added again.
// Long steps print "progress <fraction> <stage>" lines.
//
//   name=                the session's name (default: the submap directory's parent's name)
//   dataset=             the drive's dataset (extract_autoware_dataset.py): its GNSS, IMU and
//                        wheel speed, and its localization to compare with; none: the odometry
//                        and the loops alone
//   gnss=true gravity=true
//   bias_sigma=0,0,0     [m] prior deviation of the GNSS offset per axis (0: fixed at bias_mean)
//   bias_mean=0,0,0      [m] GNSS heights are ellipsoidal, a map's orthometric, and the GNSS
//                        positions alone define the map frame: with height=ellipsoidal, e.g.
//                        0,0,<the geoid height> (one value for the whole map); with height=geoid,
//                        the model's offset from the map's datum (usually 0). The first add sets
//                        the database's; optimize keeps it unless given
//   height=ellipsoidal   ellipsoidal | geoid: the GNSS heights as measured, or less the geoid
//                        height at each (geoid_model=egm2008-1, GeographicLib's; the dataset's
//                        receiver fixes, navsat_*.csv); the same for all the drives of a database
//   scans=none           none | autoware | dense | raw: the dataset's scans whose rays leave out
//                        what they see through (what moved, what went away since the earlier
//                        drives): Autoware's localization input, the concatenated clouds
//                        (scans_dense/) or the decoded LiDAR sweeps (raw_lidar/, deskewed)
//   sensor=0,0,2         [m] the rays' origin in the base frame (the LiDARs')
//   backend=cpu          cpu | cuda (the loops' alignments)
//   map=true             rewrite the tiles that changed (<database_dir>/map)
//
// Prints the loops found, the optimization, the time of each step and, with a dataset, the
// session's keyframes against its localization.
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include "amcl_3d_mapping/map_database.hpp"
#include "autoware_dataset.hpp"
#include "geoid.hpp"
#include "options.hpp"
#include "scan_reader.hpp"

using namespace amcl_3d;

namespace
{
struct Config
{
  std::string name;
  std::string dataset;
  bool gnss = true;
  bool gravity = true;
  Eigen::Vector3d bias_sigma = Eigen::Vector3d::Zero();
  std::optional<Eigen::Vector3d> bias_mean;  // add: 0 by default; optimize: the database's
  std::string height = "ellipsoidal";
  std::string geoid_model = "egm2008-1";
  std::string scans = "none";
  Eigen::Vector3d sensor = Eigen::Vector3d(0.0, 0.0, 2.0);
  std::string backend = "cpu";
  bool map = true;
};

/// The options of argv[first...]; those of `command` only (optimize: backend, bias_*, map).
Config parseConfig(int argc, char ** argv, int first, const std::string & command)
{
  namespace options = mapping::options;
  Config config;
  for (int i = first; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto eq = arg.find('=');
    if (eq == std::string::npos) {
      throw std::invalid_argument("expected key=value: " + arg);
    }
    const std::string key = arg.substr(0, eq);
    const std::string value = arg.substr(eq + 1);
    if (
      command == "optimize" && key != "backend" && key != "bias_sigma" && key != "bias_mean" &&
      key != "map") {
      throw std::invalid_argument("not an option of optimize: " + key);
    }
    if (key == "name") {
      config.name = value;
    } else if (key == "dataset") {
      config.dataset = value;
    } else if (key == "gnss") {
      config.gnss = options::parseBool(key, value);
    } else if (key == "gravity") {
      config.gravity = options::parseBool(key, value);
    } else if (key == "bias_sigma") {
      config.bias_sigma = options::parseVector(key, value);
    } else if (key == "bias_mean") {
      config.bias_mean = options::parseVector(key, value);
    } else if (key == "height") {
      config.height = options::parseChoice(key, value, {"ellipsoidal", "geoid"});
    } else if (key == "geoid_model") {
      config.geoid_model = value;
    } else if (key == "scans") {
      config.scans = options::parseChoice(key, value, {"none", "autoware", "dense", "raw"});
    } else if (key == "sensor") {
      config.sensor = options::parseVector(key, value);
    } else if (key == "backend") {
      config.backend = options::parseChoice(key, value, {"cpu", "cuda"});
    } else if (key == "map") {
      config.map = options::parseBool(key, value);
    } else {
      throw std::invalid_argument("unknown option: " + key);
    }
  }
  return config;
}

mapping::MapDatabase::Params databaseParams(const Config & config)
{
  mapping::MapDatabase::Params params;
  params.optimization.gnss_bias_mean = config.bias_mean.value_or(Eigen::Vector3d::Zero());
  params.optimization.gnss_bias_sigma = config.bias_sigma;
  const auto backend = config.backend == "cuda" ? mapping::ScanRegistration::Backend::kCuda
                                                : mapping::ScanRegistration::Backend::kCpu;
  params.loops.alignment.registration.backend = backend;
  params.matching.alignment.registration.backend = backend;
  return params;
}

void printOptimization(
  const mapping::MapDatabase & database, const mapping::SubmapOptimizationResult & r)
{
  std::printf(
    "optimization of %zu submaps: %d iterations (%s), cost %.1f -> %.1f, loops %zu (inliers "
    "%zu), bias %.3f %.3f %.3f, %.2f s\n",
    database.poses().size(), r.summary.iterations,
    mapping::PoseGraph::toString(r.summary.termination), r.summary.initial_cost,
    r.summary.final_cost, r.loop_num, r.loop_inliers, r.gnss_bias.x(), r.gnss_bias.y(),
    r.gnss_bias.z(), r.summary.total_time);
}

void printMap(mapping::MapDatabase & database)
{
  const auto map = database.writeMap();
  std::printf(
    "map: %zu submaps new or moved, %zu tiles rewritten (%zu points), %.1f s\n", map.moved_submaps,
    map.tiles.tile_num, map.tiles.point_num, map.seconds);
}

/// The points of a tile map, one per voxel (the first), relative to `origin`, as float32 x, y, z
/// to `path`. Returns the points written.
size_t writePreview(
  const mapping::TileMap & map, const Eigen::Vector3d & origin, double voxel,
  const std::string & path, const std::string & stage)
{
  std::ofstream out(path, std::ios::binary);
  std::unordered_set<uint64_t> seen;
  size_t written = 0;
  for (size_t t = 0; t < map.tiles().size(); ++t) {
    if (t % 100 == 0) {
      std::printf(
        "progress %.3f %s\n", static_cast<double>(t) / static_cast<double>(map.tiles().size()),
        stage.c_str());
      std::fflush(stdout);
    }
    for (const auto & p : map.read(t)) {
      const Eigen::Vector3d relative = p - origin;
      const Eigen::Array3d cell = (relative / voxel).array().floor() + (1 << 20);
      if ((cell < 0.0).any() || (cell >= (1 << 21)).any()) {
        continue;  // beyond 2^20 voxels of the origin
      }
      const auto key = static_cast<uint64_t>(cell.x()) << 42 |
                       static_cast<uint64_t>(cell.y()) << 21 | static_cast<uint64_t>(cell.z());
      if (seen.insert(key).second) {
        const Eigen::Vector3f point = relative.cast<float>();
        out.write(reinterpret_cast<const char *>(point.data()), 3 * sizeof(float));
        ++written;
      }
    }
  }
  if (!out) {
    throw std::runtime_error("cannot write " + path);
  }
  return written;
}

/// The preview of the database (for a viewer) in <database_dir>/preview/: map.bin, the written
/// map's points; reference.bin, the reference map's; both one per voxel, float32 x, y, z relative
/// to map_origin.csv; removed.bin, the centres of the voxels the sessions saw through, the same.
void writePreviews(
  const mapping::MapDatabase & database, const std::string & directory, double voxel)
{
  const std::string preview = directory + "/preview";
  std::filesystem::create_directories(preview);
  if (!std::filesystem::exists(directory + "/map/pointcloud_map_metadata.yaml")) {
    throw std::runtime_error("no map written yet (map)");
  }
  const size_t map_points = writePreview(
    mapping::TileMap(directory + "/map"), database.origin(), voxel, preview + "/map.bin",
    "the map's preview");
  size_t reference_points = 0;
  std::filesystem::remove(preview + "/reference.bin");
  if (database.referenceMap() != nullptr) {
    reference_points = writePreview(
      *database.referenceMap(), database.origin(), voxel, preview + "/reference.bin",
      "the reference map's preview");
  }
  std::ofstream removed(preview + "/removed.bin", std::ios::binary);
  size_t removed_num = 0;
  database.forEachRemovedVoxel([&](size_t, const Eigen::Vector3d & centre) {
    const Eigen::Vector3f point = centre.cast<float>();
    removed.write(reinterpret_cast<const char *>(point.data()), 3 * sizeof(float));
    ++removed_num;
  });
  if (!removed) {
    throw std::runtime_error("cannot write " + preview + "/removed.bin");
  }
  std::printf(
    "preview: %zu map points, %zu reference points, %zu voxels seen through (%.2f m voxels)\n",
    map_points, reference_points, removed_num, voxel);
}

double median(std::vector<double> values)
{
  if (values.empty()) {
    return 0.0;
  }
  std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
  return values[values.size() / 2];
}

/// The session's keyframes (the last session's, moved with its submaps) against the dataset's
/// localization (in the database's frame), also written per keyframe to
/// <database_dir>/sessions/<name>/localization_errors.csv: stamp [ns], horizontal, vertical [m]
/// (signed: the keyframe's height less the localization's).
void printErrors(
  const std::string & database_directory, size_t session, const std::string & name,
  const autoware_dataset::Dataset & dataset, const Eigen::Vector3d & origin)
{
  std::vector<double> horizontal, vertical;
  std::ofstream errors(database_directory + "/sessions/" + name + "/localization_errors.csv");
  std::ifstream file(database_directory + "/keyframes.csv");
  std::string line;
  while (std::getline(file, line)) {
    std::stringstream stream(line);
    std::vector<double> v;
    std::string field;
    while (std::getline(stream, field, ',')) {
      v.push_back(std::stod(field));
    }
    if (v.size() < 10 || static_cast<size_t>(v[0]) != session) {
      continue;
    }
    const auto stamp = static_cast<int64_t>(v[1]);
    if (!dataset.ground_truth.covers(stamp)) {
      continue;
    }
    const Eigen::Vector3d truth = dataset.ground_truth.at(stamp).position + dataset.origin - origin;
    const Eigen::Vector3d error = Eigen::Vector3d(v[3], v[4], v[5]) - truth;
    horizontal.push_back(error.head<2>().norm());
    vertical.push_back(std::abs(error.z()));
    errors << stamp << ',' << horizontal.back() << ',' << error.z() << '\n';
  }
  std::printf(
    "the session against its localization: horizontal median %.3f m, vertical median %.3f m "
    "(%zu keyframes)\n",
    median(horizontal), median(vertical), horizontal.size());
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: autoware_map_database <database_dir> add <submap_dir> [key=value ...]\n"
                 "       autoware_map_database <database_dir> map\n"
                 "       autoware_map_database <database_dir> freeze [update=true]\n"
                 "       autoware_map_database <database_dir> reference <map_dir>\n"
                 "       autoware_map_database <database_dir> preview [voxel=0.5]\n"
                 "       autoware_map_database <database_dir> optimize [key=value ...]\n"
                 "       autoware_map_database <database_dir> remove <name> [map=true]\n";
    return 1;
  }
  try {
    const std::string database_directory = argv[1];
    const std::string command = argv[2];
    if (command == "map") {
      if (argc > 3) {
        throw std::invalid_argument("map takes no option");
      }
      mapping::MapDatabase database(database_directory, databaseParams(Config{}));
      printMap(database);
      return 0;
    }
    if (command == "freeze") {
      const std::string option = argc > 3 ? argv[3] : "";
      if (argc > 4 || (!option.empty() && option != "update=true" && option != "update=false")) {
        throw std::invalid_argument("freeze takes update=true|false only");
      }
      mapping::MapDatabase database(database_directory, databaseParams(Config{}));
      const auto map = database.freeze(option == "update=true");
      std::printf(
        "map: %zu submaps new or moved, %zu tiles rewritten (%zu frozen ones updated); %zu "
        "sessions frozen\n",
        map.moved_submaps, map.tiles.tile_num, map.updated_tiles, database.frozenNum());
      return 0;
    }
    if (command == "preview") {
      double voxel = 0.5;
      for (int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg.rfind("voxel=", 0) != 0) {
          throw std::invalid_argument("preview takes voxel= only");
        }
        voxel = std::stod(arg.substr(6));
        if (!(voxel > 0.0)) {
          throw std::invalid_argument("voxel must be positive");
        }
      }
      const mapping::MapDatabase database(database_directory, databaseParams(Config{}));
      writePreviews(database, database_directory, voxel);
      return 0;
    }
    if (command == "reference") {
      if (argc != 4) {
        throw std::invalid_argument("reference takes the map's directory");
      }
      mapping::MapDatabase database(database_directory, databaseParams(Config{}));
      database.setReference(argv[3]);
      std::printf("reference map: %s\n", argv[3]);
      return 0;
    }
    if (command == "optimize") {
      const Config config = parseConfig(argc, argv, 3, command);
      mapping::MapDatabase database(database_directory, databaseParams(config));
      printOptimization(database, database.optimizeAll(config.bias_mean));
      if (config.map) {
        printMap(database);
      }
      return 0;
    }
    if (command == "remove") {
      const std::string option = argc > 4 ? argv[4] : "";
      if (
        argc < 4 || argc > 5 ||
        (!option.empty() && option != "map=true" && option != "map=false")) {
        throw std::invalid_argument("remove takes the drive's name, then map=true|false only");
      }
      mapping::MapDatabase database(database_directory, databaseParams(Config{}));
      const size_t before = database.poses().size();
      const auto r = database.remove(argv[3]);
      std::printf(
        "removed %s: %zu submaps; %zu sessions left\n", argv[3], before - database.poses().size(),
        database.sessionNum());
      if (database.frozenNum() < database.sessionNum()) {
        printOptimization(database, r);
      }
      if (option != "map=false") {
        printMap(database);
      }
      return 0;
    }
    if (command != "add" || argc < 4) {
      throw std::invalid_argument(
        "expected add <submap_dir>, optimize, remove <name>, map, freeze, reference <map_dir> or "
        "preview");
    }
    const std::string submap_directory = argv[3];
    const Config config = parseConfig(argc, argv, 4, command);
    mapping::MapDatabase database(database_directory, databaseParams(config));

    mapping::MapDatabase::SessionInput input;
    // by default the name of the submap directory's parent (the drive's output directory)
    std::filesystem::path submap_path = std::filesystem::absolute(submap_directory);
    if (!submap_path.has_filename()) {
      submap_path = submap_path.parent_path();  // a trailing separator
    }
    input.name = config.name.empty() ? submap_path.parent_path().filename().string() : config.name;
    input.directory = submap_directory;
    input.gnss_height = config.height == "geoid" ? "geoid " + config.geoid_model : "ellipsoidal";
    std::unique_ptr<autoware_dataset::Dataset> dataset;
    if (!config.dataset.empty()) {
      dataset = std::make_unique<autoware_dataset::Dataset>(autoware_dataset::load(
        config.dataset, autoware_dataset::Odometry::kGyroOdometer,
        autoware_dataset::scanDirectory(config.dataset, config.scans)));
      Eigen::Vector3d origin;
      const auto submaps = mapping::readSubmaps(submap_directory, &origin);
      // GNSS in the submap directory's frame
      const Eigen::Vector3d shift = dataset->origin - origin;
      if (config.gnss) {
        for (const auto & [stamp, g] : dataset->gnss) {
          mapping::GnssMeasurement m;
          m.stamp = stamp;
          m.position = g.pose.position + shift;
          m.covariance = g.covariance.topLeftCorner<3, 3>();
          input.gnss.push_back(m);
        }
        if (config.height == "geoid") {
          const auto [low, high] =
            mapping::subtractGeoid(config.dataset, config.geoid_model, input.gnss);
          std::printf("geoid %s: %.3f to %.3f m\n", config.geoid_model.c_str(), low, high);
        }
      }
      if (config.gravity) {
        std::vector<mapping::ImuSample> imu;
        for (const auto & row : autoware_dataset::loadRows(config.dataset, "imu")) {
          imu.push_back(
            {row.stamp, Eigen::Vector3d(row.values[0], row.values[1], row.values[2]),
             Eigen::Vector3d(row.values[3], row.values[4], row.values[5])});
        }
        std::vector<mapping::SpeedSample> speed;
        for (const auto & row : autoware_dataset::loadRows(config.dataset, "velocity")) {
          speed.push_back({row.stamp, row.values[0]});
        }
        input.gravity =
          mapping::measureGravity(submaps, mapping::readKeyframes(submap_directory), imu, speed);
      }
    }

    std::unique_ptr<autoware_dataset::ScanReader> scans;
    if (config.scans != "none") {
      if (!dataset) {
        throw std::invalid_argument("scans need a dataset");
      }
      scans = std::make_unique<autoware_dataset::ScanReader>(*dataset, config.scans == "raw");
      const auto keyframes = mapping::readKeyframes(submap_directory);
      input.scans = [&scans, keyframes](size_t i) {
        std::vector<Eigen::Vector3d> points;
        for (const auto & p : (*scans)(keyframes[i].stamp)) {
          points.emplace_back(p.x, p.y, p.z);
        }
        return points;
      };
      input.sensor = config.sensor;
    }
    const auto added = database.add(input);
    const auto & r = added.optimization;
    const auto & s = r.summary;
    std::printf(
      "session %s (%zu of the map): %zu submaps, %zu gnss, %zu gravity\n"
      "loops: %zu found for the session (%zu to other sessions), %zu in the map (inliers %zu), "
      "%.1f s\n"
      "optimization of %zu of the %zu submaps: %d iterations (%s), cost %.1f -> %.1f, bias %.3f "
      "%.3f %.3f, %.2f s\n",
      input.name.c_str(), database.sessionNum(), added.submap_num, input.gnss.size(),
      input.gravity.size(), added.loop_num, added.cross_loops, r.loop_num, r.loop_inliers,
      added.loop_seconds, added.free_num, database.poses().size(), s.iterations,
      mapping::PoseGraph::toString(s.termination), s.initial_cost, s.final_cost, r.gnss_bias.x(),
      r.gnss_bias.y(), r.gnss_bias.z(), added.optimization_seconds);
    if (database.hasReference()) {
      std::printf(
        "reference map: %zu of the session's submaps aligned to it (inliers %zu of all %zu), %.1f "
        "s\n",
        added.map_matches, r.map_match_inliers, r.map_match_num, added.matching_seconds);
    }
    if (input.scans) {
      std::printf("seen through: %zu voxels, %.1f s\n", added.removed_voxels, added.change_seconds);
    }
    if (dataset) {
      printErrors(
        database_directory, database.sessionNum() - 1, input.name, *dataset, database.origin());
    }
    if (config.map) {
      printMap(database);
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

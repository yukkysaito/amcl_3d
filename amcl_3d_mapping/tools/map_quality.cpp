// How sharp a map is, without a ground truth (mapping::measureMapQuality): the thickness of its
// walls (the error across them) and of its ground (the error in height), and, for a map database,
// of each drive's alone and the offsets between two drives' surfaces where both saw them.
//
//   map_quality <map> [key=value ...]
//
//   <map>: a map database (sessions.csv: per drive), a submap directory (submaps.csv: the
//   submaps at their poses there) or a tile map (pointcloud_map_metadata.yaml, e.g. Autoware's).
//   The submaps' points are their voxel centroids (SubmapWriter), moving objects included.
//
//   voxel=1.0     [m] the voxels measured
//   threads=8
//   poses=        a submap directory's submaps at these poses (id, x, y, z, qx, qy, qz, qw), not at
//                 those of submaps.csv (e.g. after loop closure)
//   csv=          also write the summary: scope,name,surface,num,median,p90 (scope all, drive or
//                 pair; name the drive's, or the two drives' joined by "+")
//
// Prints the number of surface voxels, the median and the 90th percentile of their thickness [m].
#include <unistd.h>
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "amcl_3d_mapping/map_database.hpp"
#include "amcl_3d_mapping/map_quality.hpp"
#include "amcl_3d_mapping/submap_store.hpp"
#include "amcl_3d_mapping/tile_map.hpp"
#include "options.hpp"

namespace fs = std::filesystem;
using amcl_3d::Pose;
namespace mapping = amcl_3d::mapping;

namespace
{
struct Config
{
  mapping::MapQualityParams quality;
  size_t threads = 8;
  std::string poses;
  std::string csv;
};

Config parseConfig(int argc, char ** argv)
{
  Config config;
  for (int i = 2; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto eq = arg.find('=');
    if (eq == std::string::npos) {
      throw std::invalid_argument("expected key=value: " + arg);
    }
    const std::string key = arg.substr(0, eq);
    const std::string value = arg.substr(eq + 1);
    if (key == "voxel") {
      config.quality.voxel_size = mapping::options::parseDouble(key, value);
      if (!(config.quality.voxel_size > 0.0)) {
        throw std::invalid_argument("voxel must be positive");
      }
    } else if (key == "threads") {
      config.threads = mapping::options::parseCount(key, value);
    } else if (key == "poses") {
      config.poses = value;
    } else if (key == "csv") {
      config.csv = value;
    } else {
      throw std::invalid_argument("unknown option: " + key);
    }
  }
  return config;
}

/// The points of a map in columns of kBlock x kBlock m (whole voxels), through a file per column:
/// the memory is bounded by a column, not by the map.
class Columns
{
public:
  static constexpr double kBlock = 50.0;  // [m]

  explicit Columns(double voxel_size)
  : size_(std::ceil(kBlock / voxel_size) * voxel_size),
    directory_(fs::temp_directory_path() / ("map_quality_" + std::to_string(::getpid())))
  {
    fs::create_directories(directory_);
  }
  ~Columns()
  {
    std::error_code ignored;
    fs::remove_all(directory_, ignored);
  }

  void add(const Eigen::Vector3f & point, uint16_t source)
  {
    const std::pair<int, int> key{
      static_cast<int>(std::floor(point.x() / size_)),
      static_cast<int>(std::floor(point.y() / size_))};
    auto & buffer = buffers_[key];
    buffer.push_back({point, source});
    if (buffer.size() >= 100000) {
      flush(key, &buffer);
    }
  }

  /// Calls measure(points, sources) per column.
  template <typename Measure>
  void forEach(const Measure & measure)
  {
    for (auto & [key, buffer] : buffers_) {
      flush(key, &buffer);
    }
    for (const auto & [key, buffer] : buffers_) {
      std::ifstream in(path(key), std::ios::binary);
      std::vector<Eigen::Vector3f> points;
      std::vector<uint16_t> sources;
      Record record;
      while (in.read(reinterpret_cast<char *>(&record), sizeof(record))) {
        points.push_back(record.point);
        sources.push_back(record.source);
      }
      measure(points, sources);
    }
  }

private:
  struct Record
  {
    Eigen::Vector3f point;
    uint16_t source;
  };

  std::string path(const std::pair<int, int> & key) const
  {
    return (directory_ / (std::to_string(key.first) + "_" + std::to_string(key.second) + ".bin"))
      .string();
  }

  void flush(const std::pair<int, int> & key, std::vector<Record> * buffer)
  {
    const std::string file = path(key);
    std::ofstream out(file, std::ios::binary | std::ios::app);
    out.write(
      reinterpret_cast<const char *>(buffer->data()),
      static_cast<std::streamsize>(buffer->size() * sizeof(Record)));
    mapping::options::checkWritten(out, file);
    buffer->clear();
  }

  double size_;
  fs::path directory_;
  std::map<std::pair<int, int>, std::vector<Record>> buffers_;
};

struct Source
{
  std::string name;
  mapping::SubmapDirectory directory;
  std::vector<Pose> poses;  // of its submaps
};

/// A submap directory's submaps at the poses of `path` (id, x, y, z, qx, qy, qz, qw).
std::vector<Pose> readSubmapPoses(
  const std::string & path, const std::vector<mapping::SubmapInfo> & submaps)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot read " + path);
  }
  std::map<int, Pose> by_id;
  std::string line;
  while (std::getline(in, line)) {
    std::vector<double> v;
    std::stringstream stream(line);
    std::string cell;
    while (std::getline(stream, cell, ',')) {
      v.push_back(std::stod(cell));
    }
    if (v.size() < 8) {
      throw std::runtime_error("invalid " + path);
    }
    Pose pose;
    pose.position = Eigen::Vector3d(v[1], v[2], v[3]);
    pose.orientation = Eigen::Quaterniond(v[7], v[4], v[5], v[6]).normalized();
    by_id[static_cast<int>(v[0])] = pose;
  }
  std::vector<Pose> poses;
  for (const auto & submap : submaps) {
    const auto found = by_id.find(submap.id);
    if (found == by_id.end()) {
      throw std::runtime_error(path + ": no pose of submap " + std::to_string(submap.id));
    }
    poses.push_back(found->second);
  }
  return poses;
}

/// The submaps of a map database (a source per drive) or of a submap directory (at `poses`, if
/// given).
std::vector<Source> readSources(const std::string & map, const std::string & poses)
{
  std::vector<Source> sources;
  if (fs::exists(map + "/sessions.csv")) {
    const mapping::MapDatabase database(map, mapping::MapDatabase::Params());
    size_t index = 0;
    const auto directories = database.directories();
    for (size_t s = 0; s < directories.size(); ++s) {
      Source source{database.names()[s], directories[s], {}};
      for (size_t i = 0; i < directories[s].submaps.size(); ++i) {
        source.poses.push_back(database.poses().at(index++));
      }
      sources.push_back(std::move(source));
    }
  } else {
    Eigen::Vector3d origin;
    Source source{fs::path(map).filename().string(), {map, mapping::readSubmaps(map, &origin)}, {}};
    if (poses.empty()) {
      for (const auto & submap : source.directory.submaps) {
        source.poses.push_back(submap.origin);
      }
    } else {
      source.poses = readSubmapPoses(poses, source.directory.submaps);
    }
    sources.push_back(std::move(source));
  }
  if (sources.size() > 65535) {
    throw std::runtime_error("too many drives");
  }
  return sources;
}

void print(const std::string & label, const mapping::SurfaceValues & values)
{
  const auto walls = mapping::summarize(values.walls);
  const auto ground = mapping::summarize(values.ground);
  std::printf(
    "%-32s walls %7zu %7.3f %7.3f   ground %7zu %7.3f %7.3f\n", label.c_str(), walls.num,
    walls.median, walls.p90, ground.num, ground.median, ground.p90);
}

void writeCsv(
  std::ostream & out, const std::string & scope, const std::string & name,
  const mapping::SurfaceValues & values)
{
  for (const auto & [surface, list] :
       {std::pair{"walls", &values.walls}, std::pair{"ground", &values.ground}}) {
    const auto summary = mapping::summarize(*list);
    out << scope << ',' << name << ',' << surface << ',' << summary.num << ',' << summary.median
        << ',' << summary.p90 << '\n';
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "usage: map_quality <map> [voxel=1.0 threads=8 csv=]\n";
    return 2;
  }
  try {
    const std::string map = argv[1];
    const Config config = parseConfig(argc, argv);
    const auto start = std::chrono::steady_clock::now();
    std::vector<std::string> names;
    std::unique_ptr<mapping::MapQuality> quality;
    if (fs::exists(map + "/pointcloud_map_metadata.yaml")) {
      // a tile at a time: its tiles are whole voxels in a frame shifted by a whole tile
      const mapping::TileMap tiles(map);
      if (std::fmod(tiles.tileSize(), config.quality.voxel_size) > 1e-9) {
        throw std::invalid_argument("voxel must divide the tile size");
      }
      names.push_back(fs::path(map).filename().string());
      quality = std::make_unique<mapping::MapQuality>(1);
      std::optional<Eigen::Vector3d> shift;
      for (size_t t = 0; t < tiles.tiles().size(); ++t) {
        const auto read = tiles.read(t);
        if (read.empty()) {
          continue;
        }
        if (!shift) {
          shift = (read.front() / tiles.tileSize()).array().floor() * tiles.tileSize();
        }
        std::vector<Eigen::Vector3f> points;
        points.reserve(read.size());
        for (const auto & p : read) {
          points.push_back((p - *shift).cast<float>());
        }
        mapping::measureMapQuality(points, {}, config.quality, config.threads, quality.get());
      }
    } else {
      if (!config.poses.empty() && !fs::exists(map + "/submaps.csv")) {
        throw std::invalid_argument("poses= is for a submap directory");
      }
      const auto sources = readSources(map, config.poses);
      quality = std::make_unique<mapping::MapQuality>(sources.size());
      Columns columns(config.quality.voxel_size);
      for (size_t s = 0; s < sources.size(); ++s) {
        names.push_back(sources[s].name);
        const auto & directory = sources[s].directory;
        for (size_t i = 0; i < directory.submaps.size(); ++i) {
          const Pose & pose = sources[s].poses[i];
          for (const auto & p :
               mapping::readSubmapPoints(directory.path, directory.submaps[i].id)) {
            columns.add(
              (pose.position + pose.orientation * p.cast<double>()).cast<float>(),
              static_cast<uint16_t>(s));
          }
        }
      }
      columns.forEach([&](const auto & points, const auto & labels) {
        mapping::measureMapQuality(points, labels, config.quality, config.threads, quality.get());
      });
    }
    std::printf("%-32s %-7s %7s %7s %7s\n", "thickness [m]", "", "voxels", "median", "p90");
    print("all", quality->thickness);
    if (names.size() > 1) {
      for (size_t s = 0; s < names.size(); ++s) {
        print(names[s], quality->source_thickness[s]);
      }
      std::printf("offset between drives [m]\n");
      for (size_t a = 0; a < names.size(); ++a) {
        for (size_t b = a + 1; b < names.size(); ++b) {
          const auto & values = quality->pair_offset[quality->pairIndex(a, b)];
          if (!values.walls.empty() || !values.ground.empty()) {
            print(names[a] + " " + names[b], values);
          }
        }
      }
    }
    if (!config.csv.empty()) {
      std::ofstream out(config.csv);
      out << "scope,name,surface,num,median,p90\n";
      writeCsv(out, "all", "", quality->thickness);
      for (size_t s = 0; s < names.size(); ++s) {
        writeCsv(out, "drive", names[s], quality->source_thickness[s]);
      }
      for (size_t a = 0; a < names.size(); ++a) {
        for (size_t b = a + 1; b < names.size(); ++b) {
          writeCsv(
            out, "pair", names[a] + "+" + names[b], quality->pair_offset[quality->pairIndex(a, b)]);
        }
      }
      mapping::options::checkWritten(out, config.csv);
    }
    std::printf(
      "%.1f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
  } catch (const std::exception & e) {
    std::cerr << "map_quality: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

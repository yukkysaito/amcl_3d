// How sharp a map database is, without a ground truth (mapping::measureMapQuality): the thickness
// of its walls (the error across them) and of its ground (the error in height), of all the drives
// together and of each one alone, and the offsets between two drives' surfaces where both saw them:
// a drive that does not fit the others shows there.
//
//   map_quality <map_database> [voxel=1.0 threads=8]
//
// The submaps' points are their voxel centroids (SubmapWriter), at the database's poses, moving
// objects included. Prints the number of surface voxels, the median and the 90th percentile of
// their thickness [m].
#include <unistd.h>
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "amcl_3d_mapping/map_database.hpp"
#include "amcl_3d_mapping/map_quality.hpp"
#include "amcl_3d_mapping/submap_store.hpp"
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

void print(const std::string & label, const mapping::SurfaceValues & values)
{
  const auto walls = mapping::summarize(values.walls);
  const auto ground = mapping::summarize(values.ground);
  std::printf(
    "%-32s walls %7zu %7.3f %7.3f   ground %7zu %7.3f %7.3f\n", label.c_str(), walls.num,
    walls.median, walls.p90, ground.num, ground.median, ground.p90);
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "usage: map_quality <map_database> [voxel=1.0 threads=8]\n";
    return 2;
  }
  try {
    const std::string map = argv[1];
    const Config config = parseConfig(argc, argv);
    const auto start = std::chrono::steady_clock::now();
    if (!fs::exists(map + "/sessions.csv")) {
      throw std::invalid_argument(map + ": not a map database (no sessions.csv)");
    }
    const mapping::MapDatabase database(map, mapping::MapDatabase::Params());
    const auto & names = database.names();
    const auto directories = database.directories();
    if (directories.size() > 65535) {
      throw std::runtime_error("too many drives");
    }
    mapping::MapQuality quality(directories.size());
    Columns columns(config.quality.voxel_size);
    size_t index = 0;  // in database.poses()
    for (size_t s = 0; s < directories.size(); ++s) {
      for (const auto & submap : directories[s].submaps) {
        const Pose & pose = database.poses().at(index++);
        for (const auto & p : mapping::readSubmapPoints(directories[s].path, submap.id)) {
          columns.add(
            (pose.position + pose.orientation * p.cast<double>()).cast<float>(),
            static_cast<uint16_t>(s));
        }
      }
    }
    columns.forEach([&](const auto & points, const auto & sources) {
      mapping::measureMapQuality(points, sources, config.quality, config.threads, &quality);
    });
    std::printf("%-32s %-7s %7s %7s %7s\n", "thickness [m]", "", "voxels", "median", "p90");
    print("all", quality.thickness);
    if (names.size() > 1) {
      for (size_t s = 0; s < names.size(); ++s) {
        print(names[s], quality.source_thickness[s]);
      }
      std::printf("offset between drives [m]\n");
      for (size_t a = 0; a < names.size(); ++a) {
        for (size_t b = a + 1; b < names.size(); ++b) {
          const auto & values = quality.pair_offset[quality.pairIndex(a, b)];
          if (!values.walls.empty() || !values.ground.empty()) {
            print(names[a] + " " + names[b], values);
          }
        }
      }
    }
    std::printf(
      "%.1f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
  } catch (const std::exception & e) {
    std::cerr << "map_quality: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

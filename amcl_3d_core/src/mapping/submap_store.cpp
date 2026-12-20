#include "amcl_3d_core/mapping/submap_store.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace fs = std::filesystem;

namespace
{
std::string submapPath(const std::string & directory, int id)
{
  std::ostringstream name;
  name << directory << "/submaps/" << std::setw(6) << std::setfill('0') << id << ".bin";
  return name.str();
}

std::string poseColumns(const Pose & pose)
{
  std::ostringstream row;
  row << std::setprecision(10) << pose.position.x() << ',' << pose.position.y() << ','
      << pose.position.z() << ',' << pose.orientation.x() << ',' << pose.orientation.y() << ','
      << pose.orientation.z() << ',' << pose.orientation.w();
  return row.str();
}

std::vector<std::string> splitRow(const std::string & line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) {
    fields.push_back(field);
  }
  return fields;
}

void writeFloats(const std::string & path, const std::vector<float> & values, bool append)
{
  std::ofstream file(path, std::ios::binary | (append ? std::ios::app : std::ios::trunc));
  file.write(
    reinterpret_cast<const char *>(values.data()),
    static_cast<std::streamsize>(values.size() * sizeof(float)));
  if (!file) {
    throw std::runtime_error("cannot write " + path);
  }
}

std::vector<float> readFloats(const std::string & path)
{
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file) {
    throw std::runtime_error("cannot read " + path);
  }
  const auto bytes = static_cast<size_t>(file.tellg());
  std::vector<float> values(bytes / sizeof(float));
  file.seekg(0);
  file.read(reinterpret_cast<char *>(values.data()), static_cast<std::streamsize>(bytes));
  return values;
}

/// Sum of the points of a voxel (zero initialized, unlike a default Eigen vector).
struct VoxelSum
{
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  uint32_t count = 0;
};

struct VoxelHash
{
  size_t operator()(const Eigen::Vector3i & v) const
  {
    return static_cast<size_t>(
      (static_cast<int64_t>(v.x()) * 73856093) ^ (static_cast<int64_t>(v.y()) * 19349669) ^
      (static_cast<int64_t>(v.z()) * 83492791));
  }
};
}  // namespace

size_t SubmapWriter::Hash::operator()(const Eigen::Vector3i & v) const { return VoxelHash{}(v); }

SubmapWriter::SubmapWriter(
  const Params & params, const std::string & directory, const Eigen::Vector3d & origin)
: params_(params), directory_(directory)
{
  if (
    !(params.length > 0.0) || !(params.voxel_size > 0.0) ||
    !(params.max_range > params.min_range)) {
    throw std::invalid_argument("SubmapWriter: invalid parameters");
  }
  fs::create_directories(directory + "/submaps");
  std::ofstream file(directory + "/map_origin.csv");
  file << std::setprecision(12) << origin.x() << ',' << origin.y() << ',' << origin.z() << '\n';
  if (!file) {
    throw std::runtime_error("cannot write " + directory + "/map_origin.csv");
  }
}

SubmapWriter::~SubmapWriter()
{
  if (!finished_) {
    try {
      finish();
    } catch (...) {
    }
  }
}

void SubmapWriter::add(int64_t stamp, const Pose & pose, const PointCloud & scan)
{
  if (open_) {
    length_ += (pose.position - last_pose_.position).norm();
    if (length_ >= params_.length) {
      close();
    }
  }
  if (!open_) {
    open_ = true;
    current_ = SubmapInfo{};
    current_.id = static_cast<int>(submaps_.size());
    current_.origin = pose;
    current_.first_stamp = stamp;
    length_ = 0.0;
  }
  last_pose_ = pose;
  current_.last_stamp = stamp;
  ++current_.keyframe_num;
  keyframe_rows_.push_back(
    std::to_string(stamp) + ',' + std::to_string(current_.id) + ',' + poseColumns(pose));

  // body -> submap frame
  const Eigen::Quaterniond rotation = current_.origin.orientation.conjugate() * pose.orientation;
  const Eigen::Vector3d translation =
    current_.origin.orientation.conjugate() * (pose.position - current_.origin.position);
  const double min2 = params_.min_range * params_.min_range;
  const double max2 = params_.max_range * params_.max_range;
  for (const auto & point : scan.points) {
    const Eigen::Vector3d p(point.x, point.y, point.z);
    const double r2 = p.squaredNorm();
    if (!p.allFinite() || r2 < min2 || r2 > max2) {
      continue;
    }
    const Eigen::Vector3d q = rotation * p + translation;
    Cell & cell = cells_[(q / params_.voxel_size).array().floor().cast<int>()];
    cell.sum += q;
    ++cell.count;
  }
}

void SubmapWriter::close()
{
  std::vector<float> points;
  points.reserve(cells_.size() * 3);
  // sorted voxels: the file does not depend on the hash table's order
  std::vector<std::pair<Eigen::Vector3i, Cell>> sorted(cells_.begin(), cells_.end());
  std::sort(sorted.begin(), sorted.end(), [](const auto & a, const auto & b) {
    return std::lexicographical_compare(
      a.first.data(), a.first.data() + 3, b.first.data(), b.first.data() + 3);
  });
  for (const auto & [voxel, cell] : sorted) {
    const Eigen::Vector3d mean = cell.sum / cell.count;
    points.push_back(static_cast<float>(mean.x()));
    points.push_back(static_cast<float>(mean.y()));
    points.push_back(static_cast<float>(mean.z()));
  }
  writeFloats(submapPath(directory_, current_.id), points, false);
  current_.point_num = points.size() / 3;
  submaps_.push_back(current_);
  cells_.clear();
  open_ = false;
}

void SubmapWriter::finish()
{
  finished_ = true;
  if (open_) {
    close();
  }
  std::ofstream index(directory_ + "/submaps.csv");
  for (const auto & s : submaps_) {
    index << s.id << ',' << poseColumns(s.origin) << ',' << s.first_stamp << ',' << s.last_stamp
          << ',' << s.keyframe_num << ',' << s.point_num << '\n';
  }
  std::ofstream keyframes(directory_ + "/keyframes.csv");
  for (const auto & row : keyframe_rows_) {
    keyframes << row << '\n';
  }
  if (!index || !keyframes) {
    throw std::runtime_error("cannot write the index files of " + directory_);
  }
}

std::vector<SubmapInfo> readSubmaps(const std::string & directory, Eigen::Vector3d * origin)
{
  if (origin != nullptr) {
    std::ifstream file(directory + "/map_origin.csv");
    std::string line;
    if (!std::getline(file, line)) {
      throw std::runtime_error("cannot read " + directory + "/map_origin.csv");
    }
    const auto values = splitRow(line);
    if (values.size() != 3) {
      throw std::runtime_error("malformed " + directory + "/map_origin.csv");
    }
    *origin = Eigen::Vector3d(std::stod(values[0]), std::stod(values[1]), std::stod(values[2]));
  }
  std::ifstream file(directory + "/submaps.csv");
  if (!file) {
    throw std::runtime_error("cannot read " + directory + "/submaps.csv");
  }
  std::vector<SubmapInfo> submaps;
  std::string line;
  while (std::getline(file, line)) {
    const auto v = splitRow(line);
    if (v.size() != 12) {
      throw std::runtime_error("malformed row in " + directory + "/submaps.csv: " + line);
    }
    SubmapInfo s;
    s.id = std::stoi(v[0]);
    s.origin.position = Eigen::Vector3d(std::stod(v[1]), std::stod(v[2]), std::stod(v[3]));
    s.origin.orientation =
      Eigen::Quaterniond(std::stod(v[7]), std::stod(v[4]), std::stod(v[5]), std::stod(v[6]))
        .normalized();
    s.first_stamp = std::stoll(v[8]);  // [ns]: beyond a double's precision
    s.last_stamp = std::stoll(v[9]);
    s.keyframe_num = std::stoul(v[10]);
    s.point_num = std::stoul(v[11]);
    submaps.push_back(s);
  }
  return submaps;
}

std::vector<Keyframe> readKeyframes(const std::string & directory)
{
  std::ifstream file(directory + "/keyframes.csv");
  if (!file) {
    throw std::runtime_error("cannot read " + directory + "/keyframes.csv");
  }
  std::vector<Keyframe> keyframes;
  std::string line;
  while (std::getline(file, line)) {
    const auto v = splitRow(line);
    if (v.size() != 9) {
      throw std::runtime_error("malformed row in " + directory + "/keyframes.csv: " + line);
    }
    Keyframe k;
    k.stamp = std::stoll(v[0]);
    k.submap = std::stoi(v[1]);
    k.pose.position = Eigen::Vector3d(std::stod(v[2]), std::stod(v[3]), std::stod(v[4]));
    k.pose.orientation =
      Eigen::Quaterniond(std::stod(v[8]), std::stod(v[5]), std::stod(v[6]), std::stod(v[7]))
        .normalized();
    keyframes.push_back(k);
  }
  return keyframes;
}

std::vector<Eigen::Vector3f> readSubmapPoints(const std::string & directory, int id)
{
  const std::vector<float> values = readFloats(submapPath(directory, id));
  std::vector<Eigen::Vector3f> points(values.size() / 3);
  for (size_t i = 0; i < points.size(); ++i) {
    points[i] = Eigen::Vector3f(values[i * 3], values[i * 3 + 1], values[i * 3 + 2]);
  }
  return points;
}

TileMapStatistics writeTileMap(
  const std::string & submap_directory, const std::string & output_directory,
  const TileMapParams & params, const std::unordered_map<int, Pose> * poses)
{
  if (!(params.tile_size > 0.0) || !(params.voxel_size > 0.0)) {
    throw std::invalid_argument("writeTileMap: tile_size and voxel_size must be positive");
  }
  Eigen::Vector3d origin;
  const std::vector<SubmapInfo> submaps = readSubmaps(submap_directory, &origin);
  const std::string tile_directory = output_directory + "/pointcloud_map.pcd";
  const std::string scratch = output_directory + "/.tiles";
  fs::create_directories(tile_directory);
  fs::create_directories(scratch);

  // pass 1: the points of every submap, in the map frame, into a file per tile (absolute tile
  // index, so that the tiles align with the map coordinates as Autoware's)
  using TileKey = std::pair<int64_t, int64_t>;
  std::map<TileKey, std::vector<float>> buffers;
  size_t buffered = 0;
  auto flush = [&]() {
    for (auto & [tile, values] : buffers) {
      if (!values.empty()) {
        writeFloats(
          scratch + "/" + std::to_string(tile.first) + "_" + std::to_string(tile.second) + ".bin",
          values, true);
        std::vector<float>().swap(values);  // release: a map has many tiles
      }
    }
    buffered = 0;
  };
  for (const auto & submap : submaps) {
    Pose pose = submap.origin;
    if (poses != nullptr) {
      const auto found = poses->find(submap.id);
      if (found != poses->end()) {
        pose = found->second;
      }
    }
    for (const auto & p : readSubmapPoints(submap_directory, submap.id)) {
      const Eigen::Vector3d q = pose.position + pose.orientation * p.cast<double>();
      const Eigen::Vector3d absolute = q + origin;
      const TileKey tile{
        static_cast<int64_t>(std::floor(absolute.x() / params.tile_size)),
        static_cast<int64_t>(std::floor(absolute.y() / params.tile_size))};
      auto & values = buffers[tile];
      values.push_back(static_cast<float>(q.x()));
      values.push_back(static_cast<float>(q.y()));
      values.push_back(static_cast<float>(q.z()));
      buffered += 3;
    }
    if (buffered > (size_t{64} << 20) / sizeof(float)) {
      flush();
    }
  }
  flush();

  // pass 2: each tile: centroids of its voxels, absolute coordinates, binary PCD
  TileMapStatistics statistics;
  std::ostringstream metadata;
  metadata << "x_resolution: " << params.tile_size << "\ny_resolution: " << params.tile_size
           << '\n';
  for (const auto & [tile, unused] : buffers) {
    static_cast<void>(unused);
    const std::string path =
      scratch + "/" + std::to_string(tile.first) + "_" + std::to_string(tile.second) + ".bin";
    const std::vector<float> values = readFloats(path);
    std::unordered_map<Eigen::Vector3i, VoxelSum, VoxelHash> cells;
    for (size_t i = 0; i + 2 < values.size(); i += 3) {
      const Eigen::Vector3d q(values[i], values[i + 1], values[i + 2]);
      auto & cell = cells[((q + origin) / params.voxel_size).array().floor().cast<int>()];
      cell.sum += q;
      ++cell.count;
    }
    std::vector<Eigen::Vector3i> keys;
    keys.reserve(cells.size());
    for (const auto & entry : cells) {
      keys.push_back(entry.first);
    }
    std::sort(keys.begin(), keys.end(), [](const auto & a, const auto & b) {
      return std::lexicographical_compare(a.data(), a.data() + 3, b.data(), b.data() + 3);
    });
    std::vector<float> points;
    points.reserve(keys.size() * 3);
    for (const auto & key : keys) {
      const auto & cell = cells[key];
      const Eigen::Vector3d absolute = cell.sum / static_cast<double>(cell.count) + origin;
      points.push_back(static_cast<float>(absolute.x()));
      points.push_back(static_cast<float>(absolute.y()));
      points.push_back(static_cast<float>(absolute.z()));
    }
    const auto x = static_cast<int64_t>(std::llround(tile.first * params.tile_size));
    const auto y = static_cast<int64_t>(std::llround(tile.second * params.tile_size));
    const std::string name =
      params.prefix + "_" + std::to_string(x) + "_" + std::to_string(y) + ".pcd";
    std::ofstream file(tile_directory + "/" + name, std::ios::binary);
    file << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n"
         << "TYPE F F F\nCOUNT 1 1 1\nWIDTH " << keys.size() << "\nHEIGHT 1\n"
         << "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << keys.size() << "\nDATA binary\n";
    file.write(
      reinterpret_cast<const char *>(points.data()),
      static_cast<std::streamsize>(points.size() * sizeof(float)));
    if (!file) {
      throw std::runtime_error("cannot write " + tile_directory + "/" + name);
    }
    metadata << name << ": [" << x << ", " << y << "]\n";
    fs::remove(path);
    ++statistics.tile_num;
    statistics.point_num += keys.size();
  }
  fs::remove_all(scratch);
  std::ofstream file(output_directory + "/pointcloud_map_metadata.yaml");
  file << metadata.str();
  if (!file) {
    throw std::runtime_error("cannot write " + output_directory + "/pointcloud_map_metadata.yaml");
  }
  return statistics;
}

}  // namespace mapping
}  // namespace amcl_3d

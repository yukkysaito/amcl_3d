#include "amcl_3d_mapping/submap_store.hpp"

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
#include "amcl_3d_core/pcd_io.hpp"
#include "amcl_3d_mapping/voxel_key.hpp"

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

}  // namespace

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
  const TileMapParams & params, const std::unordered_map<int, Pose> * poses,
  const std::function<bool(const Eigen::Vector3d &)> & keep)
{
  Eigen::Vector3d origin;
  const std::vector<SubmapInfo> submaps = readSubmaps(submap_directory, &origin);
  std::vector<Pose> at;
  for (const auto & submap : submaps) {
    at.push_back(submap.origin);
    if (poses != nullptr) {
      const auto found = poses->find(submap.id);
      if (found != poses->end()) {
        at.back() = found->second;
      }
    }
  }
  std::function<bool(size_t, const Eigen::Vector3d &)> keep_point;
  if (keep) {
    keep_point = [&keep](size_t, const Eigen::Vector3d & p) { return keep(p); };
  }
  return writeTileMap(
    {{submap_directory, submaps}}, at, origin, output_directory, params, nullptr, keep_point);
}

namespace
{
TileIndex tileOf(const Eigen::Vector3d & absolute, double tile_size)
{
  return {
    static_cast<int64_t>(std::floor(absolute.x() / tile_size)),
    static_cast<int64_t>(std::floor(absolute.y() / tile_size))};
}

std::string tileName(const TileIndex & tile, const TileMapParams & params)
{
  return params.prefix + "_" +
         std::to_string(static_cast<int64_t>(std::llround(tile.first * params.tile_size))) + "_" +
         std::to_string(static_cast<int64_t>(std::llround(tile.second * params.tile_size))) +
         ".pcd";
}

/// Whether a submap at `pose` may reach a tile: its origin within `reach` of the tile.
bool reaches(
  const Pose & pose, const Eigen::Vector3d & origin, const TileIndex & tile, double tile_size,
  double reach)
{
  const Eigen::Vector2d p = (pose.position + origin).head<2>();
  const Eigen::Vector2d low(tile.first * tile_size, tile.second * tile_size);
  const Eigen::Vector2d nearest =
    p.cwiseMax(low).cwiseMin(low + Eigen::Vector2d::Constant(tile_size));
  return (p - nearest).norm() <= reach;
}
}  // namespace

std::set<TileIndex> submapTiles(
  const std::string & directory, int id, const Pose & pose, const Eigen::Vector3d & origin,
  double tile_size)
{
  std::set<TileIndex> tiles;
  for (const auto & p : readSubmapPoints(directory, id)) {
    tiles.insert(tileOf(pose.position + pose.orientation * p.cast<double>() + origin, tile_size));
  }
  return tiles;
}

TileMapStatistics writeTileMap(
  const std::vector<SubmapDirectory> & sessions, const std::vector<Pose> & poses,
  const Eigen::Vector3d & origin, const std::string & output_directory,
  const TileMapParams & params, const std::set<TileIndex> * tiles,
  const std::function<bool(size_t, const Eigen::Vector3d &)> & keep)
{
  if (!(params.tile_size > 0.0) || !(params.voxel_size > 0.0)) {
    throw std::invalid_argument("writeTileMap: tile_size and voxel_size must be positive");
  }
  size_t submap_num = 0;
  for (const auto & session : sessions) {
    submap_num += session.submaps.size();
  }
  if (poses.size() != submap_num) {
    throw std::invalid_argument("writeTileMap: a pose per submap expected");
  }
  const std::string tile_directory = output_directory + "/pointcloud_map.pcd";
  const std::string scratch = output_directory + "/.tiles";
  if (tiles == nullptr) {
    fs::remove_all(tile_directory);  // the whole map: no tile of an earlier one stays
  }
  fs::remove_all(scratch);  // left by a run that did not finish: appended to otherwise
  fs::create_directories(tile_directory);
  fs::create_directories(scratch);

  // pass 1: the points of every submap, in the map frame, into a file per tile (absolute tile
  // index, so that the tiles align with the map coordinates as Autoware's)
  std::map<TileIndex, std::vector<float>> buffers;
  if (tiles != nullptr) {
    for (const auto & tile : *tiles) {
      buffers[tile];  // written (or removed) even if no point falls in it
    }
  }
  size_t buffered = 0;
  auto scratchPath = [&](const TileIndex & tile) {
    return scratch + "/" + std::to_string(tile.first) + "_" + std::to_string(tile.second) + ".bin";
  };
  auto flush = [&]() {
    for (auto & [tile, values] : buffers) {
      if (!values.empty()) {
        writeFloats(scratchPath(tile), values, true);
        std::vector<float>().swap(values);  // release: a map has many tiles
      }
    }
    buffered = 0;
  };
  size_t index = 0;
  for (size_t s = 0; s < sessions.size(); ++s) {
    const auto & session = sessions[s];
    for (const auto & submap : session.submaps) {
      const Pose & pose = poses[index++];
      if (tiles != nullptr && std::none_of(tiles->begin(), tiles->end(), [&](const auto & tile) {
            return reaches(pose, origin, tile, params.tile_size, params.submap_reach);
          })) {
        continue;
      }
      for (const auto & p : readSubmapPoints(session.path, submap.id)) {
        const Eigen::Vector3d q = pose.position + pose.orientation * p.cast<double>();
        if (keep && !keep(s, q)) {
          continue;
        }
        const TileIndex tile = tileOf(q + origin, params.tile_size);
        if (tiles != nullptr && tiles->count(tile) == 0) {
          continue;
        }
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
  }
  flush();

  // pass 2: each tile: centroids of its voxels, absolute coordinates, binary PCD
  TileMapStatistics statistics;
  for (const auto & [tile, unused] : buffers) {
    static_cast<void>(unused);
    const std::string path = scratchPath(tile);
    const std::string pcd = tile_directory + "/" + tileName(tile, params);
    if (!fs::exists(path)) {
      fs::remove(pcd);  // a tile to rewrite that no point falls in any more
      continue;
    }
    const std::vector<float> values = readFloats(path);
    std::unordered_map<Eigen::Vector3i, VoxelSum, VoxelKeyHash> cells;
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
    std::vector<Eigen::Vector3d> points;
    points.reserve(keys.size());
    for (const auto & key : keys) {
      const auto & cell = cells[key];
      points.push_back(cell.sum / static_cast<double>(cell.count) + origin);
    }
    writePcd(pcd, points);
    fs::remove(path);
    ++statistics.tile_num;
    statistics.point_num += keys.size();
  }
  fs::remove_all(scratch);

  // the metadata: every tile of the directory
  std::map<TileIndex, std::string> listed;
  for (const auto & entry : fs::directory_iterator(tile_directory)) {
    const std::string name = entry.path().filename().string();
    long long x = 0;
    long long y = 0;
    char rest = 0;
    if (
      name.rfind(params.prefix + "_", 0) == 0 &&
      std::sscanf(name.c_str() + params.prefix.size() + 1, "%lld_%lld.pc%c", &x, &y, &rest) == 3) {
      listed[{x, y}] = name;
    }
  }
  std::ostringstream metadata;
  metadata << "x_resolution: " << params.tile_size << "\ny_resolution: " << params.tile_size
           << '\n';
  for (const auto & [corner, name] : listed) {
    metadata << name << ": [" << corner.first << ", " << corner.second << "]\n";
  }
  std::ofstream file(output_directory + "/pointcloud_map_metadata.yaml");
  file << metadata.str();
  if (!file) {
    throw std::runtime_error("cannot write " + output_directory + "/pointcloud_map_metadata.yaml");
  }
  return statistics;
}

}  // namespace mapping
}  // namespace amcl_3d

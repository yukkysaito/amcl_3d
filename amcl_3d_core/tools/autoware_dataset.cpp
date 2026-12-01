#include "autoware_dataset.hpp"

#include <dirent.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace autoware_dataset
{
namespace
{
constexpr double kTileSize = 20.0;  // [m]

std::vector<std::string> listDirectory(const std::string & directory)
{
  DIR * dir = opendir(directory.c_str());
  if (dir == nullptr) {
    throw std::runtime_error("cannot open " + directory);
  }
  std::vector<std::string> names;
  while (const dirent * entry = readdir(dir)) {
    if (entry->d_name[0] != '.') {
      names.emplace_back(entry->d_name);
    }
  }
  closedir(dir);
  std::sort(names.begin(), names.end());
  return names;
}

/// x, y, z of a PCD file (DATA ascii or binary, x / y / z of TYPE F), without PCL's io module,
/// whose dependencies (VTK, MPI) do not configure everywhere.
std::vector<Eigen::Vector3d> readPcdPoints(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("cannot read " + path);
  }
  std::vector<std::string> fields, types;
  std::vector<int> sizes, counts;
  size_t point_num = 0;
  std::string data;
  std::string line;
  while (data.empty() && std::getline(in, line)) {
    std::istringstream stream(line);
    std::string key, value;
    stream >> key;
    auto read_all = [&stream](auto & values) {
      typename std::decay_t<decltype(values)>::value_type v;
      while (stream >> v) {
        values.push_back(v);
      }
    };
    if (key == "FIELDS") {
      read_all(fields);
    } else if (key == "SIZE") {
      read_all(sizes);
    } else if (key == "TYPE") {
      read_all(types);
    } else if (key == "COUNT") {
      read_all(counts);
    } else if (key == "POINTS") {
      stream >> point_num;
    } else if (key == "DATA") {
      stream >> data;
    }
  }
  if (counts.empty()) {
    counts.assign(fields.size(), 1);
  }
  if (
    sizes.size() != fields.size() || types.size() != fields.size() ||
    counts.size() != fields.size()) {
    throw std::runtime_error("inconsistent PCD header: " + path);
  }
  // offset [bytes] and size of x, y, z; column for ascii
  std::array<int, 3> offset{-1, -1, -1}, size{0, 0, 0}, column{-1, -1, -1};
  int bytes = 0, columns = 0;
  for (size_t f = 0; f < fields.size(); ++f) {
    const int axis = fields[f] == "x" ? 0 : fields[f] == "y" ? 1 : fields[f] == "z" ? 2 : -1;
    if (axis >= 0) {
      if (types[f] != "F" || (sizes[f] != 4 && sizes[f] != 8)) {
        throw std::runtime_error("PCD " + fields[f] + " is not a float: " + path);
      }
      offset[axis] = bytes;
      size[axis] = sizes[f];
      column[axis] = columns;
    }
    bytes += sizes[f] * counts[f];
    columns += counts[f];
  }
  if (offset[0] < 0 || offset[1] < 0 || offset[2] < 0) {
    throw std::runtime_error("PCD without x, y, z: " + path);
  }
  std::vector<Eigen::Vector3d> points;
  points.reserve(point_num);
  if (data == "binary") {
    std::vector<char> buffer(point_num * static_cast<size_t>(bytes));
    in.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    if (static_cast<size_t>(in.gcount()) != buffer.size()) {
      throw std::runtime_error("truncated PCD: " + path);
    }
    for (size_t i = 0; i < point_num; ++i) {
      const char * point = buffer.data() + i * static_cast<size_t>(bytes);
      Eigen::Vector3d p;
      for (int axis = 0; axis < 3; ++axis) {
        if (size[axis] == 4) {
          float v;
          std::memcpy(&v, point + offset[axis], sizeof(v));
          p(axis) = v;
        } else {
          std::memcpy(&p(axis), point + offset[axis], sizeof(double));
        }
      }
      points.push_back(p);
    }
  } else if (data == "ascii") {
    std::vector<double> values(static_cast<size_t>(columns));
    while (points.size() < point_num && std::getline(in, line)) {
      std::istringstream stream(line);
      for (double & v : values) {
        stream >> v;
      }
      points.emplace_back(values[column[0]], values[column[1]], values[column[2]]);
    }
  } else {
    throw std::runtime_error("unsupported PCD DATA " + data + " (ascii or binary): " + path);
  }
  return points;
}

struct Row
{
  int64_t stamp;
  std::vector<double> values;
};

/// Rows of every <name>_<chunk>.csv (one per mcap file), in time order.
std::vector<Row> loadRows(const std::string & directory, const std::string & name)
{
  std::vector<Row> rows;
  for (const auto & file : listDirectory(directory)) {
    if (
      file.rfind(name + "_", 0) != 0 || file.size() < 4 || file.substr(file.size() - 4) != ".csv") {
      continue;
    }
    std::ifstream in(directory + "/" + file);
    std::string line;
    while (std::getline(in, line)) {
      std::istringstream stream(line);
      std::string cell;
      std::getline(stream, cell, ',');
      Row row{std::stoll(cell), {}};
      while (std::getline(stream, cell, ',')) {
        row.values.push_back(std::stod(cell));
      }
      rows.push_back(std::move(row));
    }
  }
  std::stable_sort(
    rows.begin(), rows.end(), [](const Row & a, const Row & b) { return a.stamp < b.stamp; });
  return rows;
}

/// x, y, z, qx, qy, qz, qw
Pose toPose(const std::vector<double> & v, const Eigen::Vector3d & origin)
{
  Pose pose;
  pose.position = Eigen::Vector3d(v[0], v[1], v[2]) - origin;
  pose.orientation = Eigen::Quaterniond(v[6], v[3], v[4], v[5]).normalized();
  return pose;
}

std::vector<std::pair<int64_t, amcl_3d::Twist>> loadTwists(
  const std::string & directory, Odometry odometry)
{
  std::vector<std::pair<int64_t, amcl_3d::Twist>> twists;
  switch (odometry) {
    case Odometry::kGyroOdometer:
      for (const auto & row : loadRows(directory, "twist")) {
        amcl_3d::Twist twist;
        twist.linear = Eigen::Vector3d(row.values[0], row.values[1], row.values[2]);
        twist.angular = Eigen::Vector3d(row.values[3], row.values[4], row.values[5]);
        twists.emplace_back(row.stamp, twist);
      }
      break;
    case Odometry::kWheel:
      for (const auto & row : loadRows(directory, "velocity")) {
        amcl_3d::Twist twist;
        twist.linear.x() = row.values[0];
        twist.angular.z() = row.values[1];
        twists.emplace_back(row.stamp, twist);
      }
      break;
    case Odometry::kWheelImu: {
      const std::vector<Row> velocity = loadRows(directory, "velocity");
      size_t latest = 0;
      for (const auto & row : loadRows(directory, "imu")) {
        while (latest + 1 < velocity.size() && velocity[latest + 1].stamp <= row.stamp) {
          ++latest;
        }
        amcl_3d::Twist twist;
        twist.linear.x() = velocity.empty() ? 0.0 : velocity[latest].values[0];
        twist.angular = Eigen::Vector3d(row.values[0], row.values[1], row.values[2]);
        twists.emplace_back(row.stamp, twist);
      }
      break;
    }
  }
  return twists;
}
}  // namespace

bool Trajectory::covers(int64_t stamp) const
{
  return !poses_.empty() && poses_.begin()->first <= stamp && stamp <= poses_.rbegin()->first;
}

Pose Trajectory::at(int64_t stamp) const
{
  const auto next = poses_.lower_bound(stamp);
  if (next->first == stamp || next == poses_.begin()) {
    return next->second;
  }
  const auto previous = std::prev(next);
  const double s = static_cast<double>(stamp - previous->first) /
                   static_cast<double>(next->first - previous->first);
  Pose pose;
  pose.position = (1.0 - s) * previous->second.position + s * next->second.position;
  pose.orientation = previous->second.orientation.slerp(s, next->second.orientation);
  return pose;
}

Odometry toOdometry(const std::string & name)
{
  if (name == "gyro_odometer") {
    return Odometry::kGyroOdometer;
  }
  if (name == "wheel_imu") {
    return Odometry::kWheelImu;
  }
  if (name == "wheel") {
    return Odometry::kWheel;
  }
  throw std::invalid_argument("odometry must be gyro_odometer, wheel_imu or wheel: " + name);
}

Dataset load(const std::string & directory, Odometry odometry)
{
  Dataset dataset;
  dataset.directory = directory;
  const std::vector<Row> ground_truth = loadRows(directory, "gt");
  if (ground_truth.empty()) {
    throw std::runtime_error("no ground truth (gt_*.csv) in " + directory);
  }
  const auto & first = ground_truth.front().values;
  dataset.origin = Eigen::Vector3d(
    std::round(first[0] / 100.0) * 100.0, std::round(first[1] / 100.0) * 100.0, 0.0);
  for (const auto & row : ground_truth) {
    dataset.ground_truth.add(row.stamp, toPose(row.values, dataset.origin));
  }
  for (const auto & row : loadRows(directory, "ndt")) {
    dataset.ndt.add(row.stamp, toPose(row.values, dataset.origin));
  }
  for (const auto & name : listDirectory(directory + "/scans")) {
    dataset.scan_stamps.push_back(std::stoll(name.substr(0, name.find('.'))));
  }
  std::sort(dataset.scan_stamps.begin(), dataset.scan_stamps.end());
  if (dataset.scan_stamps.empty()) {
    throw std::runtime_error("no scans in " + directory + "/scans");
  }
  dataset.twists = loadTwists(directory, odometry);
  for (const auto & row : loadRows(directory, "gnss")) {
    if (row.values.size() != 7 + 36) {
      throw std::runtime_error("gnss_*.csv: expected a pose and a 6x6 covariance per row");
    }
    amcl_3d::PoseWithCovariance gnss;
    gnss.pose = toPose(row.values, dataset.origin);
    gnss.covariance = Eigen::Map<const amcl_3d::Matrix6d>(row.values.data() + 7);  // symmetric
    dataset.gnss.emplace_back(row.stamp, gnss);
  }
  const std::string raw_directory = directory + "/raw_lidar";
  if (DIR * raw = opendir(raw_directory.c_str())) {
    closedir(raw);
    for (const auto & lidar : listDirectory(raw_directory)) {
      auto & stamps = dataset.raw_sweeps[lidar];
      for (const auto & name : listDirectory(raw_directory + "/" + lidar)) {
        stamps.push_back(std::stoll(name.substr(0, name.find('.'))));
      }
      std::sort(stamps.begin(), stamps.end());
    }
  }
  return dataset;
}

RawScan loadRawScan(
  const Dataset & dataset, int64_t stamp, const Eigen::Vector3f & ego_min,
  const Eigen::Vector3f & ego_max)
{
  RawScan scan;
  for (const auto & [lidar, starts] : dataset.raw_sweeps) {
    auto nearest = std::lower_bound(starts.begin(), starts.end(), stamp);
    if (
      nearest == starts.end() ||
      (nearest != starts.begin() && stamp - *std::prev(nearest) < *nearest - stamp)) {
      nearest = std::prev(nearest);
    }
    const std::string path =
      dataset.directory + "/raw_lidar/" + lidar + "/" + std::to_string(*nearest) + ".bin";
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) {
      throw std::runtime_error("cannot read " + path);
    }
    std::vector<float> values(static_cast<size_t>(in.tellg()) / sizeof(float));
    in.seekg(0);
    in.read(
      reinterpret_cast<char *>(values.data()),
      static_cast<std::streamsize>(values.size() * sizeof(float)));
    const auto offset = static_cast<float>(static_cast<double>(*nearest - stamp) * 1e-9);
    for (size_t i = 0; i + 3 < values.size(); i += 4) {
      const Eigen::Vector3f p(values[i], values[i + 1], values[i + 2]);
      if ((p.array() >= ego_min.array()).all() && (p.array() <= ego_max.array()).all()) {
        continue;
      }
      scan.points.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
      scan.times.push_back(offset + values[i + 3]);
    }
  }
  return scan;
}

amcl_3d::PointCloud loadScan(const Dataset & dataset, int64_t stamp)
{
  const std::string path = dataset.directory + "/scans/" + std::to_string(stamp) + ".bin";
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) {
    throw std::runtime_error("cannot read " + path);
  }
  std::vector<float> xyz(static_cast<size_t>(in.tellg()) / sizeof(float));
  in.seekg(0);
  in.read(
    reinterpret_cast<char *>(xyz.data()), static_cast<std::streamsize>(xyz.size() * sizeof(float)));
  amcl_3d::PointCloud cloud;
  cloud.reserve(xyz.size() / 3);
  for (size_t i = 0; i + 2 < xyz.size(); i += 3) {
    cloud.push_back(pcl::PointXYZ(xyz[i], xyz[i + 1], xyz[i + 2]));
  }
  return cloud;
}

amcl_3d::PointCloud::Ptr loadMap(
  const std::string & map_dir, const Eigen::Vector3d & origin,
  const std::vector<Eigen::Vector2d> & path, double margin, size_t * tile_num)
{
  const std::string tiles = map_dir + "/pointcloud_map.pcd";
  amcl_3d::PointCloud::Ptr map(new amcl_3d::PointCloud);
  size_t loaded = 0;
  for (const auto & name : listDirectory(tiles)) {
    const auto y_start = name.rfind('_');
    const auto x_start = name.rfind('_', y_start - 1);
    if (y_start == std::string::npos || x_start == std::string::npos) {
      continue;
    }
    const Eigen::Vector2d center = Eigen::Vector2d(
                                     std::stod(name.substr(x_start + 1, y_start - x_start - 1)),
                                     std::stod(name.substr(y_start + 1))) -
                                   origin.head<2>() + Eigen::Vector2d::Constant(0.5 * kTileSize);
    const bool near = std::any_of(path.begin(), path.end(), [&](const Eigen::Vector2d & p) {
      return (p - center).norm() < margin;
    });
    if (!near) {
      continue;
    }
    for (const Eigen::Vector3d & p : readPcdPoints(tiles + "/" + name)) {
      const Eigen::Vector3f local = (p - origin).cast<float>();
      map->push_back(pcl::PointXYZ(local.x(), local.y(), local.z()));
    }
    ++loaded;
  }
  if (tile_num != nullptr) {
    *tile_num = loaded;
  }
  return map;
}

}  // namespace autoware_dataset

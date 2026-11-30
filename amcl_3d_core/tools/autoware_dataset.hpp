// Reader of a dataset extracted from an Autoware rosbag by extract_autoware_dataset.py.
#pragma once

#include <Eigen/Core>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "amcl_3d_core/types.hpp"

namespace autoware_dataset
{
using amcl_3d::Pose;

/// Poses by stamp [ns], interpolated (slerp) in between.
class Trajectory
{
public:
  void add(int64_t stamp, const Pose & pose) { poses_[stamp] = pose; }
  bool covers(int64_t stamp) const;
  /// Requires covers(stamp).
  Pose at(int64_t stamp) const;
  const std::map<int64_t, Pose> & poses() const { return poses_; }

private:
  std::map<int64_t, Pose> poses_;
};

struct Row
{
  int64_t stamp;  // [ns]
  std::vector<double> values;
};
/// Rows of every <name>_<chunk>.csv (one per mcap file, e.g. "velocity", "imu"), in time order.
std::vector<Row> loadRows(const std::string & directory, const std::string & name);

/// Source of the twist fed to the filter.
enum class Odometry
{
  kGyroOdometer,  // Autoware's twist estimator (wheel speed and gyro), all 6 components
  kWheelImu,      // wheel speed and the 3-axis IMU angular velocity, at the IMU rate
  kWheel,         // wheel speed and the vehicle's heading rate
};
Odometry toOdometry(const std::string & name);

struct Dataset
{
  /// Subtracted from every position: the map points are float, and map coordinates (e.g. MGRS)
  /// are too large for their precision.
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Trajectory ground_truth;  // /localization/kinematic_state
  Trajectory ndt;           // /localization/pose_estimator/pose_with_covariance
  std::vector<int64_t> scan_stamps;
  std::vector<std::pair<int64_t, amcl_3d::Twist>> twists;  // in time order
  std::string directory;
};

/// Reads the trajectories, the scan stamps and the twists of `odometry` under `directory`.
/// Throws std::runtime_error for a missing or empty dataset.
Dataset load(const std::string & directory, Odometry odometry);

/// Points of the scan at `stamp`, in the base frame.
amcl_3d::PointCloud loadScan(const Dataset & dataset, int64_t stamp);

/// The points of the Autoware map tiles (<map_dir>/pointcloud_map.pcd/<name>_<x>_<y>.pcd, 20 m
/// tiles from (x, y)) within `margin` of `path` (xy, relative to `origin`), relative to `origin`.
amcl_3d::PointCloud::Ptr loadMap(
  const std::string & map_dir, const Eigen::Vector3d & origin,
  const std::vector<Eigen::Vector2d> & path, double margin, size_t * tile_num = nullptr);

}  // namespace autoware_dataset

// Reader of a dataset extracted from an Autoware rosbag by extract_autoware_dataset.py.
#pragma once

#include <Eigen/Core>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "amcl_3d_core/twist_history.hpp"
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
  /// /sensing/gnss/pose_with_covariance in time order (empty if not extracted).
  std::vector<std::pair<int64_t, amcl_3d::PoseWithCovariance>> gnss;
  /// Sweeps of each LiDAR decoded from its packets (raw_lidar/<lidar>/<sweep start>.bin, see
  /// loadRawScan()), by LiDAR: the sweep start stamps in time order (empty if not extracted).
  std::map<std::string, std::vector<int64_t>> raw_sweeps;
  std::string directory;
  std::string scan_directory = "scans";  // under `directory`
};

/// A row of a <name>_<chunk>.csv: the stamp [ns] and the other columns.
struct Row
{
  int64_t stamp;
  std::vector<double> values;
};
/// Rows of every <name>_<chunk>.csv under `directory` (one per mcap file), in time order, e.g.
/// "imu" (angular velocity, linear acceleration) and "velocity" (VelocityReport: longitudinal,
/// lateral).
std::vector<Row> loadRows(const std::string & directory, const std::string & name);

/// Reads the trajectories, the scan stamps and the twists of `odometry` under `directory`, the
/// scans from its subdirectory `scans` (e.g. scans_dense, the concatenated clouds before Autoware's
/// downsampling, in the same format). Throws std::runtime_error for a missing or empty dataset.
Dataset load(const std::string & directory, Odometry odometry, const std::string & scans = "scans");

/// Points of the scan at `stamp`, in the base frame.
amcl_3d::PointCloud loadScan(const Dataset & dataset, int64_t stamp);

/// A scan of raw LiDAR points: as fired, distorted by the motion during the sweep.
struct RawScan
{
  amcl_3d::PointCloud points;  // base frame at each point's time
  std::vector<float> times;    // [s] after the scan stamp
};

/// The sweep of every LiDAR that starts nearest to `stamp` (as Autoware concatenates them),
/// merged. A sweep file holds float32 x, y, z (base frame), time after the sweep start [s] per
/// point (decoded from the packets, see docs/evaluation.md).
RawScan loadRawScan(const Dataset & dataset, int64_t stamp);

/// The scans of a dataset by stamp, in the base frame: those of its scan directory, or with
/// `raw` its decoded LiDAR sweeps deskewed with its twists.
class ScanReader
{
public:
  /// Throws std::runtime_error for `raw` without decoded sweeps.
  ScanReader(const Dataset & dataset, bool raw);
  amcl_3d::PointCloud operator()(int64_t stamp) const;

private:
  const Dataset & dataset_;
  bool raw_;
  amcl_3d::TwistHistory twists_;
};

/// The points of the Autoware map tiles (<map_dir>/pointcloud_map.pcd/<name>_<x>_<y>.pcd, 20 m
/// tiles from (x, y)) within `margin` of `path` (xy, relative to `origin`), relative to `origin`.
amcl_3d::PointCloud::Ptr loadMap(
  const std::string & map_dir, const Eigen::Vector3d & origin,
  const std::vector<Eigen::Vector2d> & path, double margin, size_t * tile_num = nullptr);

}  // namespace autoware_dataset

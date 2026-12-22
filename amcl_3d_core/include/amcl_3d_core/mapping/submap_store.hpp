// Submaps of the mapping, on disk: the unit the back end moves and the map is assembled from.
#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
namespace mapping
{
/// A submap: the keyframes along a stretch of the path, their points merged in the frame of the
/// first keyframe (the submap's origin).
struct SubmapInfo
{
  int id = 0;
  Pose origin;  // map frame
  int64_t first_stamp = 0;
  int64_t last_stamp = 0;
  size_t keyframe_num = 0;
  size_t point_num = 0;
};

/// Layout of a submap directory:
///   submaps.csv          id, origin x, y, z, qx, qy, qz, qw, first stamp, last stamp, keyframes,
///                        points (one row per submap)
///   keyframes.csv        stamp [ns], submap id, x, y, z, qx, qy, qz, qw (map frame)
///   submaps/<id>.bin     float32 x, y, z per point, in the submap frame
/// Map frame positions are relative to the origin passed to the writer (map_origin.csv), so that
/// they stay small (e.g. MGRS coordinates are large).
class SubmapWriter
{
public:
  struct Params
  {
    double length = 20.0;     // [m] of the path per submap
    double voxel_size = 0.2;  // [m] the points of a submap are the centroids of its voxels
    double min_range = 2.0;   // [m] keyframe points used, from the body origin
    double max_range = 60.0;  // [m]
  };

  /// Creates `directory` (and submaps/) and writes map_origin.csv. Throws std::runtime_error.
  /// The destructor calls finish() if it was not called (errors then ignored).
  SubmapWriter(
    const Params & params, const std::string & directory, const Eigen::Vector3d & origin);
  ~SubmapWriter();

  /// Adds a keyframe: its scan (body frame) at `pose` (map frame).
  void add(int64_t stamp, const Pose & pose, const PointCloud & scan);
  /// Writes the open submap and the index files.
  void finish();

  size_t submapNum() const { return submaps_.size(); }

private:
  struct Cell
  {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    uint32_t count = 0;
  };
  struct Hash
  {
    size_t operator()(const Eigen::Vector3i & v) const;
  };

  void close();

  Params params_;
  std::string directory_;
  std::vector<SubmapInfo> submaps_;
  std::vector<std::string> keyframe_rows_;
  bool open_ = false;
  SubmapInfo current_;
  Pose last_pose_;
  double length_ = 0.0;  // [m] of the open submap
  std::unordered_map<Eigen::Vector3i, Cell, Hash> cells_;
  bool finished_ = false;
};

/// Reads submaps.csv and map_origin.csv of a submap directory. Throws std::runtime_error.
std::vector<SubmapInfo> readSubmaps(const std::string & directory, Eigen::Vector3d * origin);
/// A keyframe of keyframes.csv: its pose as the odometry estimated it.
struct Keyframe
{
  int64_t stamp = 0;  // [ns]
  int submap = 0;
  Pose pose;  // map frame
};
/// Reads keyframes.csv of a submap directory (in time order). Throws std::runtime_error.
std::vector<Keyframe> readKeyframes(const std::string & directory);
/// Points of a submap in its frame. Throws std::runtime_error.
std::vector<Eigen::Vector3f> readSubmapPoints(const std::string & directory, int id);

/// Assembles the submaps at `poses` (their origins, map frame; by default those of submaps.csv)
/// into an Autoware divided point cloud map: <output>/pointcloud_map.pcd/<prefix>_<x>_<y>.pcd
/// tiles of tile_size, absolute coordinates (the origin added), the points the centroids of
/// voxel_size voxels, and <output>/pointcloud_map_metadata.yaml. Out of core: the points go
/// through per-tile files, so the memory is bounded by the largest tile, not the map. With
/// `keep`, only the points (map frame) it accepts (moving objects removed: MapChangeDetector).
struct TileMapParams
{
  double tile_size = 20.0;  // [m]
  double voxel_size = 0.2;  // [m]
  std::string prefix = "amcl_3d";
};
struct TileMapStatistics
{
  size_t tile_num = 0;
  size_t point_num = 0;
};
TileMapStatistics writeTileMap(
  const std::string & submap_directory, const std::string & output_directory,
  const TileMapParams & params, const std::unordered_map<int, Pose> * poses = nullptr,
  const std::function<bool(const Eigen::Vector3d &)> & keep = nullptr);

}  // namespace mapping
}  // namespace amcl_3d

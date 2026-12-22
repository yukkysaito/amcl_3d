// What changed against an existing map, from scans at known poses, and the map updated with it.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <functional>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "amcl_3d_core/types.hpp"
#include "amcl_3d_mapping/tile_map.hpp"
#include "amcl_3d_mapping/voxel_key.hpp"

namespace amcl_3d
{
namespace mapping
{
/// A scan in the map frame: its rays from `origin` (the sensor) to each point.
struct ScanRays
{
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> points;
};

/// The voxels of an existing map that the scans see through (removed) and the voxels away from
/// the map that the scans hit (added), by voxel occupancy as in occupancy mapping: each voxel
/// counts the scans that hit it and the scans whose rays pass through it (Amanatides-Woo
/// traversal). Three passes over the scans: the hits; the rays through the map's voxels and the
/// new ones (also before they were first hit); the rays through the neighbours of the removal
/// candidates.
///
/// - A map voxel is a removal candidate if at least min_observations scans saw it and at most
///   max_removed_occupancy of them hit it (none by default: foliage is seen through between its
///   hits, and a tree should stay). It is removed if each of its 26 neighbours is a
///   candidate too or seen through by min_observations scans (the erosion of DUFOMap, Duberg et
///   al. 2024): a ray that grazes the ground passes through the ground's voxels for metres
///   before it hits (7.5 m of a 0.5 m layer at 30 m from 2 m high), but never below the ground;
///   nor behind a wall. What did go away is seen through all around.
/// - A voxel away from the map (not within one voxel of a map voxel: the alignment's error) is
///   added if at least min_hits scans hit it and at least min_added_occupancy of the scans that
///   saw it: what moved through (traffic) is seen through afterwards.
/// - The last end_margin of a ray before its point does not count as passing through: rays that
///   graze a surface (the ground far away) pass through its voxels just before they hit it.
/// Rays are cut at max_range. Parked vehicles are static over a pass and count as added.
///
/// With the map built from the same scans, the removed voxels are what moved through it: every
/// voxel of that map is hit, a moving vehicle's only by the few scans while it was there, and
/// seen through by the others (max_removed_occupancy 0.2, voxel_size 0.25: what stood on the
/// ground keeps its lowest voxel, next to the ground's; finer voxels make that layer thinner).
class MapChangeDetector
{
public:
  struct Params
  {
    double voxel_size = 0.5;   // [m]
    double max_range = 60.0;   // [m]
    double end_margin = 1.0;   // [m]
    int min_observations = 3;  // scans
    double max_removed_occupancy = 0.0;
    int min_hits = 3;  // scans
    double min_added_occupancy = 0.5;
    double point_voxel_size = 0.2;  // [m] the added points: centroids of voxels this size
  };

  struct Changes
  {
    std::vector<Eigen::Vector3i> removed;  // map voxels
    std::vector<Eigen::Vector3i> added;
    std::vector<Eigen::Vector3d> added_points;  // within the added voxels
  };

  /// Only the voxels within `bounds` (xy, map frame) are counted (detectByRegion). Throws
  /// std::invalid_argument for invalid parameters.
  explicit MapChangeDetector(
    const Params & params, const Eigen::AlignedBox2d & bounds = Eigen::AlignedBox2d(
                             Eigen::Vector2d::Constant(-std::numeric_limits<double>::infinity()),
                             Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity())));

  /// The map's points (map frame).
  void addMap(const std::vector<Eigen::Vector3d> & points);

  /// The changes seen by `scan_num` scans, `scan(i)` the i-th: called several times per scan,
  /// from several threads at once (it must be thread-safe); an exception it throws is rethrown.
  /// Without `find_added`, only the removed voxels (the map built from the same scans: what moved
  /// through it, with max_removed_occupancy above 0).
  Changes detect(
    size_t scan_num, const std::function<ScanRays(size_t)> & scan, bool find_added = true);

  Eigen::Vector3i voxelOf(const Eigen::Vector3d & point) const;
  const Params & params() const { return params_; }

private:
  using VoxelTable = std::unordered_map<Eigen::Vector3i, size_t, VoxelKeyHash>;  // -> index
  /// For each voxel of `voxels`, the scans whose rays pass through it.
  std::vector<int> countPasses(
    size_t scan_num, const std::function<ScanRays(size_t)> & scan, const VoxelTable & voxels) const;
  /// Calls `visit` with each voxel a ray passes through from `origin` towards `point`, up to
  /// `length` (the ray's own voxels, not those of its end).
  template <typename Visit>
  void traverse(
    const Eigen::Vector3d & origin, const Eigen::Vector3d & direction, double length,
    Visit && visit) const;
  bool nearMap(const Eigen::Vector3i & voxel) const;

  Params params_;
  Eigen::AlignedBox2d bounds_;
  VoxelTable map_;
};

/// The map's points of a region: `map(box, add)` calls add() with points (map frame) in chunks,
/// at least those within `box` (xy); the others are ignored. In chunks, so that the memory is
/// the region's voxels, not its points (which grow with the drives through it).
using RegionMap = std::function<void(
  const Eigen::AlignedBox2d & box,
  const std::function<void(const std::vector<Eigen::Vector3d> &)> & add)>;
/// MapChangeDetector region by region, squares of region_size (xy): the same changes, the
/// memory bounded by a region's voxels instead of the whole map's. A region reads the map's points
/// within its square and a margin of two voxels (the margin's voxels are the neighbours of the
/// erosion) and the scans whose origins (`origins`) are within max_range of it; a scan is read by
/// each region it reaches.
MapChangeDetector::Changes detectByRegion(
  const MapChangeDetector::Params & params, double region_size,
  const std::vector<Eigen::Vector3d> & origins, const RegionMap & map,
  const std::function<ScanRays(size_t)> & scan, bool find_added = true);

/// The tiles of `map` updated with `changes` (voxels of `detector`, the map frame relative to
/// `origin`): in a tile with at least min_changed_voxels removed and added voxels, the points of
/// the removed voxels are dropped and the added points inserted; the other tiles are copied.
/// Added points outside the map's tiles make new tiles (named <prefix>_<x>_<y>.pcd). Writes
/// <output>/pointcloud_map.pcd/, <output>/pointcloud_map_metadata.yaml and <output>/changes.csv
/// (tile name, x, y, removed voxels, added voxels, points removed, points added; the updated
/// tiles). Throws std::runtime_error.
struct MapUpdateParams
{
  size_t min_changed_voxels = 20;
  std::string prefix = "amcl_3d";
};
struct MapUpdateStatistics
{
  size_t tiles = 0;
  size_t updated_tiles = 0;
  size_t new_tiles = 0;
  size_t removed_points = 0;
  size_t added_points = 0;
};
MapUpdateStatistics updateTileMap(
  const TileMap & map, const Eigen::Vector3d & origin, const MapChangeDetector & detector,
  const MapChangeDetector::Changes & changes, const std::string & output,
  const MapUpdateParams & params);

}  // namespace mapping
}  // namespace amcl_3d

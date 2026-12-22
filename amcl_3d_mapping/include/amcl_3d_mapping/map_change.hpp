// What scans at known poses see through in a map (what moved through it).
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <functional>
#include <limits>
#include <unordered_map>
#include <vector>

#include "amcl_3d_core/types.hpp"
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

/// The voxels of a map that the scans see through (removed), by voxel occupancy as in occupancy
/// mapping: each voxel counts the scans that hit it and the scans whose rays pass through it
/// (Amanatides-Woo traversal). Three passes over the scans: the hits; the rays through the map's
/// voxels; the rays through the neighbours of the removal candidates.
///
/// - A map voxel is a removal candidate if at least min_observations scans saw it and at most
///   max_removed_occupancy of them hit it (none by default: foliage is seen through between its
///   hits, and a tree should stay). It is removed if each of its 26 neighbours is a
///   candidate too or seen through by min_observations scans (the erosion of DUFOMap, Duberg et
///   al. 2024): a ray that grazes the ground passes through the ground's voxels for metres
///   before it hits (7.5 m of a 0.5 m layer at 30 m from 2 m high), but never below the ground;
///   nor behind a wall. What did go away is seen through all around.
/// - The last end_margin of a ray before its point does not count as passing through: rays that
///   graze a surface (the ground far away) pass through its voxels just before they hit it.
/// Rays are cut at max_range.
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
  };

  struct Changes
  {
    std::vector<Eigen::Vector3i> removed;  // map voxels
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
  Changes detect(size_t scan_num, const std::function<ScanRays(size_t)> & scan);

  Eigen::Vector3i voxelOf(const Eigen::Vector3d & point) const;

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
  const std::function<ScanRays(size_t)> & scan);

}  // namespace mapping
}  // namespace amcl_3d

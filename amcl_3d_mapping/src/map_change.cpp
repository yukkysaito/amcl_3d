#include "amcl_3d_mapping/map_change.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "amcl_3d_core/pcd_io.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace
{
using VoxelSet = std::unordered_set<Eigen::Vector3i, VoxelKeyHash>;
}  // namespace

MapChangeDetector::MapChangeDetector(const Params & params, const Eigen::AlignedBox2d & bounds)
: params_(params), bounds_(bounds)
{
  if (
    !(params.voxel_size > 0.0) || !(params.max_range > 0.0) || !(params.end_margin >= 0.0) ||
    params.min_observations < 1 || !(params.max_removed_occupancy >= 0.0)) {
    throw std::invalid_argument("MapChangeDetector: invalid parameters");
  }
}

Eigen::Vector3i MapChangeDetector::voxelOf(const Eigen::Vector3d & point) const
{
  return (point / params_.voxel_size).array().floor().cast<int>();
}

void MapChangeDetector::addMap(const std::vector<Eigen::Vector3d> & points)
{
  for (const auto & p : points) {
    if (bounds_.contains(p.head<2>())) {
      map_.emplace(voxelOf(p), map_.size());
    }
  }
}

template <typename Visit>
void MapChangeDetector::traverse(
  const Eigen::Vector3d & origin, const Eigen::Vector3d & direction, double length,
  Visit && visit) const
{
  const double size = params_.voxel_size;
  Eigen::Vector3i voxel = voxelOf(origin);
  Eigen::Vector3i step;
  Eigen::Vector3d next;   // the ray's parameter at the next boundary per axis
  Eigen::Vector3d delta;  // between boundaries per axis
  for (int axis = 0; axis < 3; ++axis) {
    if (direction[axis] > 0.0) {
      step[axis] = 1;
      next[axis] = ((voxel[axis] + 1) * size - origin[axis]) / direction[axis];
      delta[axis] = size / direction[axis];
    } else if (direction[axis] < 0.0) {
      step[axis] = -1;
      next[axis] = (voxel[axis] * size - origin[axis]) / direction[axis];
      delta[axis] = -size / direction[axis];
    } else {
      step[axis] = 0;
      next[axis] = std::numeric_limits<double>::infinity();
      delta[axis] = std::numeric_limits<double>::infinity();
    }
  }
  double t = 0.0;
  while (t < length) {
    visit(voxel);
    int axis = 0;
    next.minCoeff(&axis);
    t = next[axis];
    voxel[axis] += step[axis];
    next[axis] += delta[axis];
  }
}

std::vector<int> MapChangeDetector::countPasses(
  size_t scan_num, const std::function<ScanRays(size_t)> & scan, const VoxelTable & voxels) const
{
  std::vector<int> passes(voxels.size(), 0);
#pragma omp parallel for schedule(dynamic)
  for (int64_t i = 0; i < static_cast<int64_t>(scan_num); ++i) {
    const ScanRays rays = scan(static_cast<size_t>(i));
    VoxelSet ends;  // one ray per end voxel
    std::unordered_set<size_t> seen;
    for (const auto & p : rays.points) {
      const Eigen::Vector3d ray = p - rays.origin;
      const double range = ray.norm();
      if (range > params_.max_range || !ends.insert(voxelOf(p)).second) {
        continue;
      }
      traverse(
        rays.origin, ray / range, range - params_.end_margin, [&](const Eigen::Vector3i & v) {
          const auto found = voxels.find(v);
          if (found != voxels.end()) {
            seen.insert(found->second);
          }
        });
    }
    for (const size_t index : seen) {
#pragma omp atomic
      ++passes[index];
    }
  }
  return passes;
}

MapChangeDetector::Changes MapChangeDetector::detect(
  size_t scan_num, const std::function<ScanRays(size_t)> & scan)
{
  // pass 1: the hits of the map's voxels, each once per scan
  std::vector<int> map_hits(map_.size(), 0);
  const double range_squared = params_.max_range * params_.max_range;
  for (size_t i = 0; i < scan_num; ++i) {
    const ScanRays rays = scan(i);
    VoxelSet hit;
    for (const auto & p : rays.points) {
      if ((p - rays.origin).squaredNorm() > range_squared || !bounds_.contains(p.head<2>())) {
        continue;
      }
      const Eigen::Vector3i voxel = voxelOf(p);
      const auto in_map = map_.find(voxel);
      if (in_map != map_.end() && hit.insert(voxel).second) {
        ++map_hits[in_map->second];
      }
    }
  }

  // pass 2: the rays through the map's voxels
  const std::vector<int> passes = countPasses(scan_num, scan, map_);
  VoxelSet candidates;
  for (const auto & [voxel, index] : map_) {
    const int seen = map_hits[index] + passes[index];
    if (
      seen >= params_.min_observations && map_hits[index] <= params_.max_removed_occupancy * seen) {
      candidates.insert(voxel);
    }
  }

  // pass 3: the rays through the candidates' neighbours off the map; the erosion
  VoxelTable around;
  auto forEachNeighbour = [](const Eigen::Vector3i & voxel, auto && function) {
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          if (dx != 0 || dy != 0 || dz != 0) {
            function(voxel + Eigen::Vector3i(dx, dy, dz));
          }
        }
      }
    }
  };
  for (const auto & voxel : candidates) {
    forEachNeighbour(voxel, [&](const Eigen::Vector3i & n) {
      if (map_.count(n) == 0) {
        around.emplace(n, around.size());
      }
    });
  }
  const std::vector<int> around_passes = countPasses(scan_num, scan, around);
  Changes changes;
  for (const auto & voxel : candidates) {
    bool free = true;
    forEachNeighbour(voxel, [&](const Eigen::Vector3i & n) {
      const auto off_map = around.find(n);
      free = free &&
             (off_map != around.end() ? around_passes[off_map->second] >= params_.min_observations
                                      : candidates.count(n) > 0);
    });
    if (free) {
      changes.removed.push_back(voxel);
    }
  }
  return changes;
}

MapChangeDetector::Changes detectByRegion(
  const MapChangeDetector::Params & params, double region_size,
  const std::vector<Eigen::Vector3d> & origins,
  const std::function<std::vector<Eigen::Vector3d>(const Eigen::AlignedBox2d &)> & map,
  const std::function<ScanRays(size_t)> & scan)
{
  if (!(region_size > 0.0)) {
    throw std::invalid_argument("detectByRegion: region_size must be positive");
  }
  // the regions the scans reach, in order
  using RegionKey = std::pair<int64_t, int64_t>;
  std::map<RegionKey, std::vector<size_t>> regions;  // -> the scans that reach it or its margin
  const double margin = 2.0 * params.voxel_size;
  const double reach = params.max_range + margin;
  for (size_t i = 0; i < origins.size(); ++i) {
    const Eigen::Vector2d o = origins[i].head<2>();
    const auto lower = ((o.array() - reach) / region_size).floor().cast<int64_t>();
    const auto upper = ((o.array() + reach) / region_size).floor().cast<int64_t>();
    for (int64_t x = lower.x(); x <= upper.x(); ++x) {
      for (int64_t y = lower.y(); y <= upper.y(); ++y) {
        regions[{x, y}].push_back(i);
      }
    }
  }
  MapChangeDetector::Changes changes;
  for (const auto & [key, scans] : regions) {
    const Eigen::AlignedBox2d region(
      Eigen::Vector2d(key.first, key.second) * region_size,
      Eigen::Vector2d(key.first + 1, key.second + 1) * region_size);
    const Eigen::AlignedBox2d bounds(region.min().array() - margin, region.max().array() + margin);
    MapChangeDetector detector(params, bounds);
    detector.addMap(map(bounds));
    const auto found = detector.detect(scans.size(), [&](size_t i) { return scan(scans[i]); });
    // the region's own voxels (a voxel by its lower corner, as voxelOf)
    auto inRegion = [&](const Eigen::Vector3i & v) {
      const Eigen::Vector2d corner = v.head<2>().cast<double>() * params.voxel_size;
      return (corner.array() >= region.min().array() - 1e-9).all() &&
             (corner.array() < region.max().array() - 1e-9).all();
    };
    for (const auto & v : found.removed) {
      if (inRegion(v)) {
        changes.removed.push_back(v);
      }
    }
  }
  return changes;
}

}  // namespace mapping
}  // namespace amcl_3d

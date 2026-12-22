#include "amcl_3d_mapping/map_change.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "amcl_3d_core/pcd_io.hpp"
#include "parallel_for.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace fs = std::filesystem;

namespace
{
using VoxelSet = std::unordered_set<Eigen::Vector3i, VoxelKeyHash>;

/// Sum of the points of a voxel (zero initialized, unlike a default Eigen vector).
struct PointSum
{
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  size_t count = 0;
};
}  // namespace

MapChangeDetector::MapChangeDetector(const Params & params, const Eigen::AlignedBox2d & bounds)
: params_(params), bounds_(bounds)
{
  if (
    !(params.voxel_size > 0.0) || !(params.max_range > 0.0) || !(params.end_margin >= 0.0) ||
    params.min_observations < 1 || !(params.max_removed_occupancy >= 0.0) || params.min_hits < 1 ||
    !(params.min_added_occupancy >= 0.0) || !(params.point_voxel_size > 0.0)) {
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

bool MapChangeDetector::nearMap(const Eigen::Vector3i & voxel) const
{
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        if (map_.count(voxel + Eigen::Vector3i(dx, dy, dz)) > 0) {
          return true;
        }
      }
    }
  }
  return false;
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
  parallelForDynamic(static_cast<int64_t>(scan_num), 0, [&](int64_t i) {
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
  });
  return passes;
}

MapChangeDetector::Changes MapChangeDetector::detect(
  size_t scan_num, const std::function<ScanRays(size_t)> & scan, bool find_added)
{
  // pass 1: the hits, each voxel once per scan; the voxels away from the map and their points
  std::vector<int> map_hits(map_.size(), 0);
  VoxelTable fresh;
  std::vector<int> fresh_hits;
  std::unordered_map<Eigen::Vector3i, PointSum, VoxelKeyHash> points;  // of the new voxels
  const double range_squared = params_.max_range * params_.max_range;
  for (size_t i = 0; i < scan_num; ++i) {
    const ScanRays rays = scan(i);
    VoxelSet hit;
    for (const auto & p : rays.points) {
      if ((p - rays.origin).squaredNorm() > range_squared || !bounds_.contains(p.head<2>())) {
        continue;
      }
      const Eigen::Vector3i voxel = voxelOf(p);
      const bool first = hit.insert(voxel).second;
      const auto in_map = map_.find(voxel);
      if (in_map != map_.end()) {
        map_hits[in_map->second] += first ? 1 : 0;
        continue;
      }
      if (!find_added || nearMap(voxel)) {
        continue;
      }
      const auto inserted = fresh.emplace(voxel, fresh_hits.size());
      if (inserted.second) {
        fresh_hits.push_back(0);
      }
      fresh_hits[inserted.first->second] += first ? 1 : 0;
      auto & sum = points[(p / params_.point_voxel_size).array().floor().cast<int>()];
      sum.sum += p;
      ++sum.count;
    }
  }

  // pass 2: the rays through the map's voxels and the new ones
  VoxelTable observed = map_;
  for (const auto & [voxel, index] : fresh) {
    observed.emplace(voxel, map_.size() + index);
  }
  const std::vector<int> passes = countPasses(scan_num, scan, observed);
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

  VoxelSet added;
  for (const auto & [voxel, index] : fresh) {
    const int seen = fresh_hits[index] + passes[map_.size() + index];
    if (
      fresh_hits[index] >= params_.min_hits &&
      fresh_hits[index] >= params_.min_added_occupancy * seen) {
      changes.added.push_back(voxel);
      added.insert(voxel);
    }
  }
  for (const auto & [key, sum] : points) {
    const Eigen::Vector3d p = sum.sum / static_cast<double>(sum.count);
    if (added.count(voxelOf(p)) > 0) {
      changes.added_points.push_back(p);
    }
  }
  return changes;
}

MapChangeDetector::Changes detectByRegion(
  const MapChangeDetector::Params & params, double region_size,
  const std::vector<Eigen::Vector3d> & origins, const RegionMap & map,
  const std::function<ScanRays(size_t)> & scan, bool find_added)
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
    map(bounds, [&](const std::vector<Eigen::Vector3d> & points) { detector.addMap(points); });
    const auto found = detector.detect(
      scans.size(), [&](size_t i) { return scan(scans[i]); }, find_added);
    // the region's own voxels and points (a voxel by its lower corner, as voxelOf)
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
    for (const auto & v : found.added) {
      if (inRegion(v)) {
        changes.added.push_back(v);
      }
    }
    for (const auto & p : found.added_points) {
      if (inRegion(detector.voxelOf(p))) {
        changes.added_points.push_back(p);
      }
    }
  }
  return changes;
}

MapUpdateStatistics updateTileMap(
  const TileMap & map, const Eigen::Vector3d & origin, const MapChangeDetector & detector,
  const MapChangeDetector::Changes & changes, const std::string & output,
  const MapUpdateParams & params)
{
  if (fs::exists(output) && fs::equivalent(output, map.directory())) {
    throw std::runtime_error("updateTileMap: the output is the map itself: " + output);
  }
  const double size = map.tileSize();
  using TileKey = std::pair<int64_t, int64_t>;
  auto tileOf = [&](const Eigen::Vector2d & absolute) {
    return TileKey{
      static_cast<int64_t>(std::floor(absolute.x() / size)),
      static_cast<int64_t>(std::floor(absolute.y() / size))};
  };
  std::map<TileKey, size_t> existing;  // tile -> index in the map's tiles
  for (size_t i = 0; i < map.tiles().size(); ++i) {
    existing[tileOf(map.tiles()[i].corner + Eigen::Vector2d::Constant(0.5 * size))] = i;
  }
  // the changes per tile
  struct TileChanges
  {
    size_t removed = 0;
    size_t added = 0;
    std::vector<Eigen::Vector3d> points;  // added, absolute
  };
  std::map<TileKey, TileChanges> tiles;
  const double voxel = detector.params().voxel_size;
  auto centerOf = [&](const Eigen::Vector3i & v) {
    return (v.cast<double>() + Eigen::Vector3d::Constant(0.5)) * voxel + origin;
  };
  VoxelSet removed;
  for (const auto & v : changes.removed) {
    removed.insert(v);
    ++tiles[tileOf(centerOf(v).head<2>())].removed;
  }
  for (const auto & v : changes.added) {
    ++tiles[tileOf(centerOf(v).head<2>())].added;
  }
  for (const auto & p : changes.added_points) {
    const Eigen::Vector3d absolute = p + origin;
    tiles[tileOf(absolute.head<2>())].points.push_back(absolute);
  }

  const std::string tile_directory = output + "/pointcloud_map.pcd";
  fs::create_directories(tile_directory);
  std::ostringstream metadata;
  metadata << "x_resolution: " << size << "\ny_resolution: " << size << '\n';
  std::ofstream report(output + "/changes.csv");
  MapUpdateStatistics statistics;
  std::map<TileKey, bool> written;
  for (const auto & [key, change] : tiles) {
    if (change.removed + change.added < params.min_changed_voxels) {
      continue;
    }
    std::vector<Eigen::Vector3d> points;
    std::string name;
    Eigen::Vector2d corner;
    size_t dropped = 0;
    const auto found = existing.find(key);
    if (found != existing.end()) {
      const auto & tile = map.tiles()[found->second];
      name = tile.name;
      corner = tile.corner;
      for (const auto & p : map.read(found->second)) {
        if (removed.count(detector.voxelOf(p - origin)) > 0) {
          ++dropped;
        } else {
          points.push_back(p);
        }
      }
    } else {
      corner = Eigen::Vector2d(key.first, key.second) * size;
      name = params.prefix + "_" + std::to_string(std::llround(corner.x())) + "_" +
             std::to_string(std::llround(corner.y())) + ".pcd";
      ++statistics.new_tiles;
    }
    points.insert(points.end(), change.points.begin(), change.points.end());
    writePcd(tile_directory + "/" + name, points);
    metadata << name << ": [" << corner.x() << ", " << corner.y() << "]\n";
    report << name << ',' << corner.x() << ',' << corner.y() << ',' << change.removed << ','
           << change.added << ',' << dropped << ',' << change.points.size() << '\n';
    written[key] = true;
    ++statistics.updated_tiles;
    statistics.removed_points += dropped;
    statistics.added_points += change.points.size();
  }
  for (const auto & [key, index] : existing) {
    if (written.count(key) > 0) {
      continue;
    }
    const auto & tile = map.tiles()[index];
    fs::copy_file(
      map.path(index), tile_directory + "/" + tile.name, fs::copy_options::overwrite_existing);
    metadata << tile.name << ": [" << tile.corner.x() << ", " << tile.corner.y() << "]\n";
  }
  statistics.tiles = existing.size() + statistics.new_tiles;
  std::ofstream file(output + "/pointcloud_map_metadata.yaml");
  file << metadata.str();
  if (!file || !report) {
    throw std::runtime_error("cannot write the map update to " + output);
  }
  return statistics;
}

}  // namespace mapping
}  // namespace amcl_3d

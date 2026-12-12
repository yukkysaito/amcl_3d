#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <vector>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Occupancy of a point cloud map on voxel grids of doubling size, for BranchAndBoundSearch.
///
/// Level 0 holds the voxels of `resolution` that contain a map point. A voxel c of level k (size
/// w_k = resolution * 2^k) is occupied if a level 0 voxel b lies in [2^k c, 2^k (c + 2) - 2] on
/// every axis. For a translation t0 on the level k grid and any finer one t0 + j * resolution
/// (j in [0, 2^k) per axis), a point p falls into the level 0 voxel floor((p + t0) / resolution)
/// + j, which lies in that range of c = floor((p + t0) / w_k): an occupied level 0 voxel for some
/// j implies an occupied level k voxel. Counting the points in occupied level k voxels is
/// therefore an upper bound of the count at every translation below t0 (exact, no
/// approximation). Each level 0 voxel marks 1 or 2 voxels per axis on each level.
class MultiResolutionVoxelMap
{
public:
  struct Params
  {
    double resolution = 1.0;  // [m] of level 0
    size_t level_num = 6;     // levels 0 .. level_num - 1
  };

  /// Throws std::invalid_argument for an empty map, a non positive resolution or no level.
  MultiResolutionVoxelMap(const PointCloud & map, const Params & params);

  size_t levelNum() const { return levels_.size(); }
  double resolution() const { return params_.resolution; }
  /// [m] of `level`.
  double voxelSize(size_t level) const;
  bool occupied(size_t level, const Eigen::Vector3i & index) const;
  size_t voxelNum(size_t level) const { return levels_[level].size(); }

  /// Index of the level 0 voxel containing `point`.
  Eigen::Vector3i index(const Eigen::Vector3d & point) const;
  /// Bounds of the level 0 voxels (inclusive).
  const Eigen::Vector3i & minIndex() const { return min_index_; }
  const Eigen::Vector3i & maxIndex() const { return max_index_; }

  /// Set of voxel indices: open addressing with linear probing on packed 64-bit keys.
  class VoxelSet
  {
  public:
    void reserve(size_t size);
    void insert(const Eigen::Vector3i & index);
    bool contains(const Eigen::Vector3i & index) const;
    size_t size() const { return size_; }

  private:
    static uint64_t key(const Eigen::Vector3i & index);
    void grow();
    static constexpr uint64_t kEmpty = ~uint64_t{0};
    std::vector<uint64_t> slots_;
    size_t size_ = 0;
  };

private:
  Params params_;
  std::vector<VoxelSet> levels_;
  Eigen::Vector3i min_index_;
  Eigen::Vector3i max_index_;
};

}  // namespace amcl_3d

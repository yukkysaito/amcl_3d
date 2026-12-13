// Candidate lookup of NdtLikelihood (internal).
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "amcl_3d_core/map/gaussian_voxel_map.hpp"
#include "point_cloud_likelihood/ndt_grid.hpp"

namespace amcl_3d
{
/// The distributions of a GaussianVoxelMap with the measurement noise (Sigma + sigma^2 I) and a
/// grid of cells listing the distributions that may score a point of the cell below the
/// clipping: those whose ellipsoid of the clipping meets the cell, within their voxel grown by the
/// clipping distance across a surface (clipping * sigma). The cell is half the largest voxel, at
/// least the smallest one. The distributions are stored in single precision relative to an origin
/// at the center of the map, in spatial (Morton) order; the cells are hashed (ndt::Table).
class NdtLookup
{
public:
  /// Throws std::invalid_argument if the map extends beyond 2^20 cells from its center or the
  /// lookup exceeds 2^32 entries (a sigma far beyond the voxel size).
  NdtLookup(const GaussianVoxelMap & map, double sigma, double max_mahalanobis_distance);

  /// Squared Mahalanobis distance of a point relative to origin() to its best distribution, at
  /// most `clip`.
  float score(const Eigen::Vector3d & local, float clip) const;

  const Eigen::Vector3d & origin() const { return origin_; }
  double cellSize() const { return cell_size_; }
  size_t cellNum() const { return cell_num_; }
  ndt::Table table() const;
  const std::vector<ndt::Distribution> & distributions() const { return distributions_; }
  const std::vector<uint32_t> & candidates() const { return candidates_; }
  const std::vector<ndt::Slot> & slots() const { return slots_; }
  size_t memoryBytes() const;

private:
  /// Cell key of a point relative to origin_; ndt::kEmptyKey beyond the grid.
  uint64_t cellKey(const Eigen::Vector3d & local) const;

  Eigen::Vector3d origin_;
  double cell_size_;
  size_t cell_num_ = 0;
  std::vector<ndt::Distribution> distributions_;
  std::vector<uint32_t> candidates_;
  std::vector<ndt::Slot> slots_;
};

}  // namespace amcl_3d

// A hash of integer voxel coordinates, for the mapping's voxel tables.
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>

namespace amcl_3d
{
namespace mapping
{
/// The primes of Teschner et al. (2003).
struct VoxelKeyHash
{
  size_t operator()(const Eigen::Vector3i & v) const
  {
    return static_cast<size_t>(
      (static_cast<int64_t>(v.x()) * 73856093) ^ (static_cast<int64_t>(v.y()) * 19349669) ^
      (static_cast<int64_t>(v.z()) * 83492791));
  }
};

}  // namespace mapping
}  // namespace amcl_3d

#include "amcl_3d_core/mapping/voxel_moments_map.hpp"

#include <cmath>
#include <stdexcept>

namespace amcl_3d
{
namespace mapping
{
VoxelMomentsMap::VoxelMomentsMap(const Params & params) : params_(params)
{
  if (!(params.resolution > 0.0) || params.min_point_num == 0) {
    throw std::invalid_argument("VoxelMomentsMap: resolution and min_point_num must be positive");
  }
}

size_t VoxelMomentsMap::Hash::operator()(const Eigen::Vector3i & v) const
{
  // the primes of Teschner et al. (2003)
  return static_cast<size_t>(
    (static_cast<int64_t>(v.x()) * 73856093) ^ (static_cast<int64_t>(v.y()) * 19349669) ^
    (static_cast<int64_t>(v.z()) * 83492791));
}

Eigen::Vector3i VoxelMomentsMap::voxelOf(const Eigen::Vector3d & point) const
{
  return (point / params_.resolution).array().floor().cast<int>();
}

Eigen::Vector3d VoxelMomentsMap::centerOf(const Eigen::Vector3i & voxel) const
{
  return (voxel.cast<double>().array() + 0.5).matrix() * params_.resolution;
}

void VoxelMomentsMap::accumulate(const std::vector<Eigen::Vector3d> & points, double sign)
{
  for (const auto & point : points) {
    const Eigen::Vector3i voxel = voxelOf(point);
    Moments & m = voxels_[voxel];
    const Eigen::Vector3d d = point - centerOf(voxel);
    m.count += sign;
    m.sum += sign * d;
    m.outer += sign * d * d.transpose();
    if (m.count < 0.5) {  // every point removed (the count is exact, the sums up to rounding)
      voxels_.erase(voxel);
    }
  }
}

void VoxelMomentsMap::distributions(
  std::vector<Distribution> & distributions, std::vector<Eigen::Vector3i> & voxels) const
{
  distributions.clear();
  voxels.clear();
  for (const auto & [voxel, m] : voxels_) {
    if (m.count < static_cast<double>(params_.min_point_num) - 0.5) {
      continue;
    }
    const Eigen::Vector3d mean = m.sum / m.count;
    Distribution d;
    d.mean = centerOf(voxel) + mean;
    d.covariance = m.outer / m.count - mean * mean.transpose();
    d.point_num = static_cast<size_t>(std::lround(m.count));
    distributions.push_back(d);
    voxels.push_back(voxel);
  }
}

}  // namespace mapping
}  // namespace amcl_3d

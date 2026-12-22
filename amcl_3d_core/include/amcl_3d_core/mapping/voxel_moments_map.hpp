// The local map of the mapping odometry: normal distributions of points in voxels that points can
// be added to and removed from.
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace amcl_3d
{
namespace mapping
{
/// Normal distributions of the points in fixed voxels, kept as the moments of the points (count,
/// sum, sum of outer products, relative to the voxel center), so that the points of a keyframe can
/// be added and later removed exactly: a sliding window over the keyframes without rebuilding.
class VoxelMomentsMap
{
public:
  struct Params
  {
    double resolution = 1.0;   // [m] voxel size
    size_t min_point_num = 6;  // voxels with fewer points have no distribution
  };

  struct Distribution
  {
    Eigen::Vector3d mean;
    Eigen::Matrix3d covariance;  // maximum likelihood estimate (divided by the point count)
    size_t point_num;
  };

  /// Throws std::invalid_argument for non positive parameters.
  explicit VoxelMomentsMap(const Params & params);

  /// Adds points (map frame).
  void add(const std::vector<Eigen::Vector3d> & points) { accumulate(points, 1.0); }
  /// Removes points added before (the same values): the voxels return to their moments without
  /// them.
  void remove(const std::vector<Eigen::Vector3d> & points) { accumulate(points, -1.0); }

  /// The distributions of the voxels with at least min_point_num points, with their voxel indices.
  void distributions(
    std::vector<Distribution> & distributions, std::vector<Eigen::Vector3i> & voxels) const;

  const Params & params() const { return params_; }
  size_t voxelNum() const { return voxels_.size(); }

private:
  struct Moments
  {
    double count = 0.0;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d outer = Eigen::Matrix3d::Zero();  // sum of (p - center)(p - center)^T
  };
  struct Hash
  {
    size_t operator()(const Eigen::Vector3i & v) const;
  };

  void accumulate(const std::vector<Eigen::Vector3d> & points, double sign);
  Eigen::Vector3i voxelOf(const Eigen::Vector3d & point) const;
  Eigen::Vector3d centerOf(const Eigen::Vector3i & voxel) const;

  Params params_;
  std::unordered_map<Eigen::Vector3i, Moments, Hash> voxels_;
};

}  // namespace mapping
}  // namespace amcl_3d

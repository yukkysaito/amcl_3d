#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <string>
#include <vector>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Normal distributions of the map points in voxels, the map representation of NDT (Biber &
/// Strasser, 2003; Magnusson, 2009). Sparse: only voxels with enough points are stored. Immutable
/// once built.
///
/// Adaptive (min_resolution < resolution): a voxel whose points are neither planar nor linear is
/// split into its 8 octants, recursively down to min_resolution, so that each distribution follows
/// one surface (as the adaptive Gaussian maps of LiDAR localization, and VoxelMap). Planes stay one
/// large distribution; corners, poles and vegetation get small ones.
class GaussianVoxelMap
{
public:
  struct Params
  {
    double resolution = 1.0;  // [m] voxel size
    /// [m] smallest voxel of the adaptive split, resolution / 2^n; 0 or resolution: no split
    /// (every voxel one size).
    double min_resolution = 0.0;
    /// A voxel stays one distribution when its points are planar (smallest eigenvalue of the
    /// covariance <= max_flatness * the middle one) or linear (middle <= max_flatness * largest).
    double max_flatness = 0.05;
    size_t min_point_num = 6;  // voxels with fewer points are dropped
  };

  struct Voxel
  {
    Eigen::Vector3d corner;  // smallest coordinates
    double size;             // [m] edge length
    Eigen::Vector3d mean;
    Eigen::Matrix3d covariance;  // maximum likelihood estimate (divided by the point count)
    size_t point_num;
  };

  /// Throws std::invalid_argument for non positive parameters or a min_resolution that is neither
  /// 0 nor resolution / 2^n.
  static void validate(const Params & params);

  /// Throws std::invalid_argument if validate() fails, for a cloud beyond the grid range
  /// (2^30 voxels from the origin) or a cloud with no voxel of min_point_num points.
  GaussianVoxelMap(const PointCloud & cloud, const Params & params);

  const std::vector<Voxel> & voxels() const { return voxels_; }
  /// The parameters, min_resolution resolved (resolution for 0).
  const Params & params() const { return params_; }
  std::string description() const;

private:
  Params params_;
  std::vector<Voxel> voxels_;
};

}  // namespace amcl_3d

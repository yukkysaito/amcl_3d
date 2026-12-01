#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <limits>
#include <vector>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Preprocesses a scan in the base frame before the likelihood evaluation:
///   1. drops non-finite points
///   2. keeps points with min_range <= |p| <= max_range and min_z <= z <= max_z
///      (e.g. removes close and far, noisy returns) and outside exclude_box (e.g. the vehicle body)
///   3. voxel grid downsampling to the centroid of each voxel, which makes the density uniform so
///      that nearby ground points do not dominate the likelihood
/// The default parameters pass every finite point through.
class ScanFilter
{
public:
  struct Params
  {
    double min_range = 0.0;                                 // [m]
    double max_range = std::numeric_limits<double>::max();  // [m]
    double min_z = std::numeric_limits<double>::lowest();   // [m]
    double max_z = std::numeric_limits<double>::max();      // [m]
    double voxel_size = 0.0;                                // [m] 0 disables downsampling
    /// Points inside are dropped, e.g. the vehicle body, which raw scans of a large vehicle see
    /// beyond min_range. Empty (the default): none.
    Eigen::AlignedBox3d exclude_box;
  };

  ScanFilter() = default;
  explicit ScanFilter(const Params & params) : params_(params) {}

  /// keeps() then downsample().
  std::vector<Eigen::Vector3d> apply(const PointCloud & scan) const;
  /// Steps 1 and 2: whether the point passes. For a deskewed scan this applies to the points as
  /// fired (the vehicle body moves with the base), before deskewing.
  bool keeps(const Eigen::Vector3d & point) const;
  /// Step 3.
  std::vector<Eigen::Vector3d> downsample(std::vector<Eigen::Vector3d> points) const;

private:
  Params params_;
};

}  // namespace amcl_3d

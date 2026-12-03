#pragma once

#include <Eigen/Core>
#include <vector>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// How well a scan constrains each direction of the pose, from its geometry alone (no map):
/// sum over the points on locally planar surfaces of J^T J with J = [n^T, (p x n)^T], n the
/// surface normal at point p (base frame), i.e. the Gauss-Newton information of point-to-plane
/// residuals with unit weights (as in degeneracy-aware ICP: Zhang et al., ICRA 2016; Tuna et al.,
/// T-RO 2023). A scan in a straight tunnel or corridor sees walls, ceiling and road, whose
/// normals are all perpendicular to the axis: the information along the axis is near zero, and the
/// position along it comes from the prediction only. Objects not in the map count as well, since
/// the map is not used.
struct ScanConstraintParams
{
  /// Normals from the covariance of each point's neighbor_num nearest points within
  /// max_neighbor_distance; a point with fewer than 5 such neighbors, or whose neighborhood is not
  /// planar (smallest eigenvalue above max_planarity times the middle one, or a line), is
  /// skipped.
  size_t neighbor_num = 10;
  double max_neighbor_distance = 5.0;  // [m] e.g. sparse, downsampled scans
  double max_planarity = 0.1;
};

/// 6x6 information of the local perturbation x, y, z, roll, pitch, yaw (base frame) of the scan.
Matrix6d scanConstraints(
  const std::vector<Eigen::Vector3d> & points, const ScanConstraintParams & params = {});

/// The least constrained direction of the position under `information` (e.g. scanConstraints()):
/// the eigenvector of the smallest eigenvalue of the position block (a unit vector in the base
/// frame), and that eigenvalue over the largest one, in [0, 1]: near 0 along a tunnel, 0.1 or more
/// in a street (the orientation held fixed).
struct WeakestDirection
{
  Eigen::Vector3d direction = Eigen::Vector3d::UnitX();
  double ratio = 0.0;
};
WeakestDirection weakestPositionDirection(const Matrix6d & information);

}  // namespace amcl_3d

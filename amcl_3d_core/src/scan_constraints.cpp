#include "amcl_3d_core/scan_constraints.hpp"

#include <pcl/kdtree/kdtree_flann.h>

#include <Eigen/Eigenvalues>
#include <algorithm>

namespace amcl_3d
{
Matrix6d scanConstraints(
  const std::vector<Eigen::Vector3d> & points, const ScanConstraintParams & params)
{
  constexpr size_t kMinNeighborNum = 5;
  Matrix6d information = Matrix6d::Zero();
  if (points.size() < kMinNeighborNum || params.neighbor_num < kMinNeighborNum) {
    return information;
  }
  PointCloud::Ptr cloud(new PointCloud);
  cloud->reserve(points.size());
  for (const auto & p : points) {
    cloud->push_back(pcl::PointXYZ(
      static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())));
  }
  pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
  kdtree.setInputCloud(cloud);

  const double max_squared_distance = params.max_neighbor_distance * params.max_neighbor_distance;
  std::vector<int> indices;
  std::vector<float> squared_distances;
  for (size_t i = 0; i < points.size(); ++i) {
    const int found = kdtree.nearestKSearch(
      (*cloud)[i], static_cast<int>(params.neighbor_num), indices, squared_distances);
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    Eigen::Matrix3d second_moment = Eigen::Matrix3d::Zero();
    size_t count = 0;
    for (int k = 0; k < found; ++k) {
      if (squared_distances[static_cast<size_t>(k)] <= max_squared_distance) {
        const Eigen::Vector3d & q = points[static_cast<size_t>(indices[static_cast<size_t>(k)])];
        mean += q;
        second_moment += q * q.transpose();
        ++count;
      }
    }
    if (count < kMinNeighborNum) {
      continue;
    }
    mean /= static_cast<double>(count);
    const Eigen::Matrix3d covariance =
      second_moment / static_cast<double>(count) - mean * mean.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    const Eigen::Vector3d eigenvalues = solver.eigenvalues();     // increasing
    const bool line = !(eigenvalues(1) > 1e-6 * eigenvalues(2));  // no normal
    if (line || !(eigenvalues(0) <= params.max_planarity * eigenvalues(1))) {
      continue;
    }
    const Eigen::Vector3d normal = solver.eigenvectors().col(0);
    Vector6d jacobian;
    jacobian << normal, points[i].cross(normal);
    information += jacobian * jacobian.transpose();
  }
  return information;
}

WeakestDirection weakestPositionDirection(const Matrix6d & information)
{
  const Eigen::Matrix3d position = information.topLeftCorner<3, 3>();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(
    0.5 * (position + position.transpose()));
  WeakestDirection weakest;
  weakest.direction = solver.eigenvectors().col(0);  // eigenvalues in increasing order
  const double largest = solver.eigenvalues()(2);
  weakest.ratio = largest > 0.0 ? std::max(0.0, solver.eigenvalues()(0)) / largest : 0.0;
  return weakest;
}

}  // namespace amcl_3d

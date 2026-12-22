// Trajectory metrics shared by the mapping tools.
#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>

#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/types.hpp"

namespace trajectory_metrics
{
using amcl_3d::Pose;

/// Drift over `segment` of the path (KITTI's metric): for each start frame, the frame `segment`
/// metres further along the reference path; the relative pose error between the two, translation
/// [% of the segment] and rotation [deg per 100 m], averaged.
struct Drift
{
  double translation = 0.0;  // [%]
  double rotation = 0.0;     // [deg / 100 m]
  size_t pairs = 0;
};
inline Drift drift(
  const std::vector<Pose> & reference, const std::vector<Pose> & estimate, double segment)
{
  std::vector<double> path(reference.size(), 0.0);
  for (size_t i = 1; i < reference.size(); ++i) {
    path[i] = path[i - 1] + (reference[i].position - reference[i - 1].position).norm();
  }
  Drift result;
  size_t j = 0;
  for (size_t i = 0; i < reference.size(); i += 10) {
    j = std::max(j, i);
    while (j < reference.size() && path[j] - path[i] < segment) {
      ++j;
    }
    if (j >= reference.size()) {
      break;
    }
    const amcl_3d::Vector6d truth = amcl_3d::localDifference(reference[j], reference[i]);
    const amcl_3d::Vector6d moved = amcl_3d::localDifference(estimate[j], estimate[i]);
    const Pose truth_pose = amcl_3d::retract(Pose{}, truth);
    const Pose moved_pose = amcl_3d::retract(Pose{}, moved);
    const amcl_3d::Vector6d error = amcl_3d::localDifference(moved_pose, truth_pose);
    result.translation += error.head<3>().norm() / segment * 100.0;
    result.rotation += error.tail<3>().norm() * 180.0 / M_PI / segment * 100.0;
    ++result.pairs;
  }
  if (result.pairs > 0) {
    result.translation /= static_cast<double>(result.pairs);
    result.rotation /= static_cast<double>(result.pairs);
  }
  return result;
}
/// RMSE of the positions after the rigid motion that best fits `estimate` to `reference`
/// (Umeyama, without scale): the absolute trajectory error as SLAM benchmarks report it, which a
/// tilt at the start does not inflate.
inline double alignedRmse(const std::vector<Pose> & reference, const std::vector<Pose> & estimate)
{
  const size_t n = std::min(reference.size(), estimate.size());
  if (n == 0) {
    return 0.0;
  }
  Eigen::Vector3d mean_reference = Eigen::Vector3d::Zero(), mean_estimate = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < n; ++i) {
    mean_reference += reference[i].position;
    mean_estimate += estimate[i].position;
  }
  mean_reference /= static_cast<double>(n);
  mean_estimate /= static_cast<double>(n);
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < n; ++i) {
    covariance +=
      (reference[i].position - mean_reference) * (estimate[i].position - mean_estimate).transpose();
  }
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(
    covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d sign = Eigen::Matrix3d::Identity();
  sign(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0 ? -1.0 : 1.0;
  const Eigen::Matrix3d rotation = svd.matrixU() * sign * svd.matrixV().transpose();
  double squared = 0.0;
  for (size_t i = 0; i < n; ++i) {
    squared +=
      (rotation * (estimate[i].position - mean_estimate) + mean_reference - reference[i].position)
        .squaredNorm();
  }
  return std::sqrt(squared / static_cast<double>(n));
}
}  // namespace trajectory_metrics

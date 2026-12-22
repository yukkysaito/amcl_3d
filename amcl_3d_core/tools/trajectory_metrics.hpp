// Trajectory metrics shared by the mapping tools.
#pragma once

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
}  // namespace trajectory_metrics

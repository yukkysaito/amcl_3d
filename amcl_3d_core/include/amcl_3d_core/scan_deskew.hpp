#pragma once

#include <Eigen/Core>
#include <vector>

#include "amcl_3d_core/twist_history.hpp"
#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Motion compensation (deskewing) of a scan: a spinning LiDAR fires its points over a sweep
/// (~0.1 s) while the base moves, so a scan in the base frame is distorted by that motion (1 m at
/// 10 m/s, 2 deg at 0.3 rad/s). Each point, seen in the base frame at stamp + times[i], is moved
/// into the base frame at `stamp` with the base motion integrated from `twists` (the angular
/// velocity bias subtracted, as in the prediction). The motion is sampled every `resolution`
/// seconds over the span of the times (each point takes the nearest sample: < 1 cm at 20 m/s with
/// 1 ms). Requires times.size() == scan.size().
PointCloud deskewScan(
  const PointCloud & scan, const std::vector<float> & times, const Time & stamp,
  const TwistHistory & twists, const Eigen::Vector3d & angular_velocity_bias,
  double resolution = 1e-3);

}  // namespace amcl_3d

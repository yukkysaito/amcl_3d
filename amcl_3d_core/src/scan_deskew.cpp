#include "amcl_3d_core/scan_deskew.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "amcl_3d_core/motion_model/twist_motion_model.hpp"

namespace amcl_3d
{
PointCloud deskewScan(
  const PointCloud & scan, const std::vector<float> & times, const Time & stamp,
  const TwistHistory & twists, const Eigen::Vector3d & angular_velocity_bias, double resolution)
{
  if (times.size() != scan.size()) {
    throw std::invalid_argument("deskewScan: one time per point is required");
  }
  if (!(resolution > 0.0)) {
    throw std::invalid_argument("deskewScan: resolution must be positive");
  }
  if (scan.empty()) {
    return scan;
  }
  const auto [min_time, max_time] = std::minmax_element(times.begin(), times.end());
  const double first = std::min(0.0, static_cast<double>(*min_time));
  const double last = std::max(0.0, static_cast<double>(*max_time));
  const auto sample_num = static_cast<size_t>(std::ceil((last - first) / resolution)) + 1;

  // pose of the base at first + k * resolution, in the frame of the base at `first`
  std::vector<Eigen::Isometry3d> poses(sample_num);
  Pose pose;
  const auto to_time = [&](double seconds) {
    return Time{stamp.nanoseconds + static_cast<int64_t>(std::llround(seconds * 1e9))};
  };
  for (size_t k = 0; k < sample_num; ++k) {
    if (k > 0) {
      twists.integrate(
        to_time(first + static_cast<double>(k - 1) * resolution),
        to_time(first + static_cast<double>(k) * resolution), [&](Twist twist, double dt) {
          twist.angular -= angular_velocity_bias;
          pose = TwistMotionModel::integrate(pose, twist, dt);
        });
    }
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear() = pose.orientation.toRotationMatrix();
    transform.translation() = pose.position;
    poses[k] = transform;
  }
  const auto index_of = [&](double seconds) {
    const auto k = static_cast<long>(std::lround((seconds - first) / resolution));
    return static_cast<size_t>(std::clamp<long>(k, 0, static_cast<long>(sample_num) - 1));
  };
  const Eigen::Isometry3d stamp_from_first = poses[index_of(0.0)].inverse();

  PointCloud deskewed;
  deskewed.reserve(scan.size());
  for (size_t i = 0; i < scan.size(); ++i) {
    const auto & p = scan[i];
    const Eigen::Vector3d q =
      stamp_from_first * (poses[index_of(times[i])] * Eigen::Vector3d(p.x, p.y, p.z));
    deskewed.push_back(pcl::PointXYZ(
      static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z())));
  }
  deskewed.header = scan.header;
  return deskewed;
}

}  // namespace amcl_3d

#include "amcl_3d_core/mapping/submap_optimization.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <stdexcept>
#include <unordered_map>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace
{
Pose inverse(const Pose & pose)
{
  Pose result;
  result.orientation = pose.orientation.conjugate();
  result.position = -(result.orientation * pose.position);
  return result;
}

Matrix6d diagonalInformation(double translation_sigma, double tilt_sigma, double yaw_sigma)
{
  Vector6d sigma;
  sigma << Eigen::Vector3d::Constant(translation_sigma), tilt_sigma, tilt_sigma, yaw_sigma;
  return sigma.cwiseAbs2().cwiseInverse().asDiagonal();
}

std::unordered_map<int, size_t> indexOf(const std::vector<SubmapInfo> & submaps)
{
  std::unordered_map<int, size_t> index;
  for (size_t i = 0; i < submaps.size(); ++i) {
    index[submaps[i].id] = i;
  }
  return index;
}
}  // namespace

SubmapOptimizationResult optimizeSubmaps(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  const std::vector<GnssMeasurement> & gnss, const SubmapOptimizationParams & params)
{
  SubmapOptimizationResult result;
  PoseGraph graph(params.graph);
  for (const auto & s : submaps) {
    graph.addNode(s.origin);
  }
  if (submaps.empty()) {
    return result;
  }
  if (params.anchor) {
    graph.addPrior(
      0, submaps.front().origin,
      diagonalInformation(
        params.anchor_translation_sigma, params.anchor_rotation_sigma,
        params.anchor_rotation_sigma));
  }
  for (size_t i = 1; i < submaps.size(); ++i) {
    const Pose & from = submaps[i - 1].origin;
    const Pose & to = submaps[i].origin;
    const double distance = (to.position - from.position).norm();
    graph.addBetween(
      i - 1, i, compose(inverse(from), to),
      diagonalInformation(
        params.translation_sigma + params.translation_drift * distance,
        params.rotation_sigma + params.tilt_drift * distance,
        params.rotation_sigma + params.yaw_drift * distance));
  }

  const auto index = indexOf(submaps);
  for (const auto & k : keyframes) {
    if (index.count(k.submap) == 0) {
      throw std::invalid_argument("optimizeSubmaps: a keyframe of an unknown submap");
    }
  }
  graph.setPositionBias(params.gnss_bias_mean, params.gnss_bias_sigma);
  const auto interval = static_cast<int64_t>(params.gnss_interval * 1e9);
  int64_t last = 0;
  for (const auto & g : gnss) {
    if (result.gnss_num > 0 && g.stamp - last < interval) {
      continue;
    }
    // the keyframes around the measurement
    const auto next = std::lower_bound(
      keyframes.begin(), keyframes.end(), g.stamp,
      [](const Keyframe & k, int64_t stamp) { return k.stamp < stamp; });
    if (next == keyframes.begin() || next == keyframes.end()) {
      continue;
    }
    const Keyframe & before = *(next - 1);
    const double t =
      static_cast<double>(g.stamp - before.stamp) / static_cast<double>(next->stamp - before.stamp);
    const Eigen::Vector3d position = (1.0 - t) * before.pose.position + t * next->pose.position;
    Eigen::LLT<Eigen::Matrix3d> covariance(g.covariance);
    if (covariance.info() != Eigen::Success) {
      continue;  // not positive definite
    }
    const size_t node = index.at(before.submap);
    const Pose & origin = submaps[node].origin;
    graph.addPosition(
      node, origin.orientation.conjugate() * (position - origin.position), g.position,
      covariance.solve(Eigen::Matrix3d::Identity()));
    last = g.stamp;
    ++result.gnss_num;
  }

  result.summary = graph.optimize();
  for (size_t i = 0; i < submaps.size(); ++i) {
    result.poses.push_back(graph.pose(i));
  }
  result.gnss_bias = graph.positionBias();
  for (const bool inlier : graph.positionInliers()) {
    result.gnss_inliers += inlier ? 1 : 0;
  }
  return result;
}

std::vector<Keyframe> moveKeyframes(
  const std::vector<SubmapInfo> & submaps, const std::vector<Pose> & poses,
  const std::vector<Keyframe> & keyframes)
{
  const auto index = indexOf(submaps);
  std::vector<Keyframe> moved = keyframes;
  for (auto & k : moved) {
    const size_t i = index.at(k.submap);
    k.pose = compose(poses.at(i), compose(inverse(submaps[i].origin), k.pose));
  }
  return moved;
}

}  // namespace mapping
}  // namespace amcl_3d

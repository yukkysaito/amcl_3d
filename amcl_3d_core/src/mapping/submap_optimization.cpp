#include "amcl_3d_core/mapping/submap_optimization.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <unordered_map>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace
{
Matrix6d diagonalInformation(double translation_sigma, double tilt_sigma, double yaw_sigma)
{
  Vector6d sigma;
  sigma << Eigen::Vector3d::Constant(translation_sigma), tilt_sigma, tilt_sigma, yaw_sigma;
  return sigma.cwiseAbs2().cwiseInverse().asDiagonal();
}

constexpr size_t kMinGravitySamples = 10;
constexpr int64_t kSpeedDifferenceSpan = 250000000;  // [ns] each side, for d(speed)/dt

/// The speed at `stamp`, linear between the samples, held beyond them.
double speedAt(const std::vector<SpeedSample> & speed, int64_t stamp)
{
  const auto next = std::lower_bound(
    speed.begin(), speed.end(), stamp,
    [](const SpeedSample & s, int64_t t) { return s.stamp < t; });
  if (next == speed.begin()) {
    return next->speed;
  }
  if (next == speed.end()) {
    return speed.back().speed;
  }
  const auto & before = *(next - 1);
  const double t =
    static_cast<double>(stamp - before.stamp) / static_cast<double>(next->stamp - before.stamp);
  return (1.0 - t) * before.speed + t * next->speed;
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

std::vector<SubmapGravity> measureGravity(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  const std::vector<ImuSample> & imu, const std::vector<SpeedSample> & speed)
{
  std::vector<SubmapGravity> result;
  if (speed.empty()) {
    return result;
  }
  const auto index = indexOf(submaps);
  std::vector<Eigen::Vector3d> sums(submaps.size(), Eigen::Vector3d::Zero());
  std::vector<size_t> counts(submaps.size(), 0);
  for (const auto & sample : imu) {
    // the keyframe at or before the sample, of the submap whose time span holds it
    const auto next = std::upper_bound(
      keyframes.begin(), keyframes.end(), sample.stamp,
      [](int64_t t, const Keyframe & k) { return t < k.stamp; });
    if (next == keyframes.begin()) {
      continue;
    }
    const Keyframe & keyframe = *(next - 1);
    const auto found = index.find(keyframe.submap);
    if (found == index.end() || sample.stamp > submaps[found->second].last_stamp) {
      continue;
    }
    const double v = speedAt(speed, sample.stamp);
    const double acceleration = (speedAt(speed, sample.stamp + kSpeedDifferenceSpan) -
                                 speedAt(speed, sample.stamp - kSpeedDifferenceSpan)) /
                                (2.0 * kSpeedDifferenceSpan * 1e-9);
    const Eigen::Vector3d & w = sample.angular_velocity;
    const Eigen::Vector3d motion(acceleration, w.z() * v, -w.y() * v);
    const Eigen::Vector3d up = sample.linear_acceleration - motion;
    if (up.norm() < 1.0) {
      continue;  // not a usable specific force (e.g. a missing sample)
    }
    const Pose & origin = submaps[found->second].origin;
    sums[found->second] +=
      origin.orientation.conjugate() * (keyframe.pose.orientation * up.normalized());
    ++counts[found->second];
  }
  for (size_t i = 0; i < submaps.size(); ++i) {
    if (counts[i] >= kMinGravitySamples) {
      result.push_back({i, sums[i].normalized(), counts[i]});
    }
  }
  return result;
}

SubmapOptimizationResult optimizeSessions(
  const std::vector<Session> & sessions, const std::vector<Loop> & loops,
  const SubmapOptimizationParams & params, const std::vector<Pose> * initial,
  const std::vector<bool> * fixed)
{
  SubmapOptimizationResult result;
  std::vector<size_t> first;  // index of each session's first submap
  std::vector<Pose> poses;    // the estimate of each submap
  for (const auto & session : sessions) {
    first.push_back(poses.size());
    for (const auto & s : session.submaps) {
      poses.push_back(s.origin);
    }
  }
  const size_t submap_num = poses.size();
  if (
    (initial != nullptr && initial->size() != submap_num) ||
    (fixed != nullptr && fixed->size() != submap_num)) {
    throw std::invalid_argument("optimizeSessions: an initial pose and a flag per submap expected");
  }
  if (initial != nullptr) {
    poses = *initial;
  }
  for (const auto & loop : loops) {
    if (loop.from >= submap_num || loop.to >= submap_num) {
      throw std::invalid_argument("optimizeSessions: a loop of an unknown submap");
    }
  }
  result.poses = poses;
  if (
    submap_num == 0 ||
    (fixed != nullptr && std::find(fixed->begin(), fixed->end(), false) == fixed->end())) {
    return result;  // nothing to optimize
  }

  // the graph's nodes: the free submaps and the fixed ones a factor relates to a free one
  auto isFree = [&](size_t i) { return fixed == nullptr || !(*fixed)[i]; };
  constexpr size_t kNone = std::numeric_limits<size_t>::max();
  std::vector<size_t> node(submap_num, kNone);
  auto relates = [&](size_t a, size_t b) { return isFree(a) || isFree(b); };
  std::vector<bool> included(submap_num);
  for (size_t i = 0; i < submap_num; ++i) {
    included[i] = isFree(i);
  }
  for (size_t s = 0; s < sessions.size(); ++s) {
    for (size_t i = first[s] + 1; i < first[s] + sessions[s].submaps.size(); ++i) {
      if (relates(i - 1, i)) {
        included[i - 1] = included[i] = true;
      }
    }
  }
  for (const auto & loop : loops) {
    if (relates(loop.from, loop.to)) {
      included[loop.from] = included[loop.to] = true;
    }
  }
  PoseGraph graph(params.graph);
  for (size_t i = 0; i < submap_num; ++i) {
    if (included[i]) {
      node[i] = graph.addNode(poses[i]);
    }
  }

  // the priors: the anchor, the sessions', the fixed submaps'
  for (size_t s = 0; s < sessions.size(); ++s) {
    const auto & submaps = sessions[s].submaps;
    if (submaps.empty() || !isFree(first[s])) {
      continue;
    }
    if (s == 0 && params.anchor) {
      graph.addPrior(
        node[first[s]], submaps.front().origin,
        diagonalInformation(
          params.anchor_translation_sigma, params.anchor_rotation_sigma,
          params.anchor_rotation_sigma));
    } else if (s > 0 && sessions[s].gnss.empty()) {
      graph.addPrior(
        node[first[s]], submaps.front().origin,
        diagonalInformation(
          params.session_translation_sigma, params.session_rotation_sigma,
          params.session_rotation_sigma));
    }
  }
  const Matrix6d held = diagonalInformation(1e-6, 1e-8, 1e-8);
  for (size_t i = 0; i < submap_num; ++i) {
    if (included[i] && !isFree(i)) {
      graph.addPrior(node[i], poses[i], held);
    }
  }
  // the betweens: the odometry's, then the loops'
  size_t odometry_num = 0;
  for (size_t s = 0; s < sessions.size(); ++s) {
    const auto & submaps = sessions[s].submaps;
    for (size_t i = 1; i < submaps.size(); ++i) {
      if (!relates(first[s] + i - 1, first[s] + i)) {
        continue;
      }
      const Pose & from = submaps[i - 1].origin;
      const Pose & to = submaps[i].origin;
      const double distance = (to.position - from.position).norm();
      graph.addBetween(
        node[first[s] + i - 1], node[first[s] + i], compose(inverse(from), to),
        diagonalInformation(
          params.translation_sigma + params.translation_drift * distance,
          params.rotation_sigma + params.tilt_drift * distance,
          params.rotation_sigma + params.yaw_drift * distance));
      ++odometry_num;
    }
  }

  graph.setPositionBias(params.gnss_bias_mean, params.gnss_bias_sigma);
  const auto interval = static_cast<int64_t>(params.gnss_interval * 1e9);
  for (size_t s = 0; s < sessions.size(); ++s) {
    const auto & session = sessions[s];
    const auto index = indexOf(session.submaps);
    for (const auto & k : session.keyframes) {
      if (index.count(k.submap) == 0) {
        throw std::invalid_argument("optimizeSessions: a keyframe of an unknown submap");
      }
    }
    const auto & keyframes = session.keyframes;
    size_t used = 0;
    int64_t last = 0;
    for (const auto & g : session.gnss) {
      if (used > 0 && g.stamp - last < interval) {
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
      const double t = static_cast<double>(g.stamp - before.stamp) /
                       static_cast<double>(next->stamp - before.stamp);
      const Eigen::Vector3d position = (1.0 - t) * before.pose.position + t * next->pose.position;
      Eigen::LLT<Eigen::Matrix3d> covariance(g.covariance);
      if (covariance.info() != Eigen::Success) {
        continue;  // not positive definite
      }
      const size_t i = index.at(before.submap);
      if (!isFree(first[s] + i)) {
        continue;
      }
      const Pose & origin = session.submaps[i].origin;
      graph.addPosition(
        node[first[s] + i], origin.orientation.conjugate() * (position - origin.position),
        g.position, covariance.solve(Eigen::Matrix3d::Identity()));
      last = g.stamp;
      ++used;
    }
    result.gnss_num += used;
  }

  for (const auto & loop : loops) {
    if (relates(loop.from, loop.to)) {
      graph.addBetween(node[loop.from], node[loop.to], loop.relative, loop.information, true);
    }
  }
  if (params.gravity) {
    graph.setGravityAlignment(params.gravity_alignment_sigma, params.gravity_alignment_mean);
    const Eigen::Matrix3d information =
      Eigen::Matrix3d::Identity() / (params.gravity_sigma * params.gravity_sigma);
    for (size_t s = 0; s < sessions.size(); ++s) {
      for (const auto & g : sessions[s].gravity) {
        if (isFree(first[s] + g.submap)) {
          graph.addGravity(node[first[s] + g.submap], g.up, information);
          ++result.gravity_num;
        }
      }
    }
  }

  result.summary = graph.optimize();
  for (size_t i = 0; i < submap_num; ++i) {
    if (isFree(i)) {
      result.poses[i] = graph.pose(node[i]);
    }
  }
  result.gnss_bias = graph.positionBias();
  for (const bool inlier : graph.positionInliers()) {
    result.gnss_inliers += inlier ? 1 : 0;
  }
  for (const bool inlier : graph.gravityInliers()) {
    result.gravity_inliers += inlier ? 1 : 0;
  }
  result.gravity_alignment = graph.gravityAlignment();
  const auto between_inliers = graph.betweenInliers();
  for (size_t i = odometry_num; i < between_inliers.size(); ++i) {
    ++result.loop_num;
    result.loop_inliers += between_inliers[i] ? 1 : 0;
  }
  return result;
}

SubmapOptimizationResult optimizeSubmaps(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  const SubmapMeasurements & measurements, const SubmapOptimizationParams & params)
{
  Session session{submaps, keyframes, measurements.gnss, {}};
  if (params.gravity) {
    session.gravity = measureGravity(submaps, keyframes, measurements.imu, measurements.speed);
  }
  return optimizeSessions({session}, measurements.loops, params);
}

SubmapOptimizationResult optimizeSubmapsWithLoops(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  SubmapMeasurements measurements, const SubmapOptimizationParams & params, LoopDetector & detector,
  int rounds, std::vector<Loop> * loops)
{
  const std::vector<Loop> given = measurements.loops;
  auto result = optimizeSubmaps(submaps, keyframes, measurements, params);
  std::vector<std::pair<size_t, size_t>> pairs;
  for (int round = 0; round < rounds; ++round) {
    std::vector<Loop> found = detector.detect(result.poses);
    std::vector<std::pair<size_t, size_t>> found_pairs;
    for (const auto & loop : found) {
      found_pairs.emplace_back(loop.from, loop.to);
    }
    measurements.loops = given;
    measurements.loops.insert(measurements.loops.end(), found.begin(), found.end());
    result = optimizeSubmaps(submaps, keyframes, measurements, params);
    if (loops != nullptr) {
      *loops = found;
    }
    if (found_pairs == pairs) {
      break;
    }
    pairs = found_pairs;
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

#include "amcl_3d_mapping/submap_optimization.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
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

/// The keyframe at or before `stamp` and the position interpolated to the next one; null outside
/// the keyframes' time span.
const Keyframe * positionAt(
  const std::vector<Keyframe> & keyframes, int64_t stamp, Eigen::Vector3d & position)
{
  const auto next = std::lower_bound(
    keyframes.begin(), keyframes.end(), stamp,
    [](const Keyframe & k, int64_t t) { return k.stamp < t; });
  if (next == keyframes.begin() || next == keyframes.end()) {
    return nullptr;
  }
  const Keyframe & before = *(next - 1);
  const double t =
    static_cast<double>(stamp - before.stamp) / static_cast<double>(next->stamp - before.stamp);
  position = (1.0 - t) * before.pose.position + t * next->pose.position;
  return &before;
}

/// The rotation about z and translation moving `from` onto `to` (least squares) among `used`.
Pose fitYawAndTranslation(
  const std::vector<Eigen::Vector3d> & from, const std::vector<Eigen::Vector3d> & to,
  const std::vector<bool> & used)
{
  Eigen::Vector3d from_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d to_mean = Eigen::Vector3d::Zero();
  size_t n = 0;
  for (size_t i = 0; i < from.size(); ++i) {
    if (used[i]) {
      from_mean += from[i];
      to_mean += to[i];
      ++n;
    }
  }
  from_mean /= static_cast<double>(n);
  to_mean /= static_cast<double>(n);
  double sin_sum = 0.0;
  double cos_sum = 0.0;
  for (size_t i = 0; i < from.size(); ++i) {
    if (used[i]) {
      const Eigen::Vector3d a = from[i] - from_mean;
      const Eigen::Vector3d b = to[i] - to_mean;
      sin_sum += a.x() * b.y() - a.y() * b.x();
      cos_sum += a.x() * b.x() + a.y() * b.y();
    }
  }
  Pose motion;
  motion.orientation =
    Eigen::Quaterniond(Eigen::AngleAxisd(std::atan2(sin_sum, cos_sum), Eigen::Vector3d::UnitZ()));
  motion.position = to_mean - motion.orientation * from_mean;
  return motion;
}
}  // namespace

Pose alignToGnss(const Session & session, double min_extent)
{
  std::vector<Eigen::Vector3d> from;
  std::vector<Eigen::Vector3d> to;
  for (const auto & g : session.gnss) {
    Eigen::Vector3d position;
    if (g.position.allFinite() && positionAt(session.keyframes, g.stamp, position) != nullptr) {
      from.push_back(position);
      to.push_back(g.position);
    }
  }
  Pose identity;
  if (from.size() < 3) {
    return identity;
  }
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto & p : to) {
    mean += p.head<2>();
  }
  mean /= static_cast<double>(to.size());
  double extent = 0.0;
  for (const auto & p : to) {
    extent = std::max(extent, (p.head<2>() - mean).norm());
  }
  if (extent < min_extent) {
    return identity;
  }
  std::vector<bool> used(from.size(), true);
  Pose motion = fitYawAndTranslation(from, to, used);
  std::vector<double> distances(from.size());
  for (size_t i = 0; i < from.size(); ++i) {
    distances[i] = (motion.position + motion.orientation * from[i] - to[i]).norm();
  }
  std::vector<double> sorted = distances;
  std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
  const double limit = 3.0 * sorted[sorted.size() / 2];
  for (size_t i = 0; i < from.size(); ++i) {
    used[i] = distances[i] <= limit;
  }
  return fitYawAndTranslation(from, to, used);
}

size_t SubmapGravity::sampleNum() const
{
  size_t num = 0;
  for (const auto & o : observations) {
    num += o.sample_num;
  }
  return num;
}

std::vector<SubmapGravity> measureGravity(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  const std::vector<ImuSample> & imu, const std::vector<SpeedSample> & speed)
{
  std::vector<SubmapGravity> result;
  if (speed.empty()) {
    return result;
  }
  const auto index = indexOf(submaps);
  // the sums of the unit ups per keyframe (body frame)
  std::vector<Eigen::Vector3d> sums(keyframes.size(), Eigen::Vector3d::Zero());
  std::vector<size_t> counts(keyframes.size(), 0);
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
    const auto k = static_cast<size_t>(next - 1 - keyframes.begin());
    sums[k] += up.normalized();
    ++counts[k];
  }
  std::vector<SubmapGravity> gravity(submaps.size());
  for (size_t k = 0; k < keyframes.size(); ++k) {
    if (counts[k] > 0 && sums[k].norm() > 0.0) {
      const size_t i = index.at(keyframes[k].submap);
      gravity[i].observations.push_back(
        {submaps[i].origin.orientation.conjugate() * keyframes[k].pose.orientation,
         sums[k].normalized(), counts[k]});
    }
  }
  for (size_t i = 0; i < submaps.size(); ++i) {
    if (gravity[i].sampleNum() >= kMinGravitySamples) {
      gravity[i].submap = i;
      result.push_back(std::move(gravity[i]));
    }
  }
  return result;
}

SubmapOptimizationResult optimizeSessions(
  const std::vector<Session> & sessions, const std::vector<Loop> & loops,
  const std::vector<MapMatch> & map_matches, const SubmapOptimizationParams & params,
  const std::vector<Pose> * initial, const std::vector<bool> * fixed)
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
  } else {
    for (size_t s = 0; s < sessions.size(); ++s) {
      const Pose motion = alignToGnss(sessions[s]);
      for (size_t i = 0; i < sessions[s].submaps.size(); ++i) {
        poses[first[s] + i] = compose(motion, poses[first[s] + i]);
      }
    }
  }
  for (const auto & loop : loops) {
    if (loop.from >= submap_num || loop.to >= submap_num) {
      throw std::invalid_argument("optimizeSessions: a loop of an unknown submap");
    }
    if (
      !loop.relative.position.allFinite() || !loop.relative.orientation.coeffs().allFinite() ||
      !loop.information.allFinite()) {
      throw std::invalid_argument("optimizeSessions: a loop not finite");
    }
  }
  for (const auto & match : map_matches) {
    if (match.submap >= submap_num) {
      throw std::invalid_argument("optimizeSessions: a map match of an unknown submap");
    }
    if (
      !match.pose.position.allFinite() || !match.pose.orientation.coeffs().allFinite() ||
      !match.information.allFinite()) {
      throw std::invalid_argument("optimizeSessions: a map match not finite");
    }
  }
  for (const auto & session : sessions) {
    for (const auto & g : session.gravity) {
      if (g.submap >= session.submaps.size()) {
        throw std::invalid_argument("optimizeSessions: a gravity of an unknown submap");
      }
      for (const auto & o : g.observations) {
        if (!o.up.allFinite() || !(o.up.norm() > 0.0) || !o.attitude.coeffs().allFinite()) {
          throw std::invalid_argument("optimizeSessions: a gravity direction not finite");
        }
      }
      if (g.sampleNum() == 0) {
        throw std::invalid_argument("optimizeSessions: a gravity without samples");
      }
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

  // the fixed submaps' priors, then the map matches' (robust)
  const Matrix6d held = diagonalInformation(1e-6, 1e-8, 1e-8);
  size_t held_num = 0;
  for (size_t i = 0; i < submap_num; ++i) {
    if (included[i] && !isFree(i)) {
      graph.addPrior(node[i], poses[i], held);
      ++held_num;
    }
  }
  for (const auto & match : map_matches) {
    if (isFree(match.submap)) {
      graph.addPrior(node[match.submap], match.pose, match.information, true);
      ++result.map_match_num;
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
  std::vector<size_t> gnss_used(sessions.size(), 0);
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
      Eigen::Vector3d position;
      const Keyframe * before = positionAt(keyframes, g.stamp, position);
      if (before == nullptr) {
        continue;
      }
      Eigen::LLT<Eigen::Matrix3d> covariance(g.covariance);
      if (
        !g.position.allFinite() || !g.covariance.allFinite() ||
        covariance.info() != Eigen::Success) {
        continue;  // not finite, or not positive definite
      }
      const size_t i = index.at(before->submap);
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
    gnss_used[s] = used;
  }

  // the priors: the anchor, the sessions' without GNSS used nor map matches (a frame of their
  // own otherwise); the fixed submaps' and the map matches' were added before
  for (size_t s = 0; s < sessions.size(); ++s) {
    const auto & submaps = sessions[s].submaps;
    const bool matched = std::any_of(map_matches.begin(), map_matches.end(), [&](const auto & m) {
      return m.submap >= first[s] && m.submap < first[s] + submaps.size();
    });
    if (submaps.empty() || !isFree(first[s]) || matched) {
      continue;
    }
    if (s == 0 && params.anchor && gnss_used[s] == 0) {
      graph.addPrior(
        node[first[s]], submaps.front().origin,
        diagonalInformation(
          params.anchor_translation_sigma, params.anchor_rotation_sigma,
          params.anchor_rotation_sigma));
    } else if (s > 0 && gnss_used[s] == 0) {
      graph.addPrior(
        node[first[s]], submaps.front().origin,
        diagonalInformation(
          params.session_translation_sigma, params.session_rotation_sigma,
          params.session_rotation_sigma));
    }
  }

  for (const auto & loop : loops) {
    if (relates(loop.from, loop.to)) {
      graph.addBetween(node[loop.from], node[loop.to], loop.relative, loop.information, true);
    }
  }
  for (const auto & match : map_matches) {
    if (isFree(match.submap)) {
      graph.addPrior(node[match.submap], match.pose, match.information, true);
    }
  }
  if (params.gravity) {
    graph.setGravityAlignment(params.gravity_alignment_sigma, params.gravity_alignment_mean);
    const Eigen::Matrix3d information =
      Eigen::Matrix3d::Identity() / (params.gravity_sigma * params.gravity_sigma);
    for (size_t s = 0; s < sessions.size(); ++s) {
      for (const auto & g : sessions[s].gravity) {
        if (isFree(first[s] + g.submap)) {
          std::vector<PoseGraph::GravityObservation> observations;
          for (const auto & o : g.observations) {
            observations.push_back({o.attitude, o.up, static_cast<double>(o.sample_num)});
          }
          graph.addGravity(node[first[s] + g.submap], observations, information);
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
  const auto prior_inliers = graph.priorInliers();
  for (size_t i = held_num; i < held_num + result.map_match_num; ++i) {
    result.map_match_inliers += prior_inliers[i] ? 1 : 0;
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
  return optimizeSessions({session}, measurements.loops, measurements.map_matches, params);
}

SubmapOptimizationResult optimizeSubmapsWithAlignments(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  SubmapMeasurements measurements, const SubmapOptimizationParams & params,
  const SubmapAligners & aligners, int rounds, SubmapMeasurements * aligned)
{
  const SubmapMeasurements given = measurements;
  auto result = optimizeSubmaps(submaps, keyframes, measurements, params);
  // what the previous round found: the loops' submaps, the matched submaps
  std::vector<std::pair<size_t, size_t>> previous_loops;
  std::vector<size_t> previous_matches;
  for (int round = 0; round < rounds; ++round) {
    std::vector<Loop> loops;
    std::vector<MapMatch> matches;
    if (aligners.loops != nullptr) {
      loops = aligners.loops->detect(result.poses);
    }
    if (aligners.map != nullptr) {
      matches = aligners.map->match(result.poses);
    }
    std::vector<std::pair<size_t, size_t>> found_loops;
    for (const auto & loop : loops) {
      found_loops.emplace_back(loop.from, loop.to);
    }
    std::vector<size_t> found_matches;
    for (const auto & match : matches) {
      found_matches.push_back(match.submap);
    }
    if (found_loops == previous_loops && found_matches == previous_matches) {
      break;  // the poses are optimized with these already
    }
    previous_loops = found_loops;
    previous_matches = found_matches;
    measurements = given;
    measurements.loops.insert(measurements.loops.end(), loops.begin(), loops.end());
    measurements.map_matches.insert(measurements.map_matches.end(), matches.begin(), matches.end());
    result = optimizeSubmaps(submaps, keyframes, measurements, params);
  }
  if (aligned != nullptr) {
    *aligned = measurements;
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

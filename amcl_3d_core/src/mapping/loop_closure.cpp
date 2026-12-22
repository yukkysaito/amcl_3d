#include "amcl_3d_core/mapping/loop_closure.hpp"

#include <chrono>
#include <stdexcept>

#include "amcl_3d_core/global_search/gravity_attitude.hpp"
#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
LoopDetector::LoopDetector(
  const std::string & directory, const std::vector<SubmapInfo> & submaps, const Params & params)
: directory_(directory), submaps_(submaps), params_(params), aligner_(params.alignment)
{
  if (
    !(params.candidate_distance > 0.0) || !(params.min_path_gap >= 0.0) ||
    !(params.source_voxel_size > 0.0)) {
    throw std::invalid_argument("LoopDetector: invalid parameters");
  }
}

LoopDetector::~LoopDetector() = default;

const LoopDetector::Submap & LoopDetector::submap(size_t index)
{
  auto & entry = cache_[index];
  if (!entry) {
    std::vector<Eigen::Vector3d> points;
    for (const auto & p : readSubmapPoints(directory_, submaps_[index].id)) {
      points.push_back(p.cast<double>());
    }
    entry = std::make_unique<Submap>(Submap{
      AlignmentSource(points, params_.source_voxel_size),
      AlignmentTarget(points, params_.target_map)});
  }
  return *entry;
}

std::vector<Loop> LoopDetector::detect(const std::vector<Pose> & poses, Statistics * statistics)
{
  const auto start = std::chrono::steady_clock::now();
  if (poses.size() != submaps_.size()) {
    throw std::invalid_argument("LoopDetector::detect: a pose per submap expected");
  }
  Statistics stats;
  // distance along the path, between the origins
  std::vector<double> path(poses.size(), 0.0);
  for (size_t i = 1; i < poses.size(); ++i) {
    path[i] = path[i - 1] + (poses[i].position - poses[i - 1].position).norm();
  }

  std::vector<Loop> loops;
  for (size_t to = 0; to < poses.size(); ++to) {
    size_t from = to;
    double nearest = params_.candidate_distance;
    for (size_t i = 0; i < to && path[to] - path[i] >= params_.min_path_gap; ++i) {
      const double d = (poses[i].position - poses[to].position).head<2>().norm();
      if (d < nearest) {
        nearest = d;
        from = i;
      }
    }
    if (from == to) {
      continue;
    }
    ++stats.candidates;
    const auto verified = verified_.find({from, to});
    const auto result = aligner_.align(
      submap(from).target, attitudeOf(poses[from].orientation), submap(to).source,
      compose(inverse(poses[from]), poses[to]),
      verified != verified_.end() ? &verified->second.relative : nullptr);
    if (!result.accepted) {
      continue;
    }
    Loop loop;
    loop.from = from;
    loop.to = to;
    loop.relative = result.pose;
    loop.information = result.information;
    loop.score =
      result.score > 0.0 || verified == verified_.end() ? result.score : verified->second.score;
    loop.inlier_ratio = result.inlier_ratio;
    loops.push_back(loop);
    verified_[{from, to}] = loop;
    stats.searched += result.searched ? 1 : 0;
    ++stats.accepted;
  }
  stats.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  if (statistics != nullptr) {
    *statistics = stats;
  }
  return loops;
}

}  // namespace mapping
}  // namespace amcl_3d

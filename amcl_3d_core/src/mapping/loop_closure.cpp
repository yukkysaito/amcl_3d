#include "amcl_3d_core/mapping/loop_closure.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <stdexcept>

#include "amcl_3d_core/global_search/gravity_attitude.hpp"
#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
LoopDetector::LoopDetector(
  const std::string & directory, const std::vector<SubmapInfo> & submaps, const Params & params)
: LoopDetector(std::vector<SubmapDirectory>{{directory, submaps}}, params)
{
}

LoopDetector::LoopDetector(const std::vector<SubmapDirectory> & sessions, const Params & params)
: params_(params), aligner_(params.alignment)
{
  if (
    !(params.candidate_distance > 0.0) || !(params.min_path_gap >= 0.0) ||
    !(params.source_voxel_size > 0.0) || params.cache_size < 2 || params.max_candidates < 1) {
    throw std::invalid_argument("LoopDetector: invalid parameters");
  }
  for (const auto & session : sessions) {
    for (const auto & submap : session.submaps) {
      submaps_.push_back(submap);
      session_.push_back(directories_.size());
    }
    directories_.push_back(session.path);
  }
}

LoopDetector::~LoopDetector() = default;

std::shared_ptr<const LoopDetector::Submap> LoopDetector::submap(size_t index)
{
  const auto found = cache_.find(index);
  if (found != cache_.end()) {
    recent_.splice(recent_.begin(), recent_, found->second.second);
    return found->second.first;
  }
  std::vector<Eigen::Vector3d> points;
  for (const auto & p : readSubmapPoints(directories_[session_[index]], submaps_[index].id)) {
    points.push_back(p.cast<double>());
  }
  auto prepared = std::make_shared<const Submap>(Submap{
    AlignmentSource(points, params_.source_voxel_size),
    AlignmentTarget(points, params_.target_map)});
  if (cache_.size() >= params_.cache_size) {
    cache_.erase(recent_.back());
    recent_.pop_back();
  }
  recent_.push_front(index);
  cache_.emplace(index, std::make_pair(prepared, recent_.begin()));
  return prepared;
}

std::vector<Loop> LoopDetector::detect(
  const std::vector<Pose> & poses, size_t first, Statistics * statistics)
{
  const auto start = std::chrono::steady_clock::now();
  if (poses.size() != submaps_.size()) {
    throw std::invalid_argument("LoopDetector::detect: a pose per submap expected");
  }
  Statistics stats;
  // distance along the session's path, between the origins
  std::vector<double> path(poses.size(), 0.0);
  for (size_t i = 1; i < poses.size(); ++i) {
    if (session_[i] == session_[i - 1]) {
      path[i] = path[i - 1] + (poses[i].position - poses[i - 1].position).norm();
    }
  }

  // the origins in cells of candidate_distance, for the nearest earlier one
  using CellKey = std::pair<int64_t, int64_t>;
  auto cellOf = [&](const Pose & pose) {
    return CellKey{
      static_cast<int64_t>(std::floor(pose.position.x() / params_.candidate_distance)),
      static_cast<int64_t>(std::floor(pose.position.y() / params_.candidate_distance))};
  };
  std::map<CellKey, std::vector<size_t>> cells;
  for (size_t i = 0; i < poses.size(); ++i) {
    cells[cellOf(poses[i])].push_back(i);
  }

  std::vector<Loop> loops;
  for (size_t to = first; to < poses.size(); ++to) {
    // the nearest earlier submap of each session: (distance, index)
    std::map<size_t, std::pair<double, size_t>> nearest;
    const CellKey cell = cellOf(poses[to]);
    for (int64_t dx = -1; dx <= 1; ++dx) {
      for (int64_t dy = -1; dy <= 1; ++dy) {
        const auto found = cells.find({cell.first + dx, cell.second + dy});
        if (found == cells.end()) {
          continue;
        }
        for (const size_t i : found->second) {  // in order: the earliest of equals
          if (
            i >= to || (session_[i] == session_[to] && path[to] - path[i] < params_.min_path_gap)) {
            break;  // the later ones are nearer along the path
          }
          const double d = (poses[i].position - poses[to].position).head<2>().norm();
          if (d >= params_.candidate_distance) {
            continue;
          }
          const auto [entry, added] = nearest.try_emplace(session_[i], d, i);
          if (!added && std::make_pair(d, i) < entry->second) {
            entry->second = {d, i};
          }
        }
      }
    }
    std::vector<std::pair<double, size_t>> candidates;
    for (const auto & entry : nearest) {
      candidates.push_back(entry.second);
    }
    std::sort(candidates.begin(), candidates.end());
    if (candidates.size() > params_.max_candidates) {
      candidates.resize(params_.max_candidates);
    }
    for (const auto & candidate : candidates) {
      align(candidate.second, to, poses, stats, loops);
    }
  }
  stats.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  if (statistics != nullptr) {
    *statistics = stats;
  }
  return loops;
}

void LoopDetector::align(
  size_t from, size_t to, const std::vector<Pose> & poses, Statistics & stats,
  std::vector<Loop> & loops)
{
  ++stats.candidates;
  const auto verified = verified_.find({from, to});
  const auto target = submap(from);
  const auto source = submap(to);
  const auto result = aligner_.align(
    target->target, attitudeOf(poses[from].orientation), source->source,
    compose(inverse(poses[from]), poses[to]),
    verified != verified_.end() ? &verified->second.relative : nullptr);
  if (!result.accepted) {
    return;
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

}  // namespace mapping
}  // namespace amcl_3d

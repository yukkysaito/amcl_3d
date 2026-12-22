#include "amcl_3d_core/mapping/loop_closure.hpp"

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
: directory_(directory), submaps_(submaps), params_(params), aligner_(params.alignment)
{
  if (
    !(params.candidate_distance > 0.0) || !(params.min_path_gap >= 0.0) ||
    !(params.source_voxel_size > 0.0) || params.cache_size < 2) {
    throw std::invalid_argument("LoopDetector: invalid parameters");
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
  for (const auto & p : readSubmapPoints(directory_, submaps_[index].id)) {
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
  for (size_t to = 0; to < poses.size(); ++to) {
    size_t from = to;
    double nearest = params_.candidate_distance;
    const CellKey cell = cellOf(poses[to]);
    for (int64_t dx = -1; dx <= 1; ++dx) {
      for (int64_t dy = -1; dy <= 1; ++dy) {
        const auto found = cells.find({cell.first + dx, cell.second + dy});
        if (found == cells.end()) {
          continue;
        }
        for (const size_t i : found->second) {  // in order: the earliest of equals, as before
          if (i >= to || path[to] - path[i] < params_.min_path_gap) {
            break;
          }
          const double d = (poses[i].position - poses[to].position).head<2>().norm();
          if (d < nearest || (d == nearest && i < from)) {
            nearest = d;
            from = i;
          }
        }
      }
    }
    if (from == to) {
      continue;
    }
    ++stats.candidates;
    const auto verified = verified_.find({from, to});
    const auto target = submap(from);
    const auto source = submap(to);
    const auto result = aligner_.align(
      target->target, attitudeOf(poses[from].orientation), source->source,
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

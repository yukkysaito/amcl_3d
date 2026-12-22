#include "amcl_3d_mapping/map_matching.hpp"

#include <chrono>
#include <memory>
#include <stdexcept>
#include <utility>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
MapMatcher::MapMatcher(
  const std::string & directory, const std::vector<SubmapInfo> & submaps,
  const Eigen::Vector3d & origin, const TileMap & map, const Params & params)
: directory_(directory),
  submaps_(submaps),
  origin_(origin),
  map_(map),
  params_(params),
  aligner_(params.alignment)
{
  if (!(params.map_radius > 0.0) || !(params.source_voxel_size > 0.0)) {
    throw std::invalid_argument("MapMatcher: invalid parameters");
  }
}

MapMatcher::~MapMatcher() = default;

std::vector<MapMatch> MapMatcher::match(const std::vector<Pose> & poses, Statistics * statistics)
{
  const auto start = std::chrono::steady_clock::now();
  if (poses.size() != submaps_.size()) {
    throw std::invalid_argument("MapMatcher::match: a pose per submap expected");
  }
  Statistics stats;
  std::vector<MapMatch> matches;
  Pose correction;       // of the last match: the map's pose of the submap from the given one
  bool chained = false;  // the submap before matched: the estimate is within its drift of it
  for (size_t i = 0; i < poses.size(); ++i) {
    const Pose estimate = compose(correction, poses[i]);
    const Eigen::Vector2d center = (estimate.position + origin_).head<2>();
    const std::vector<size_t> near = map_.tilesNear(center, params_.map_radius);
    if (near.empty()) {
      chained = false;
      continue;
    }
    ++stats.submaps;
    // the tiles around the submap, loaded once while consecutive submaps use them
    std::map<size_t, std::vector<Eigen::Vector3f>> used;
    auto points = std::make_shared<std::vector<Eigen::Vector3f>>();
    for (const size_t tile : near) {
      auto loaded = tiles_.find(tile);
      std::vector<Eigen::Vector3f> tile_points;
      if (loaded != tiles_.end()) {
        tile_points = std::move(loaded->second);
      } else {
        for (const auto & p : map_.read(tile)) {
          tile_points.push_back((p - origin_).cast<float>());
        }
      }
      points->insert(points->end(), tile_points.begin(), tile_points.end());
      used.emplace(tile, std::move(tile_points));
    }
    tiles_ = std::move(used);
    // a match verified before, or the estimate when the submap before matched: either confirms
    // an alignment that converges near it, without the search
    const auto verified = verified_.find(i);
    const Pose * confirmed = verified != verified_.end() ? &verified->second.pose
                             : chained                   ? &estimate
                                                         : nullptr;
    const auto result = aligner_.align(
      AlignmentTarget(std::move(points), params_.target_map), Eigen::Quaterniond::Identity(),
      AlignmentSource(
        std::make_shared<const std::vector<Eigen::Vector3f>>(
          readSubmapPoints(directory_, submaps_[i].id)),
        params_.source_voxel_size),
      estimate, confirmed);
    chained = result.accepted;
    if (!result.accepted) {
      continue;
    }
    correction = compose(result.pose, inverse(poses[i]));
    MapMatch match;
    match.submap = i;
    match.pose = result.pose;
    match.information = result.information;
    match.score =
      result.score > 0.0 || verified == verified_.end() ? result.score : verified->second.score;
    match.inlier_ratio = result.inlier_ratio;
    matches.push_back(match);
    verified_[i] = match;
    stats.searched += result.searched ? 1 : 0;
    ++stats.accepted;
  }
  stats.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  if (statistics != nullptr) {
    *statistics = stats;
  }
  return matches;
}

}  // namespace mapping
}  // namespace amcl_3d

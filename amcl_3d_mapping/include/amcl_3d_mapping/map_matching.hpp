// The submaps aligned to an existing map: what holds a map update to the map it updates.
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "amcl_3d_core/types.hpp"
#include "amcl_3d_mapping/submap_alignment.hpp"
#include "amcl_3d_mapping/submap_store.hpp"
#include "amcl_3d_mapping/tile_map.hpp"

namespace amcl_3d
{
namespace mapping
{
/// A submap aligned to the map: the pose of its origin in the map frame.
struct MapMatch
{
  size_t submap = 0;  // index in the submaps
  Pose pose;
  Matrix6d information = Matrix6d::Zero();
  double score = 0.0;  // the search's (0: confirmed without it)
  double inlier_ratio = 0.0;
};

/// Aligns each submap to the map's points within map_radius of its origin (SubmapAligner: the
/// points of the submap, source_voxel_size centroids, to the distributions of the map; the map
/// frame is gravity aligned), in their order, each from its current pose corrected as the last
/// match corrected its own: consecutive submaps share the odometry's drift, so each starts
/// within centimetres however far the drift has gone. Where the place changed, the alignment
/// keeps fewer points or fails, and the pose graph's robust factors weigh it down; the odometry
/// bridges the submaps without a match. The global search runs only for the first submap of a run
/// of matches: an alignment that converges within 0.5 m of a match verified before, or of the
/// correction of the submap before (matched), is confirmed by it (most of the time of a match is
/// the search's).
/// The tiles stay loaded while the submaps use them (consecutive submaps share most).
class MapMatcher
{
public:
  struct Params
  {
    double map_radius = 80.0;        // [m] horizontally, around the submap's origin
    double source_voxel_size = 0.5;  // [m]
    VoxelMomentsMap::Params target_map;
    SubmapAligner::Params alignment;
  };

  struct Statistics
  {
    size_t submaps = 0;  // with map tiles around them
    size_t searched = 0;
    size_t accepted = 0;
    double seconds = 0.0;
  };

  /// The submaps of `directory` (in the order of `submaps`; their poses relative to `origin`, the
  /// submap store's map origin) against `map`. Throws std::invalid_argument for invalid
  /// parameters.
  MapMatcher(
    const std::string & directory, const std::vector<SubmapInfo> & submaps,
    const Eigen::Vector3d & origin, const TileMap & map, const Params & params);
  ~MapMatcher();
  MapMatcher(const MapMatcher &) = delete;
  MapMatcher & operator=(const MapMatcher &) = delete;

  /// The matches at `poses` (of the submaps' origins, in their order). Throws std::runtime_error
  /// if a submap or a tile cannot be read.
  std::vector<MapMatch> match(const std::vector<Pose> & poses, Statistics * statistics = nullptr);

private:
  std::string directory_;
  std::vector<SubmapInfo> submaps_;
  Eigen::Vector3d origin_;
  const TileMap & map_;
  Params params_;
  SubmapAligner aligner_;
  std::map<size_t, std::vector<Eigen::Vector3f>> tiles_;  // loaded, relative to the origin
  std::map<size_t, MapMatch> verified_;                   // by submap
};

}  // namespace mapping
}  // namespace amcl_3d

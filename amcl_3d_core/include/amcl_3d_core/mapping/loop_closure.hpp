// Loop closure of the mapping's back end: submaps that revisit a place, aligned to each other.
#pragma once

#include <cstddef>
#include <list>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "amcl_3d_core/mapping/submap_alignment.hpp"
#include "amcl_3d_core/mapping/submap_store.hpp"
#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
namespace mapping
{
/// A loop: the pose of submap `to` in the frame of submap `from` (indices in the submaps), as
/// their points aligned.
struct Loop
{
  size_t from = 0;
  size_t to = 0;
  Pose relative;
  Matrix6d information = Matrix6d::Zero();
  double score = 0.0;         // of the global search's measure (a fraction of the points)
  double inlier_ratio = 0.0;  // of the alignment
};

/// Finds loops among submaps at their current poses: for each submap, the nearest earlier one
/// within candidate_distance that lies at least min_path_gap back along the path (nearer ones
/// the odometry relates already). With the submaps of several sessions (drives) indexed one after
/// another, the nearest of each earlier session (any distance along the paths) and of its own,
/// the nearest max_candidates of them. The points of the later one (source_voxel_size centroids) are
/// aligned to the distributions of the earlier one by SubmapAligner, from their current relative
/// pose, in the earlier one's frame levelled by its roll and pitch. Robust factors (graduated
/// non-convexity) in the pose graph reject the false loops that pass. A loop verified before,
/// found again where it was (after the graph moved the submaps), is not searched again.
class LoopDetector
{
public:
  struct Params
  {
    double candidate_distance = 30.0;  // [m] horizontally, between the origins
    double min_path_gap = 100.0;       // [m] along the path
    double source_voxel_size = 0.5;    // [m]
    size_t cache_size = 256;           // submaps kept prepared (least recently used dropped)
    size_t max_candidates = 1;         // per submap, of different sessions
    VoxelMomentsMap::Params target_map;
    SubmapAligner::Params alignment;
  };

  struct Statistics
  {
    size_t candidates = 0;
    size_t searched = 0;  // the global search found a better start than the estimate
    size_t accepted = 0;
    double seconds = 0.0;
  };

  /// The submaps of `directory` (in the order of `submaps`). Throws std::invalid_argument for
  /// invalid parameters.
  LoopDetector(
    const std::string & directory, const std::vector<SubmapInfo> & submaps, const Params & params);
  /// The submaps of several sessions, those of the first, then of the second, ...
  LoopDetector(const std::vector<SubmapDirectory> & sessions, const Params & params);
  ~LoopDetector();
  LoopDetector(const LoopDetector &) = delete;
  LoopDetector & operator=(const LoopDetector &) = delete;

  /// The loops at `poses` (of the submaps' origins, in their order) of the submaps from `first`
  /// on to earlier ones (`first`: those of a session added to a map). Throws std::runtime_error
  /// if a submap cannot be read.
  std::vector<Loop> detect(
    const std::vector<Pose> & poses, size_t first = 0, Statistics * statistics = nullptr);

private:
  struct Submap
  {
    AlignmentSource source;
    AlignmentTarget target;
  };
  std::shared_ptr<const Submap> submap(size_t index);
  /// Aligns submap `to` to `from`; adds the loop if accepted.
  void align(
    size_t from, size_t to, const std::vector<Pose> & poses, Statistics & stats,
    std::vector<Loop> & loops);

  std::vector<std::string> directories_;  // of the sessions
  std::vector<SubmapInfo> submaps_;
  std::vector<size_t> session_;  // of each submap
  Params params_;
  SubmapAligner aligner_;
  std::list<size_t> recent_;  // the cached submaps, most recently used first
  std::unordered_map<size_t, std::pair<std::shared_ptr<const Submap>, std::list<size_t>::iterator>>
    cache_;
  std::map<std::pair<size_t, size_t>, Loop> verified_;  // by (from, to)
};

}  // namespace mapping
}  // namespace amcl_3d

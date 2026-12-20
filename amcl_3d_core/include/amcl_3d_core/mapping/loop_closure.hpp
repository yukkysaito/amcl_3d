// Loop closure of the mapping's back end: submaps that revisit a place, aligned to each other.
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "amcl_3d_core/global_search/branch_and_bound_search.hpp"
#include "amcl_3d_core/global_search/multi_resolution_voxel_map.hpp"
#include "amcl_3d_core/mapping/scan_registration.hpp"
#include "amcl_3d_core/mapping/submap_store.hpp"
#include "amcl_3d_core/mapping/voxel_moments_map.hpp"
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
/// the odometry relates already). The pair is aligned from the current relative pose. Then a
/// branch-and-bound search over search_radius and every yaw (BranchAndBoundSearch, 3D-BBS's idea;
/// roll and pitch from the poses) looks for a pose that fits better than the alignment's (its
/// score as the bar, which prunes most of the search), or any if the alignment failed: when the
/// drift exceeds what the alignment converges from, it converges to a wrong place, and its inlier
/// ratio does not tell (the ground fits anywhere). The alignment from the better pose replaces
/// it. A loop is accepted if the alignment keeps min_inlier_ratio of the points, stays within
/// max_correction of its start, and scores the search's min_score. Robust factors (graduated
/// non-convexity) in the pose graph reject the false ones that pass. A loop verified so, found
/// again where it was (after the graph moved the submaps), is only aligned again.
///
/// The alignment is ScanRegistration (on the CPU or CUDA): the points of `to` (voxel centroids)
/// to the distributions of `from`. Its information is the alignment's Hessian with a floor on the
/// covariance (registration_sigma): the Hessian of thousands of points claims millimetres, which
/// would let one loop override the odometry; the floor is the error of a submap alignment.
class LoopDetector
{
public:
  struct Params
  {
    double candidate_distance = 30.0;  // [m] horizontally, between the origins
    double min_path_gap = 100.0;       // [m] along the path
    double search_radius = 15.0;       // [m] horizontally, around the current relative position
    double search_half_height = 3.0;   // [m]
    double source_voxel_size = 0.5;    // [m] the aligned points of `to`
    double min_inlier_ratio = 0.5;
    double max_correction = 2.0;  // [m] of the alignment from its start (1 rad counts as 10 m)
    double registration_translation_sigma = 0.05;  // [m]
    double registration_rotation_sigma = 0.002;    // [rad]
    MultiResolutionVoxelMap::Params search_map;
    BranchAndBoundSearch::Params search = [] {
      BranchAndBoundSearch::Params p;
      p.min_score = 0.5;
      p.max_range = 40.0;
      p.max_candidate_num = 1;
      return p;
    }();
    VoxelMomentsMap::Params target_map;
    ScanRegistration::Params registration;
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
  ~LoopDetector();
  LoopDetector(const LoopDetector &) = delete;
  LoopDetector & operator=(const LoopDetector &) = delete;

  /// The loops at `poses` (of the submaps' origins, in their order). Throws std::runtime_error if
  /// a submap cannot be read.
  std::vector<Loop> detect(const std::vector<Pose> & poses, Statistics * statistics = nullptr);

private:
  struct Submap;
  const Submap & submap(size_t index);

  std::string directory_;
  std::vector<SubmapInfo> submaps_;
  Params params_;
  ScanRegistration registration_;
  std::unordered_map<size_t, std::unique_ptr<Submap>> cache_;
  std::map<std::pair<size_t, size_t>, Loop> verified_;  // by (from, to)
};

/// The information of a covariance H^-1 + diag(sigma)^2 for the information H (which may be
/// singular): in the coordinates scaled by sigma, each eigenvalue l of H becomes l / (1 + l).
Matrix6d floorCovariance(const Matrix6d & information, const Vector6d & sigma);

}  // namespace mapping
}  // namespace amcl_3d

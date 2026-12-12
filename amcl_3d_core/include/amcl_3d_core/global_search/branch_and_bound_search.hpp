#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <optional>
#include <vector>

#include "amcl_3d_core/global_search/multi_resolution_voxel_map.hpp"
#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Where BranchAndBoundSearch looks: a box of positions of the base frame and a yaw interval.
struct SearchRegion
{
  Eigen::AlignedBox3d positions;
  double min_yaw = -M_PI;  // [rad]
  double max_yaw = M_PI;   // [rad]

  /// Around `center`: `radius` horizontally, `half_height` vertically, every yaw.
  static SearchRegion around(const Eigen::Vector3d & center, double radius, double half_height);
};

/// A pose found by BranchAndBoundSearch: `score` of the scan points fall into occupied map voxels.
struct PoseCandidate
{
  Pose pose;
  double score = 0.0;  // fraction of the scan points
};

/// Global localization of a scan in a point cloud map without an initial pose: the poses (x, y, z
/// and yaw; roll and pitch given, e.g. from gravity) where the most scan points fall into voxels
/// of the map that contain map points. Exhaustive over a grid of `resolution` and the yaw step,
/// but fast: branch and bound over the doubling voxels of a MultiResolutionVoxelMap, whose counts
/// bound every finer translation from above (the idea of Cartographer's real-time correlative
/// scan matcher and of 3D-BBS, Aoki et al., ICRA 2024, here exact for each yaw: the yaws are
/// enumerated, not branched).
///
/// The search is depth first, the most promising branch first (as Cartographer's): good leaves
/// come early and raise the bar that prunes the rest, so a timeout still returns the best found.
/// Several distinct candidates are returned, best first, since a scan can fit several places
/// (repetitive streets, tunnels, symmetric rooms): a particle cluster around each lets the filter
/// decide with the next scans.
class BranchAndBoundSearch
{
public:
  struct Params
  {
    /// Yaw step [rad]; 0: the angle over which the farthest scan point moves by one voxel. On the
    /// Autoware rosbags (1 m voxels, docs/evaluation.md) 0.015 found more than that (~0.007),
    /// which timed out more often.
    double yaw_step = 0.015;
    /// Scan points farther than this from the base are not searched [m] (0: all): an error of the
    /// given roll and pitch moves them most (1 degree: 0.7 m at 40 m).
    double max_range = 0.0;
    /// The scan, downsampled to the map resolution, is thinned to at most this many points.
    size_t max_point_num = 1000;
    /// Candidates scoring below this fraction are not returned. Correct poses scored 0.4-0.9 on
    /// the Autoware rosbags (vehicles, vegetation and open areas lower it).
    double min_score = 0.3;
    size_t max_candidate_num = 5;
    /// Candidates are distinct if this far apart [m] or turned this much [rad].
    double min_candidate_distance = 2.0;
    double min_candidate_yaw = 0.3;
    /// Returns the candidates found so far after this long [s] (0: no limit).
    double timeout = 5.0;
    size_t thread_num = 4;
  };

  struct Result
  {
    std::vector<PoseCandidate> candidates;  // best first
    size_t point_num = 0;                   // scan points scored
    size_t yaw_num = 0;
    size_t node_num = 0;  // nodes scored
    bool timed_out = false;
    double seconds = 0.0;
  };

  /// Throws std::invalid_argument for invalid parameters.
  BranchAndBoundSearch(std::shared_ptr<const MultiResolutionVoxelMap> map, const Params & params);

  /// `scan` in the base frame; `attitude` rotates it to the gravity-aligned frame (roll and pitch
  /// of the base, no yaw). Empty if no pose scores Params::min_score, or `min_score` if given and
  /// higher, e.g. to find only the poses that fit better than an estimate (the higher the bar,
  /// the more the search prunes).
  Result search(
    const PointCloud & scan, const Eigen::Quaterniond & attitude, const SearchRegion & region,
    std::optional<double> min_score = std::nullopt) const;

  /// The score of `pose` (map frame, its own orientation) by the measure of search(): the fraction
  /// of the scan points (as searched) in occupied voxels, for the best of the grid translations
  /// around the position (the corners of its voxel), since the candidates lie on that grid. Off the
  /// grid, the voxel borders would cost a pose up to a third of its points (in the tests) against
  /// the candidates. Comparable with the candidates' scores, e.g. to tell whether a candidate fits
  /// a scan better than an estimate (SearchRelocalization).
  double score(const PointCloud & scan, const Pose & pose) const;

  const MultiResolutionVoxelMap & map() const { return *map_; }

private:
  /// The points of `scan` that search() and score() use: one per map voxel within max_range, at
  /// most max_point_num.
  std::vector<Eigen::Vector3d> searchedPoints(const PointCloud & scan) const;

  std::shared_ptr<const MultiResolutionVoxelMap> map_;
  Params params_;
};

}  // namespace amcl_3d

// The alignment of a submap to a map, checked by a global search: what the loop closure (a
// submap to another) and the map update (a submap to the existing map) both verify.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <vector>

#include "amcl_3d_core/global_search/branch_and_bound_search.hpp"
#include "amcl_3d_core/global_search/multi_resolution_voxel_map.hpp"
#include "amcl_3d_core/types.hpp"
#include "amcl_3d_mapping/scan_registration.hpp"
#include "amcl_3d_mapping/voxel_moments_map.hpp"

namespace amcl_3d
{
namespace mapping
{
/// Points shared by a source and a target: a submap is both (LoopDetector), its points kept once,
/// in single precision as the submaps store them.
using SharedPoints = std::shared_ptr<const std::vector<Eigen::Vector3f>>;

/// The points aligned: all of them (the search scores them) and their voxel centroids (the
/// alignment's input), in their own frame. Throws std::invalid_argument for null points.
struct AlignmentSource
{
  AlignmentSource(SharedPoints points, double voxel_size);
  SharedPoints points;
  std::vector<Eigen::Vector3f> centroids;
};

/// The map aligned to: its points (the search's map) and their distributions (the alignment's).
/// Throws std::invalid_argument for null points.
struct AlignmentTarget
{
  AlignmentTarget(SharedPoints points, const VoxelMomentsMap::Params & params);
  SharedPoints points;
  VoxelMomentsMap distributions;
};

/// Aligns a source to a target from an estimate of its pose (ScanRegistration, on the CPU or
/// CUDA), then looks for a pose that fits better with a branch-and-bound search over
/// search_radius and every yaw (BranchAndBoundSearch, 3D-BBS's idea), with the alignment's score
/// as the bar (which prunes most of the search), or any if the alignment failed: from a start too
/// far off, the alignment converges to a wrong place and its inlier ratio does not tell (the
/// ground fits anywhere). The alignment from the better pose replaces it. The result is accepted
/// if the alignment keeps min_inlier_ratio of the points, stays within max_correction of its
/// start and scores the search's min_score.
///
/// Its information is the alignment's Hessian with a floor on the covariance (translation_sigma,
/// rotation_sigma): the Hessian of thousands of points claims millimetres, which would let one
/// alignment override the odometry; the floor is the error of a submap alignment.
class SubmapAligner
{
public:
  struct Params
  {
    double search_radius = 15.0;      // [m] horizontally, around the estimate
    double search_half_height = 3.0;  // [m]
    double min_inlier_ratio = 0.5;
    double max_correction = 2.0;      // [m] of the alignment from its start (1 rad counts as 10 m)
    double translation_sigma = 0.05;  // [m]
    double rotation_sigma = 0.002;    // [rad]
    MultiResolutionVoxelMap::Params search_map;
    BranchAndBoundSearch::Params search = [] {
      BranchAndBoundSearch::Params p;
      p.min_score = 0.5;
      p.max_range = 40.0;
      p.max_candidate_num = 1;
      return p;
    }();
    ScanRegistration::Params registration;
  };

  struct Result
  {
    bool accepted = false;
    bool searched = false;  // the search found a better start than the estimate
    Pose pose;              // of the source in the target's frame
    Matrix6d information = Matrix6d::Zero();
    double score = 0.0;  // the search's measure (a fraction of the points); 0 if skipped
    double inlier_ratio = 0.0;
  };

  /// Throws std::invalid_argument for invalid parameters.
  explicit SubmapAligner(const Params & params);

  /// The pose of `source` in the frame of `target`, from `estimate`. `level` rotates the target's
  /// frame to a gravity-aligned one (the search's yaw is about gravity; the roll and pitch of the
  /// source come from the estimate). If `verified` (a pose accepted before) is given and the
  /// alignment converges within 0.5 m (1 rad: 10 m) of it, the search is skipped.
  Result align(
    const AlignmentTarget & target, const Eigen::Quaterniond & level,
    const AlignmentSource & source, const Pose & estimate, const Pose * verified = nullptr);

  const Params & params() const { return params_; }

private:
  Params params_;
  ScanRegistration registration_;
};

/// The information of a covariance H^-1 + diag(sigma)^2 for the information H (which may be
/// singular): in the coordinates scaled by sigma, each eigenvalue l of H becomes l / (1 + l).
Matrix6d floorCovariance(const Matrix6d & information, const Vector6d & sigma);

}  // namespace mapping
}  // namespace amcl_3d

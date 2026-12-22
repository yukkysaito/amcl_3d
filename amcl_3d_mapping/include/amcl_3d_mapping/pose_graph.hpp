// Pose graph of the mapping's back end: the submap poses, optimized against relative poses,
// absolute positions (GNSS) and priors.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <memory>
#include <vector>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
namespace mapping
{
/// Nonlinear least squares over poses by Levenberg-Marquardt, the pose perturbations those of
/// retract() (position in the body frame, rotation on the right), the normal equations solved by a
/// sparse Cholesky factorization (Eigen). Robust factors (GNSS, loops) are weighted by graduated
/// non-convexity with the Geman-McClure kernel (Yang et al. 2020): the kernel starts convex and is
/// tightened round by round, so that outliers are dropped without a good initial guess.
///
/// A position bias, one variable shared by all position factors, absorbs a constant offset of the
/// positions (e.g. ellipsoidal against orthometric height, the receiver's datum). A gravity
/// alignment, one rotation shared by all gravity factors, absorbs a constant offset of the
/// measured up direction in the body frame (the accelerometer's mounting).
class PoseGraph
{
public:
  struct Params
  {
    int max_iterations = 50;  // Levenberg-Marquardt iterations per GNC round
    /// Stops when the largest step is below this ([m]; 1 rad counts as 10 m) or the cost decreases
    /// by less than cost_tolerance of itself.
    double convergence = 1e-6;
    double cost_tolerance = 1e-6;
    /// Mahalanobis distance from which a robust factor counts as an outlier (the Geman-McClure
    /// scale).
    double robust_threshold = 3.0;
    double gnc_factor = 1.4;  // the GNC control parameter is divided by this per round
  };

  struct Summary
  {
    /// How the last round of Levenberg-Marquardt ended.
    enum class Termination
    {
      kConverged,       // a step below the convergence length, or a cost decrease below tolerance
      kIterationLimit,  // max_iterations
      kStalled,         // no step decreased the cost up to the largest damping
      kSolverFailure,   // the damped system could not be solved
    };
    Termination termination = Termination::kConverged;
    int rounds = 0;      // GNC rounds
    int iterations = 0;  // Levenberg-Marquardt iterations in total
    double initial_cost = 0.0;
    double final_cost = 0.0;  // with the final weights
    size_t robust_num = 0;
    size_t robust_inliers = 0;  // robust factors within robust_threshold at the optimum
    double solve_time = 0.0;    // [s] factorizations and solves
    double total_time = 0.0;    // [s]
  };

  /// "converged", "iteration limit", "stalled" or "solver failure".
  static const char * toString(Summary::Termination termination);

  /// Throws std::invalid_argument for invalid parameters.
  explicit PoseGraph(const Params & params);
  ~PoseGraph();
  PoseGraph(const PoseGraph &) = delete;
  PoseGraph & operator=(const PoseGraph &) = delete;

  /// Adds a node at `initial`; returns its index.
  size_t addNode(const Pose & initial);
  /// A Gaussian on the pose of `node`; information in the coordinates of localDifference(pose,
  /// mean).
  void addPrior(size_t node, const Pose & mean, const Matrix6d & information, bool robust = false);
  /// The pose of `to` relative to `from` measured as `measured`; information in the coordinates of
  /// localDifference(relative pose, measured).
  void addBetween(
    size_t from, size_t to, const Pose & measured, const Matrix6d & information,
    bool robust = false);
  /// The point `offset` of `node` (node frame), plus the position bias, measured at `position`.
  void addPosition(
    size_t node, const Eigen::Vector3d & offset, const Eigen::Vector3d & position,
    const Eigen::Matrix3d & information, bool robust = true);
  /// The position bias's prior: mean and standard deviation per axis; an axis of deviation 0 is
  /// not estimated but fixed at the mean. By default the bias is fixed at zero.
  void setPositionBias(const Eigen::Vector3d & mean, const Eigen::Vector3d & sigma);
  /// An up direction measured in a body frame at `rotation` in the node's frame, e.g. by the
  /// accelerometer at a keyframe; `weight` relative to the others of its factor.
  struct GravityObservation
  {
    Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    double weight = 1.0;
  };
  /// The world's up (+z) seen from `node` measured as the weighted mean of rotation A up over the
  /// observations, A the gravity alignment (applied in each body frame: the accelerometer's
  /// mounting); information on the difference of the vectors.
  void addGravity(
    size_t node, const std::vector<GravityObservation> & observations,
    const Eigen::Matrix3d & information, bool robust = true);
  /// One observation in the node's frame.
  void addGravity(
    size_t node, const Eigen::Vector3d & up, const Eigen::Matrix3d & information,
    bool robust = true);
  /// The gravity alignment's prior: `mean` with a standard deviation per axis of the body frame
  /// [rad]; an axis of deviation 0 is fixed. By default the alignment is the identity.
  void setGravityAlignment(
    const Eigen::Vector3d & sigma,
    const Eigen::Quaterniond & mean = Eigen::Quaterniond::Identity());

  /// Optimizes from the current estimate. Throws std::invalid_argument for a factor's node out of
  /// range.
  Summary optimize();

  size_t nodeNum() const;
  const Pose & pose(size_t node) const;
  const Eigen::Vector3d & positionBias() const;
  const Eigen::Quaterniond & gravityAlignment() const;
  /// Whether each position factor (in the order added) is an inlier: within robust_threshold at
  /// the estimate (always for a non-robust one).
  std::vector<bool> positionInliers() const;
  /// The same for the prior, between and gravity factors.
  std::vector<bool> priorInliers() const;
  std::vector<bool> betweenInliers() const;
  std::vector<bool> gravityInliers() const;

private:
  template <typename Factors>
  std::vector<bool> inliers(const Factors & factors) const;

  struct Impl;
  Params params_;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mapping
}  // namespace amcl_3d

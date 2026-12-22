// Scan-to-map registration of the mapping odometry.
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <memory>
#include <vector>

#include "amcl_3d_core/types.hpp"
#include "amcl_3d_mapping/voxel_moments_map.hpp"

namespace amcl_3d
{
namespace mapping
{
/// Aligns a scan to the distributions of a VoxelMomentsMap (point-to-distribution NDT): each point
/// to the nearest distribution of its voxel and the 6 face neighbors in Mahalanobis distance, with
/// a Cauchy kernel, by Levenberg-Marquardt, optionally with a Gaussian prior on the pose (e.g. the
/// odometry prediction), so that directions the scan leaves unconstrained (a tunnel) follow the
/// prior. The per point terms run on the CPU (threads) or on a CUDA device, the same code.
class ScanRegistration
{
public:
  enum class Backend
  {
    kCpu,
    kCuda,
  };

  struct Params
  {
    double sigma = 0.05;  // [m] measurement noise added to every distribution: (Sigma + s^2 I)
    /// Planar and linear distributions constrain only their thin directions (as GICP's plane
    /// regularization): a direction is thin if its variance is at most max_flatness times the
    /// largest; the others get extended_variance. Otherwise the spread of a surface within its
    /// voxel also pulls along the surface, toward the voxel grid: a floor and walls bias the
    /// position along a corridor. Distributions with no thin direction (vegetation) stay as
    /// they are.
    double max_flatness = 0.05;
    double extended_variance = 100.0;       // [m^2]
    double max_mahalanobis_distance = 5.0;  // farther points are outliers
    double robust_scale = 2.0;              // Cauchy kernel scale, in Mahalanobis distance
    int max_iterations = 30;
    /// Stops when the step is below this ([m]; 1 rad counts as 10 m).
    double convergence = 1e-4;
    Backend backend = Backend::kCpu;
    int device = 0;         // CUDA device
    size_t thread_num = 4;  // 0: all hardware threads
  };

  /// A Gaussian on the pose: information in the coordinates of localDifference(pose, mean).
  struct Prior
  {
    Pose mean;
    Matrix6d information = Matrix6d::Zero();
  };

  struct Result
  {
    Pose pose;
    /// Gauss-Newton information of the scan term alone (the prior excluded), in the coordinates
    /// of retract() at `pose`: how well the scan constrains each direction.
    Matrix6d information = Matrix6d::Zero();
    double inlier_ratio = 0.0;  // points with a distribution within max_mahalanobis_distance
    int iterations = 0;
    bool converged = false;
  };

  /// Throws std::invalid_argument for invalid parameters, std::runtime_error for the CUDA backend
  /// without CUDA.
  explicit ScanRegistration(const Params & params);
  ~ScanRegistration();
  ScanRegistration(const ScanRegistration &) = delete;
  ScanRegistration & operator=(const ScanRegistration &) = delete;

  /// Sets the distributions of `map` as the target, stored in single precision relative to a
  /// voxel corner near `center` (the map frame is double).
  void setTarget(const VoxelMomentsMap & map, const Eigen::Vector3d & center);
  bool hasTarget() const;
  size_t targetSize() const;

  /// Aligns `points` (body frame) from `initial` (map frame). Requires hasTarget().
  Result align(
    const std::vector<Eigen::Vector3f> & points, const Pose & initial,
    const Prior * prior = nullptr) const;

  const Params & params() const { return params_; }

private:
  struct Impl;
  /// (Sigma + noise I)^-1 with the extended directions of a planar or linear Sigma replaced.
  Eigen::Matrix3d regularizedInformation(const Eigen::Matrix3d & covariance, double noise) const;
  /// Hessian, gradient, cost and inlier count of the scan term at `pose`.
  void accumulate(
    const Pose & pose, Matrix6d & hessian, Vector6d & gradient, double & cost,
    size_t & inliers) const;

  Params params_;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mapping
}  // namespace amcl_3d

#pragma once

#include "amcl_3d_core/measurement_model/measurement_model.hpp"

namespace amcl_3d
{
/// Likelihood of an external absolute pose observation (e.g. GNSS, motion capture, another
/// localizer), of all or some of its components:
///   log p(z | x) = -0.5 * e^T * W * e,  e = (p - p_z, log(q * q_z^-1))
/// where W is the inverse of the covariance of the observed components and zero for the others
/// (e.g. a GNSS fix observes x and y only). The rotation error is expressed about the fixed axes,
/// consistent with the covariance convention.
class PoseMeasurementModel : public MeasurementModel
{
public:
  /// `observation` must be finite and the covariance of the `observed` components (at least one)
  /// positive definite; the other components of the covariance are ignored
  /// (std::invalid_argument).
  explicit PoseMeasurementModel(
    const PoseWithCovariance & observation, const PoseComponents & observed = kAllPoseComponents);

  LogLikelihood computeLogLikelihood(const ParticleSet & particles) const override;
  /// d e / d eps = blockdiag(R, R) to first order in the rotation error.
  bool computeDerivatives(
    const ParticleSet & particles, LogLikelihoodDerivatives & derivatives) const override;
  /// The observed components drawn from the observation, the others those of `prior`.
  std::optional<Pose> samplePose(const Pose & prior, RandomGenerator & rng) const override;

private:
  /// e of `pose`, see the class comment.
  Vector6d errorOf(const Pose & pose) const;
  /// The pose whose error is `error`.
  Pose poseAt(const Vector6d & error) const;

  Pose observed_pose_;
  /// One unit column per observed component: maps them into a 6D error.
  Eigen::Matrix<double, 6, Eigen::Dynamic> selection_;
  Matrix6d information_;             // W
  Eigen::MatrixXd sqrt_covariance_;  // L * L^T = covariance of the observed components
};

}  // namespace amcl_3d

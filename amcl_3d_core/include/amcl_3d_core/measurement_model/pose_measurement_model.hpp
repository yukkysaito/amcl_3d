#pragma once

#include "amcl_3d_core/measurement_model/measurement_model.hpp"

namespace amcl_3d
{
/// How a PoseMeasurementModel uses its observation: a property of the sensor, the same for all its
/// measurements.
struct PoseObservationParams
{
  /// Components used, about the fixed axes: x, y, z, roll, pitch, yaw (e.g. GNSS: x, y,
  /// and yaw with two antennas). The covariance of the others is ignored.
  PoseComponents observed = kAllPoseComponents;
  /// Robust likelihood for a sensor with outliers that its covariance does not report (e.g. the
  /// heading of a dual antenna GNSS, which can be off by tens of degrees): the likelihood is a
  /// Gaussian plus a floor, the Gaussian's value at this Mahalanobis distance, so that an outlier
  /// leaves the weights nearly uniform instead of collapsing them. 0: Gaussian.
  double outlier_distance = 0.0;
};

/// Likelihood of an external absolute pose observation (e.g. GNSS, motion capture, another
/// localizer), of all or some of its components:
///   log p(z | x) = -0.5 * e^T * W * e,  e = (p - p_z, log(q * q_z^-1))
/// where W is the inverse of the covariance of the observed components and zero for the others
/// (e.g. a GNSS fix observes x and y only). The rotation error is expressed about the fixed axes,
/// consistent with the covariance convention. With PoseObservationParams::outlier_distance D,
///   log p(z | x) = log((exp(-0.5 * e^T * W * e) + exp(-0.5 * D^2)) / (1 + exp(-0.5 * D^2)))
class PoseMeasurementModel : public MeasurementModel
{
public:
  /// `observation` must be finite and the covariance of the observed components (at least one)
  /// positive definite; the other components of the covariance are ignored. outlier_distance must
  /// not be negative (std::invalid_argument).
  explicit PoseMeasurementModel(
    const PoseWithCovariance & observation, const PoseObservationParams & params = {});

  LogLikelihood computeLogLikelihood(const ParticleSet & particles) const override;
  /// d e / d eps = blockdiag(R, R) to first order in the rotation error. With an outlier floor, the
  /// gradient and the Gauss-Newton curvature of the Gaussian are weighted by its share of the
  /// likelihood (the curvature stays positive semi-definite).
  bool computeDerivatives(
    const ParticleSet & particles, LogLikelihoodDerivatives & derivatives) const override;
  /// The observed components drawn from the observation, the others those of `prior`.
  std::optional<Pose> samplePose(const Pose & prior, RandomGenerator & rng) const override;

private:
  /// e of `pose`, see the class comment.
  Vector6d errorOf(const Pose & pose) const;
  /// The pose whose error is `error`.
  Pose poseAt(const Vector6d & error) const;
  /// log p(z | x) given the squared Mahalanobis distance, and the share of the Gaussian in it.
  double logLikelihoodOf(double squared_distance, double * gaussian_share = nullptr) const;

  Pose observed_pose_;
  /// One unit column per observed component: maps them into a 6D error.
  Eigen::Matrix<double, 6, Eigen::Dynamic> selection_;
  Matrix6d information_;             // W
  Eigen::MatrixXd sqrt_covariance_;  // L * L^T = covariance of the observed components
  double log_outlier_floor_;         // -0.5 * D^2, -infinity without a floor
};

}  // namespace amcl_3d

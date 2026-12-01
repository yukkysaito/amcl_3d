#include "amcl_3d_core/measurement_model/pose_measurement_model.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
PoseMeasurementModel::PoseMeasurementModel(
  const PoseWithCovariance & observation, const PoseObservationParams & params)
: observed_pose_(observation.pose),
  log_outlier_floor_(
    params.outlier_distance > 0.0 ? -0.5 * params.outlier_distance * params.outlier_distance
                                  : -std::numeric_limits<double>::infinity())
{
  if (!(params.outlier_distance >= 0.0)) {
    throw std::invalid_argument("PoseMeasurementModel: outlier_distance must not be negative");
  }
  const PoseComponents & observed = params.observed;
  if (
    !observation.pose.position.allFinite() || !observation.pose.orientation.coeffs().allFinite()) {
    throw std::invalid_argument("PoseMeasurementModel: the observation is not finite");
  }
  std::vector<Eigen::Index> indices;
  for (Eigen::Index i = 0; i < 6; ++i) {
    if (observed[static_cast<size_t>(i)]) {
      indices.push_back(i);
    }
  }
  const auto observed_num = static_cast<Eigen::Index>(indices.size());
  if (observed_num == 0) {
    throw std::invalid_argument("PoseMeasurementModel: no component is observed");
  }
  selection_ = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, observed_num);
  // indexed, not selection^T * C * selection: the ignored components may be NaN
  Eigen::MatrixXd covariance(observed_num, observed_num);
  for (Eigen::Index r = 0; r < observed_num; ++r) {
    selection_(indices[r], r) = 1.0;
    for (Eigen::Index c = 0; c < observed_num; ++c) {
      covariance(r, c) = observation.covariance(indices[r], indices[c]);
    }
  }
  if (!covariance.allFinite()) {
    throw std::invalid_argument("PoseMeasurementModel: the observation is not finite");
  }
  const Eigen::LLT<Eigen::MatrixXd> llt(covariance);
  if (llt.info() != Eigen::Success) {
    throw std::invalid_argument("PoseMeasurementModel: covariance is not positive definite");
  }
  sqrt_covariance_ = llt.matrixL();
  information_ = selection_ * llt.solve(Eigen::MatrixXd::Identity(observed_num, observed_num)) *
                 selection_.transpose();
}

Vector6d PoseMeasurementModel::errorOf(const Pose & pose) const
{
  Vector6d error;
  error.head<3>() = pose.position - observed_pose_.position;
  error.tail<3>() = logMap(pose.orientation * observed_pose_.orientation.conjugate());
  return error;
}

Pose PoseMeasurementModel::poseAt(const Vector6d & error) const
{
  Pose pose;
  pose.position = observed_pose_.position + error.head<3>();
  pose.orientation = (expMap(error.tail<3>()) * observed_pose_.orientation).normalized();
  return pose;
}

double PoseMeasurementModel::logLikelihoodOf(double squared_distance, double * gaussian_share) const
{
  const double log_gaussian = -0.5 * squared_distance;
  if (!std::isfinite(log_outlier_floor_)) {
    if (gaussian_share) {
      *gaussian_share = 1.0;
    }
    return log_gaussian;
  }
  // log(exp(a) + exp(b)) - log(1 + exp(b)), stable for a far below b
  const auto log_add_exp = [](double a, double b) {
    const double high = std::max(a, b);
    return high + std::log1p(std::exp(-std::abs(a - b)));
  };
  if (gaussian_share) {
    *gaussian_share = 1.0 / (1.0 + std::exp(log_outlier_floor_ - log_gaussian));
  }
  return log_add_exp(log_gaussian, log_outlier_floor_) - log_add_exp(0.0, log_outlier_floor_);
}

LogLikelihood PoseMeasurementModel::computeLogLikelihood(const ParticleSet & particles) const
{
  LogLikelihood result;
  result.values.resize(static_cast<Eigen::Index>(particles.size()));
  for (size_t i = 0; i < particles.size(); ++i) {
    const Vector6d error = errorOf(particles.pose(i));
    result.values(static_cast<Eigen::Index>(i)) = logLikelihoodOf(error.dot(information_ * error));
  }
  return result;
}

bool PoseMeasurementModel::computeDerivatives(
  const ParticleSet & particles, LogLikelihoodDerivatives & derivatives) const
{
  derivatives.values.resize(static_cast<Eigen::Index>(particles.size()));
  derivatives.gradients.resize(particles.size());
  derivatives.hessians.resize(particles.size());
  derivatives.observation_num = 1;
  for (size_t i = 0; i < particles.size(); ++i) {
    const Pose pose = particles.pose(i);
    const Vector6d error = errorOf(pose);
    Matrix6d jacobian = Matrix6d::Zero();
    const Eigen::Matrix3d rotation = pose.orientation.toRotationMatrix();
    jacobian.topLeftCorner<3, 3>() = rotation;
    jacobian.bottomRightCorner<3, 3>() = rotation;
    double share = 1.0;
    derivatives.values(static_cast<Eigen::Index>(i)) =
      logLikelihoodOf(error.dot(information_ * error), &share);
    derivatives.gradients[i] = -share * (jacobian.transpose() * (information_ * error));
    derivatives.hessians[i] = share * (jacobian.transpose() * information_ * jacobian);
  }
  return true;
}

std::optional<Pose> PoseMeasurementModel::samplePose(
  const Pose & prior, RandomGenerator & rng) const
{
  std::normal_distribution<double> standard_normal(0.0, 1.0);
  Eigen::VectorXd standard_sample(sqrt_covariance_.cols());
  for (Eigen::Index i = 0; i < standard_sample.size(); ++i) {
    standard_sample(i) = standard_normal(rng);
  }
  // replace the observed components of the prior's error by a sample of the observation noise
  Vector6d error = errorOf(prior);
  error += selection_ * (sqrt_covariance_ * standard_sample - selection_.transpose() * error);
  return poseAt(error);
}

}  // namespace amcl_3d

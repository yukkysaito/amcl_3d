#include "amcl_3d_core/longitudinal_state_estimator.hpp"

#include <stdexcept>

namespace amcl_3d
{
namespace
{
/// Initial acceleration uncertainty: a car accelerates within a few m/s^2.
constexpr double kInitialAccelerationStddev = 3.0;  // [m/s^2]
}  // namespace

LongitudinalStateEstimator::LongitudinalStateEstimator(const Params & params) : params_(params)
{
  if (!(params_.jerk_noise > 0.0) || !(params_.speed_noise > 0.0)) {
    throw std::invalid_argument("LongitudinalStateEstimator: noise must be positive");
  }
}

LongitudinalStateEstimator::State LongitudinalStateEstimator::predict(const Time & stamp) const
{
  State state = state_;
  const double dt = stamp - state.stamp;
  if (!(dt > 0.0)) {
    return state;
  }
  Eigen::Matrix2d transition;
  transition << 1.0, dt, 0.0, 1.0;
  // white jerk integrated into the acceleration and the speed
  const double q = params_.jerk_noise * params_.jerk_noise;
  Eigen::Matrix2d noise;
  noise << q * dt * dt * dt / 3.0, q * dt * dt / 2.0, q * dt * dt / 2.0, q * dt;
  state.speed += dt * state.acceleration;
  state.covariance = transition * state.covariance * transition.transpose() + noise;
  state.stamp = stamp;
  return state;
}

void LongitudinalStateEstimator::addSpeed(const Time & stamp, double speed)
{
  const double variance = params_.speed_noise * params_.speed_noise;
  if (!initialized_) {
    state_ = State{};
    state_.speed = speed;
    state_.covariance.diagonal() << variance,
      kInitialAccelerationStddev * kInitialAccelerationStddev;
    state_.stamp = stamp;
    initialized_ = true;
    return;
  }
  state_ = predict(stamp);
  // the speed is observed: gain = first column of the covariance / its innovation variance
  const Eigen::Matrix2d & p = state_.covariance;
  const Eigen::Vector2d gain = p.col(0) / (p(0, 0) + variance);
  const double innovation = speed - state_.speed;
  state_.speed += gain(0) * innovation;
  state_.acceleration += gain(1) * innovation;
  // Joseph form: stays symmetric positive definite
  Eigen::Matrix2d i_kh = Eigen::Matrix2d::Identity();
  i_kh.col(0) -= gain;
  state_.covariance = i_kh * p * i_kh.transpose() + variance * gain * gain.transpose();
}

}  // namespace amcl_3d

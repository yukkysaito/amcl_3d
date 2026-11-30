#pragma once

#include <Eigen/Core>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Forward speed and acceleration of a vehicle from its wheel speed, e.g. for the acceleration a
/// planner needs.
///
/// Kalman filter on (speed, acceleration) with a white jerk: unlike a low-passed derivative of the
/// speed (Autoware's twist2accel), the acceleration follows a ramp without a steady lag, so it is
/// less noisy for the same delay. An accelerometer was evaluated as a second observation and
/// dropped: on the evaluated vehicle its reading lags the wheel speed's derivative by 0.2 s and
/// improved neither lag nor noise (docs/evaluation.md).
///
/// Speeds are processed in arrival order; one older than the state updates it without moving back
/// in time.
class LongitudinalStateEstimator
{
public:
  struct Params
  {
    double jerk_noise = 0.5;    // [m/s^3 * sqrt(s)] random walk of the acceleration
    double speed_noise = 0.02;  // [m/s] of the wheel speed
  };

  struct State
  {
    double speed = 0.0;                                    // [m/s]
    double acceleration = 0.0;                             // [m/s^2]
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();  // of (speed, acceleration)
    Time stamp;
  };

  LongitudinalStateEstimator() = default;
  /// Throws std::invalid_argument for a non-positive noise.
  explicit LongitudinalStateEstimator(const Params & params);

  /// Forward speed in the base frame, e.g. the wheel speed. The first one starts the filter.
  void addSpeed(const Time & stamp, double speed);

  bool isInitialized() const { return initialized_; }
  /// The state predicted to `stamp` (not before the last speed); requires isInitialized().
  State predict(const Time & stamp) const;
  const State & state() const { return state_; }

private:
  Params params_;
  bool initialized_ = false;
  State state_;
};

}  // namespace amcl_3d

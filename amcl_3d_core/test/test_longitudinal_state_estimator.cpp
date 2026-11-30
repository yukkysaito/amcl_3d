#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <stdexcept>

#include "amcl_3d_core/longitudinal_state_estimator.hpp"

namespace amcl_3d
{
namespace
{
constexpr double kRate = 100.0;  // [Hz] wheel speed

Time at(int i) { return Time::fromSeconds(i / kRate); }
}  // namespace

TEST(LongitudinalStateEstimator, FollowsAConstantAcceleration)
{
  LongitudinalStateEstimator estimator;
  for (int i = 0; i <= 5 * kRate; ++i) {
    estimator.addSpeed(at(i), 1.0 + 2.0 * i / kRate);
  }
  const auto & state = estimator.state();
  EXPECT_NEAR(state.acceleration, 2.0, 0.01);  // no steady lag on a ramp
  EXPECT_NEAR(state.speed, 11.0, 0.01);
  EXPECT_NEAR(estimator.predict(Time::fromSeconds(5.5)).speed, 12.0, 0.02);
  EXPECT_EQ(estimator.predict(Time::fromSeconds(1.0)).stamp, state.stamp);  // not backwards
}

TEST(LongitudinalStateEstimator, SmoothsTheSpeedNoise)
{
  // 0.02 m/s of white speed noise differentiated at 100 Hz is 2.8 m/s^2 of noise
  LongitudinalStateEstimator estimator;
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0.0, 0.02);
  double sum_squares = 0.0;
  int n = 0;
  for (int i = 0; i <= 20 * kRate; ++i) {
    estimator.addSpeed(at(i), 5.0 + noise(rng));
    if (i > 2 * kRate) {
      sum_squares += std::pow(estimator.state().acceleration, 2);
      ++n;
    }
  }
  EXPECT_LT(std::sqrt(sum_squares / n), 0.1);
  // the covariance is consistent with the error
  EXPECT_GT(std::sqrt(estimator.state().covariance(1, 1)), 0.02);
  EXPECT_LT(std::sqrt(estimator.state().covariance(1, 1)), 0.3);
}

TEST(LongitudinalStateEstimator, RejectsNonPositiveNoise)
{
  LongitudinalStateEstimator::Params params;
  params.speed_noise = 0.0;
  EXPECT_THROW(LongitudinalStateEstimator{params}, std::invalid_argument);
}

}  // namespace amcl_3d

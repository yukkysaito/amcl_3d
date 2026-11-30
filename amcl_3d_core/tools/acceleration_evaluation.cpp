// Longitudinal acceleration estimates on a dataset of extract_autoware_dataset.py.
//
//   acceleration_evaluation <dataset_dir> [key=value ...]
//
// Reference: the wheel speed smoothed by a centered (non-causal) Gaussian of `reference_sigma`
// and differentiated, i.e. without lag. Compared, causal:
// - twist2accel: Autoware's estimate, the wheel speed differentiated and low-passed
//   (out = gain * out + (1 - gain) * dv/dt; Autoware: gain 0.9 on the EKF twist at 50 Hz), per
//   wheel speed message and at 50 Hz
// - LongitudinalStateEstimator (wheel speed)
// - the accelerometer itself, gravity removed with the ground truth attitude, offset removed
// on a 100 Hz grid while moving (> 0.5 m/s): RMSE against the reference, the lag (the delay that
// fits the reference best) and the noise (RMS of the 10 ms change).
//
// Options: jerk_noise=<m/s^3*sqrt(s)> speed_noise=<m/s> reference_sigma=<s>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "amcl_3d_core/longitudinal_state_estimator.hpp"
#include "autoware_dataset.hpp"

using amcl_3d::LongitudinalStateEstimator;
using amcl_3d::Time;
using autoware_dataset::Row;

namespace
{
constexpr double kStep = 0.01;  // [s] evaluation grid

/// Piecewise constant series (the latest value at each time).
struct Series
{
  std::vector<double> stamps;  // [s]
  std::vector<double> values;

  void add(double stamp, double value)
  {
    stamps.push_back(stamp);
    values.push_back(value);
  }
  double at(double stamp) const
  {
    const auto next = std::upper_bound(stamps.begin(), stamps.end(), stamp);
    return next == stamps.begin() ? values.front() : values[next - stamps.begin() - 1];
  }
};

struct Metrics
{
  double rmse = 0.0;
  double lag = 0.0;  // [s]
  double noise = 0.0;
};

Metrics evaluate(
  const std::vector<double> & estimate, const std::vector<double> & reference,
  const std::vector<bool> & moving)
{
  auto mean_square = [&](size_t shift) {
    double sum = 0.0;
    size_t n = 0;
    for (size_t i = shift; i < estimate.size(); ++i) {
      if (moving[i]) {
        const double e = estimate[i] - reference[i - shift];
        sum += e * e;
        ++n;
      }
    }
    return sum / static_cast<double>(std::max<size_t>(n, 1));
  };
  Metrics metrics;
  metrics.rmse = std::sqrt(mean_square(0));
  size_t best = 0;
  for (size_t shift = 1; shift < 50; ++shift) {
    if (mean_square(shift) < mean_square(best)) {
      best = shift;
    }
  }
  metrics.lag = static_cast<double>(best) * kStep;
  double sum = 0.0;
  size_t n = 0;
  for (size_t i = 1; i < estimate.size(); ++i) {
    if (moving[i]) {
      sum += (estimate[i] - estimate[i - 1]) * (estimate[i] - estimate[i - 1]);
      ++n;
    }
  }
  metrics.noise = std::sqrt(sum / static_cast<double>(std::max<size_t>(n, 1)));
  return metrics;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "usage: acceleration_evaluation <dataset_dir> [key=value ...]\n";
    return 1;
  }
  LongitudinalStateEstimator::Params params;
  double reference_sigma = 0.15;
  std::map<std::string, double *> options{
    {"jerk_noise", &params.jerk_noise},
    {"speed_noise", &params.speed_noise},
    {"reference_sigma", &reference_sigma}};
  for (int i = 2; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto eq = arg.find('=');
    const auto option = options.find(arg.substr(0, eq));
    if (eq == std::string::npos || option == options.end()) {
      throw std::invalid_argument("unknown option: " + arg);
    }
    std::istringstream(arg.substr(eq + 1)) >> *option->second;
  }

  const std::string directory = argv[1];
  std::vector<Row> velocity = autoware_dataset::loadRows(directory, "velocity");
  const std::vector<Row> imu = autoware_dataset::loadRows(directory, "imu");
  autoware_dataset::Trajectory attitude;
  for (const auto & row : autoware_dataset::loadRows(directory, "gt")) {
    amcl_3d::Pose pose;
    pose.orientation =
      Eigen::Quaterniond(row.values[6], row.values[3], row.values[4], row.values[5]).normalized();
    attitude.add(row.stamp, pose);
  }
  // the velocity reports repeat stamps
  velocity.erase(
    std::unique(
      velocity.begin(), velocity.end(),
      [](const Row & a, const Row & b) { return a.stamp == b.stamp; }),
    velocity.end());
  if (velocity.size() < 2 || imu.empty()) {
    throw std::runtime_error("no velocity or imu rows in " + directory);
  }
  const int64_t t0 = velocity.front().stamp;
  auto seconds = [t0](int64_t stamp) { return static_cast<double>(stamp - t0) * 1e-9; };

  // ---- reference: centered Gaussian smoothing of the wheel speed, differentiated ----
  Series speed;
  for (const auto & row : velocity) {
    speed.add(seconds(row.stamp), row.values[0]);
  }
  const double duration = speed.stamps.back();
  std::vector<double> grid_speed;
  for (double t = 0.0; t < duration; t += kStep) {
    grid_speed.push_back(speed.at(t));
  }
  const int half = static_cast<int>(4.0 * reference_sigma / kStep);
  std::vector<double> kernel;
  double kernel_sum = 0.0;
  for (int k = -half; k <= half; ++k) {
    kernel.push_back(std::exp(-0.5 * std::pow(k * kStep / reference_sigma, 2)));
    kernel_sum += kernel.back();
  }
  const size_t n = grid_speed.size();
  std::vector<double> smooth(n, 0.0), reference(n, 0.0);
  std::vector<bool> moving(n, false);
  for (size_t i = 0; i < n; ++i) {
    for (int k = -half; k <= half; ++k) {
      const auto j = static_cast<size_t>(
        std::clamp<int64_t>(static_cast<int64_t>(i) + k, 0, static_cast<int64_t>(n) - 1));
      smooth[i] += kernel[k + half] * grid_speed[j] / kernel_sum;
    }
  }
  for (size_t i = 1; i + 1 < n; ++i) {
    reference[i] = (smooth[i + 1] - smooth[i - 1]) / (2.0 * kStep);
    moving[i] = std::abs(grid_speed[i]) > 0.5 && i > static_cast<size_t>(half) &&
                i + static_cast<size_t>(half) < n;
  }

  auto on_grid = [n](const Series & series) {
    std::vector<double> values(n);
    for (size_t i = 0; i < n; ++i) {
      values[i] = series.at(static_cast<double>(i) * kStep);
    }
    return values;
  };
  auto print = [](const std::string & name, const Metrics & m) {
    std::printf(
      "  %-38s rmse %.3f m/s^2, lag %3.0f ms, noise %.4f m/s^2\n", name.c_str(), m.rmse,
      m.lag * 1000.0, m.noise);
  };
  std::printf("%zu velocity, %zu imu rows, %.0f s\n", velocity.size(), imu.size(), duration);

  // ---- twist2accel: at the wheel speed rate and at the 50 Hz of Autoware's EKF twist ----
  for (const double rate : {0.0, 50.0}) {
    for (const double gain : {0.8, 0.9, 0.95}) {
      Series acceleration;
      double filtered = 0.0;
      size_t previous = 0;
      for (size_t i = 1; i < velocity.size(); ++i) {
        const double dt = static_cast<double>(velocity[i].stamp - velocity[previous].stamp) * 1e-9;
        if (rate > 0.0 && dt < 1.0 / rate - 1e-3) {
          continue;
        }
        filtered = gain * filtered +
                   (1.0 - gain) * (velocity[i].values[0] - velocity[previous].values[0]) / dt;
        acceleration.add(seconds(velocity[i].stamp), filtered);
        previous = i;
      }
      char name[64];
      std::snprintf(
        name, sizeof(name), "twist2accel, gain %.2f, %s", gain,
        rate > 0.0 ? "50 Hz" : "every message");
      print(name, evaluate(on_grid(acceleration), reference, moving));
    }
  }

  // ---- LongitudinalStateEstimator ----
  LongitudinalStateEstimator estimator(params);
  Series acceleration;
  for (const auto & row : velocity) {
    estimator.addSpeed(Time{row.stamp}, row.values[0]);
    acceleration.add(seconds(row.stamp), estimator.state().acceleration);
  }
  print("LongitudinalStateEstimator", evaluate(on_grid(acceleration), reference, moving));

  // ---- the accelerometer, gravity removed with the ground truth attitude, against the reference
  Series accelerometer;
  for (const auto & row : imu) {
    if (attitude.covers(row.stamp)) {
      const Eigen::Vector3d gravity =
        attitude.at(row.stamp).orientation.conjugate() * Eigen::Vector3d(0.0, 0.0, -9.80665);
      accelerometer.add(seconds(row.stamp), row.values[3] + gravity.x());
    }
  }
  const std::vector<double> measured = on_grid(accelerometer);
  // its constant offset (bias) removed
  double offset = 0.0;
  size_t moving_num = 0;
  for (size_t i = 0; i < n; ++i) {
    if (moving[i]) {
      offset += measured[i] - reference[i];
      ++moving_num;
    }
  }
  offset /= static_cast<double>(std::max<size_t>(moving_num, 1));
  std::vector<double> unbiased = measured;
  for (double & value : unbiased) {
    value -= offset;
  }
  print("accelerometer (unfiltered)", evaluate(unbiased, reference, moving));
  std::printf("  accelerometer offset: %+.3f m/s^2\n", offset);
  return 0;
}

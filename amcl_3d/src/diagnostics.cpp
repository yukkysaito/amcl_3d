#include "amcl_3d/diagnostics.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace amcl_3d
{
namespace
{
using diagnostic_msgs::msg::DiagnosticStatus;

std::string format(double value, const char * format = "%.3f")
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), format, value);
  return buffer;
}

diagnostic_msgs::msg::KeyValue keyValue(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}
}  // namespace

void LocalizationDiagnostics::onScan(
  std::optional<double> inlier_ratio, double likelihood, double now)
{
  last_scan_time_ = now;
  last_scan_likelihood_ = likelihood;
  last_inlier_ratio_ = inlier_ratio;
  const bool poor = inlier_ratio && *inlier_ratio < params_.min_inlier_ratio;
  poor_scans_in_row_ = poor ? poor_scans_in_row_ + 1 : 0;
}

void LocalizationDiagnostics::reset()
{
  last_scan_time_.reset();
  last_scan_likelihood_ = 0.0;
  last_inlier_ratio_.reset();
  poor_scans_in_row_ = 0;
}

DiagnosticStatus LocalizationDiagnostics::status(
  const Localizer & localizer, bool has_map, double now,
  const std::vector<SensorId> & scan_sensors) const
{
  DiagnosticStatus status;
  status.name = "localization";
  for (const auto & [name, time] : input_times_) {
    status.values.push_back(keyValue(name + " age [s]", format(now - time)));
  }
  if (!has_map) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "no map";
    return status;
  }
  if (!localizer.isInitialized()) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "not initialized (waiting for the initial pose)";
    return status;
  }

  const PoseWithCovariance estimate = localizer.estimate();
  const Eigen::Matrix2d horizontal = estimate.covariance.topLeftCorner<2, 2>();
  const double position_stddev = std::sqrt(std::max(
    0.0, Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(horizontal).eigenvalues().maxCoeff()));
  const double yaw_stddev = std::sqrt(std::max(0.0, estimate.covariance(5, 5)));
  const double particle_num = static_cast<double>(localizer.particles().size());

  std::vector<std::string> problems;
  status.level = DiagnosticStatus::OK;
  const auto raise = [&](unsigned char level, const std::string & problem) {
    status.level = std::max(status.level, level);
    problems.push_back(problem);
  };
  if (poor_scans_in_row_ >= params_.poor_scan_num) {
    raise(DiagnosticStatus::ERROR, "scans do not fit the map");
  }
  if (!last_scan_time_) {
    raise(DiagnosticStatus::WARN, "no scan since initialization");
  } else if (now - *last_scan_time_ > params_.max_scan_age) {
    raise(DiagnosticStatus::WARN, "no scan for " + format(now - *last_scan_time_, "%.1f") + " s");
  }
  if (position_stddev > params_.max_position_stddev) {
    raise(DiagnosticStatus::WARN, "uncertain position");
  }
  std::optional<WeakestDirection> weakest;
  if (params_.min_scan_constraint_ratio > 0.0) {
    std::optional<Matrix6d> constraints;
    for (const SensorId sensor : scan_sensors) {
      if (const auto c = localizer.lastScanConstraints(sensor)) {
        constraints = constraints.value_or(Matrix6d::Zero()) + *c;
      }
    }
    if (constraints) {
      weakest = weakestPositionDirection(*constraints);
      if (weakest->ratio < params_.min_scan_constraint_ratio) {
        raise(DiagnosticStatus::WARN, "scan degenerate");
      }
    }
  }
  for (size_t i = 0; i < problems.size(); ++i) {
    status.message += (i > 0 ? "; " : "") + problems[i];
  }
  if (problems.empty()) {
    status.message = "ok";
  }

  status.values.push_back(keyValue(
    "scan likelihood (best particle, per point)",
    last_scan_time_ ? format(last_scan_likelihood_, "%.5f") : "-"));
  status.values.push_back(keyValue("poor scans in a row", std::to_string(poor_scans_in_row_)));
  status.values.push_back(keyValue(
    "scan inlier ratio (points near the map at the estimate)",
    last_inlier_ratio_ ? format(*last_inlier_ratio_, "%.2f") : "-"));
  status.values.push_back(
    keyValue("scan age [s]", last_scan_time_ ? format(now - *last_scan_time_) : "-"));
  status.values.push_back(keyValue("position std dev [m]", format(position_stddev)));
  status.values.push_back(keyValue("yaw std dev [deg]", format(yaw_stddev * 180.0 / M_PI)));
  status.values.push_back(keyValue("particles", std::to_string(localizer.particles().size())));
  status.values.push_back(keyValue(
    "effective sample size ratio",
    format(particle_num > 0.0 ? localizer.effectiveSampleSize() / particle_num : 0.0)));
  if (weakest) {
    const Eigen::Vector3d direction = estimate.pose.orientation * weakest->direction;
    status.values.push_back(keyValue("scan constraint ratio", format(weakest->ratio, "%.4f")));
    status.values.push_back(keyValue(
      "least constrained direction (global frame)", format(direction.x(), "%.2f") + " " +
                                                      format(direction.y(), "%.2f") + " " +
                                                      format(direction.z(), "%.2f")));
  }
  status.values.push_back(
    keyValue("expansion resets", std::to_string(localizer.expansionResetCount())));
  status.values.push_back(keyValue("sensor resets", std::to_string(localizer.sensorResetCount())));
  status.values.push_back(keyValue(
    "angular velocity bias z [rad/s]", format(localizer.angularVelocityBias().z(), "%.5f")));
  return status;
}

}  // namespace amcl_3d

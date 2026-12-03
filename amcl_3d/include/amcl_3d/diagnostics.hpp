#pragma once

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "amcl_3d_core/localizer.hpp"

namespace amcl_3d
{
/// Health of the localization, for /diagnostics: whether it is initialized, whether the scans
/// still fit the map, whether they keep coming, and how uncertain the estimate is. Times are in
/// seconds of the node clock.
class LocalizationDiagnostics
{
public:
  struct Params
  {
    /// ERROR when the best particle's per-point likelihood of this many scans in a row is below
    /// min_scan_likelihood: the scans no longer fit the map where the particles are (lost, or
    /// most of the map changed). The likelihood is a geometric mean over the points: with the
    /// default likelihood field (sigma 0.2 m, 1 m cutoff) 1e-4 means about 70 % of the points
    /// far from the map. The position std dev cannot tell this: a lost filter can be confident.
    double min_scan_likelihood = 1e-4;
    size_t poor_scan_num = 5;
    /// WARN when no scan updated the filter for this long: it only predicts.
    double max_scan_age = 1.0;
    /// WARN when the std dev of the position (largest horizontal axis) exceeds this.
    double max_position_stddev = 1.0;
    /// WARN "scan degenerate" when the newest scans (of all the LiDARs together) constrain the
    /// least constrained direction of the position less than this fraction of the most
    /// constrained one (weakestPositionDirection() of Localizer::lastScanConstraints()): there the
    /// position comes from the prediction, e.g. along a tunnel. On the Autoware rosbags the ratio
    /// was 0.1 in streets (0.02-0.03 at the lowest) and 0.003 in a tunnel. 0: not checked.
    double min_scan_constraint_ratio = 0.01;
  };

  explicit LocalizationDiagnostics(const Params & params) : params_(params) {}

  /// A message of the input `name` arrived (reported as its age).
  void onInput(const std::string & name, double now) { input_times_[name] = now; }
  /// A scan updated the filter, its best particle explaining a point with `likelihood`.
  void onScan(double likelihood, double now);
  /// The filter was (re)initialized: the scan history no longer applies.
  void reset();

  /// `scan_sensors`: the sensors of the LiDARs, whose scan constraints are summed.
  diagnostic_msgs::msg::DiagnosticStatus status(
    const Localizer & localizer, bool has_map, double now,
    const std::vector<SensorId> & scan_sensors = {Localizer::kPointCloudSensor}) const;

private:
  Params params_;
  std::map<std::string, double> input_times_;
  std::optional<double> last_scan_time_;
  double last_scan_likelihood_ = 0.0;
  size_t poor_scans_in_row_ = 0;
};

}  // namespace amcl_3d

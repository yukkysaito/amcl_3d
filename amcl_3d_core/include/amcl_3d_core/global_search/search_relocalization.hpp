#pragma once

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include "amcl_3d_core/global_search/branch_and_bound_search.hpp"
#include "amcl_3d_core/pose_sampler/mixture_pose_sampler.hpp"
#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Recovery from a localization failure by global search, after Akai ("Reliable Monte Carlo
/// localization for mobile robots", J. Field Robotics 2023), which fuses MCL with a global
/// localizer when the estimate is unreliable:
/// - suspicion: the inlier ratio of the scans at the estimate (Localizer::lastScanInlierRatio())
///   stays below `suspect_inlier_ratio` for `poor_scan_num` scans: the newest scan is searched
///   around the estimate (BranchAndBoundSearch), at most every `search_interval`;
/// - verification: a candidate replaces the estimate only if it scores `min_score_gain` more than
///   the estimate does on the same scan (BranchAndBoundSearch::score()). How well a scan can fit
///   depends on the scene (open areas, objects not in the map), so no threshold on the fit alone
///   tells a wrong estimate from a poor scene; a pose nearby that fits clearly better does;
/// - restart: the particles start again around the better candidates besides the estimate, as in
///   initialization, and the next scans decide between them. The estimate keeps
///   `estimate_weight` of them, in case the candidate fits this scan only.
///
/// Expansion resetting spreads the particles around a wrong estimate by a fixed amount; the search
/// finds the pose wherever it is within `radius`.
///
/// Only the decisions are here: the caller runs the search (in the background, it takes up to its
/// timeout) and restarts the filter.
class SearchRelocalization
{
public:
  struct Params
  {
    /// Right poses scored an inlier ratio of 0.44 and more in 95 % of the scans of the Odaiba
    /// rosbag (median 0.73); a few meters off, 0.4 and less. Higher than the diagnostics' lost
    /// threshold (LocalizationDiagnostics, 0.2) on purpose: a suspicion costs only a search.
    double suspect_inlier_ratio = 0.5;
    size_t poor_scan_num = 5;
    /// [s] between searches.
    double search_interval = 10.0;
    /// Candidates must score this much more than the estimate (fractions of the scan points).
    double min_score_gain = 0.1;
    /// The search region around the estimate [m]: horizontally, vertically.
    double radius = 20.0;
    double half_height = 3.0;
    /// Yaws searched around the estimate's [rad] (pi: all). A lost estimate is mostly off in
    /// position: the yaw drifts less, and the search takes about yaw_range / pi of the time.
    double yaw_range = M_PI / 4.0;
    /// Spread of the particles around each candidate: x, y, z [m], roll, pitch, yaw [rad].
    Vector6d candidate_stddev = (Vector6d() << 0.5, 0.5, 0.3, 0.03, 0.03, 0.05).finished();
    /// Fraction of the particles restarted around the estimate (with its covariance).
    double estimate_weight = 0.5;
  };

  /// Throws std::invalid_argument for invalid parameters.
  static void validate(const Params & params);
  /// Throws std::invalid_argument for invalid parameters.
  explicit SearchRelocalization(const Params & params);

  /// Feeds the inlier ratio of the scan at `stamp` (nullopt: unknown, ignored). True when the
  /// estimate is suspect and a search should start now.
  bool addScan(std::optional<double> inlier_ratio, const Time & stamp);
  /// Forgets the poor scans so far, e.g. after (re)initialization. The interval since the last
  /// search still applies, also after a restart from it (unless the clock jumps back).
  void reset() { poor_scan_num_ = 0; }

  /// The search region around `estimate`.
  SearchRegion region(const Pose & estimate) const;
  /// The score a candidate needs to replace an estimate of `estimate_score`
  /// (BranchAndBoundSearch::score()): pass it to the search, whose candidates then all qualify.
  double minCandidateScore(double estimate_score) const
  {
    return estimate_score + params_.min_score_gain;
  }

  /// The mixture to restart the particles from at the time of `estimate`: `candidates` (scoring
  /// minCandidateScore()) of the scan searched when the estimate was `searched_estimate`, moved on
  /// by the motion of the estimate since (the filter follows the motion even when it is lost),
  /// and the estimate. Requires candidates.
  std::vector<MixturePoseSampler::Component> restartComponents(
    const std::vector<PoseCandidate> & candidates, const Pose & searched_estimate,
    const PoseWithCovariance & estimate) const;

  const Params & params() const { return params_; }

private:
  Params params_;
  size_t poor_scan_num_ = 0;
  std::optional<Time> last_search_;
};

}  // namespace amcl_3d

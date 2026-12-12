#pragma once

#include <Eigen/Geometry>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>

#include "amcl_3d/global_search_task.hpp"
#include "amcl_3d_core/global_search/search_relocalization.hpp"
#include "amcl_3d_core/localizer.hpp"

namespace amcl_3d
{
/// SearchRelocalization with its search in the background, for a node: fed after every scan, it
/// searches a poorly fitting scan around the estimate while the scans keep being fused, and
/// restarts the particles at the clearly better candidates once the search is done.
class BackgroundRelocalization
{
public:
  /// A finished search.
  struct Outcome
  {
    size_t candidate_num = 0;  // better than the estimate: the particles restarted if any
    double best_score = 0.0;
    double best_distance = 0.0;  // [m] of the best candidate from the estimate searched
    double estimate_score = 0.0;
    double seconds = 0.0;
    size_t restart_num = 0;  // since construction, this one included

    bool restarted() const { return candidate_num > 0; }
    /// One line for logs.
    std::string description() const
    {
      char line[256];
      if (!restarted()) {
        std::snprintf(
          line, sizeof(line),
          "relocalization: no pose fits clearly better than the estimate (%.0f %% of the scan in "
          "the map, %.2f s)",
          estimate_score * 100.0, seconds);
      } else {
        std::snprintf(
          line, sizeof(line),
          "relocalization: restarted at %zu candidates, the best %.1f m from the estimate with "
          "%.0f %% of the scan in the map (the estimate %.0f %%); %zu so far",
          candidate_num, best_distance, best_score * 100.0, estimate_score * 100.0, restart_num);
      }
      return line;
    }
  };

  /// Throws std::invalid_argument for invalid parameters.
  explicit BackgroundRelocalization(const SearchRelocalization::Params & params)
  : relocalization_(params)
  {
  }

  /// After `localizer` fused `scan` (base frame) with `inlier_ratio`
  /// (Localizer::lastScanInlierRatio()): starts a search around the estimate if the scans fit
  /// poorly; `attitude` levels the scan (e.g. GravityAttitude, else the estimate's). True if a
  /// search started.
  bool onScan(
    const Localizer & localizer, std::optional<double> inlier_ratio,
    std::shared_ptr<const BranchAndBoundSearch> search, std::shared_ptr<const PointCloud> scan,
    const Eigen::Quaterniond & attitude)
  {
    if (!search || task_.running() || !relocalization_.addScan(inlier_ratio, localizer.stamp())) {
      return false;
    }
    estimate_ = localizer.estimate();
    estimate_score_ = search->score(*scan, estimate_.pose);
    task_.start(
      std::move(search), std::move(scan), attitude, relocalization_.region(estimate_.pose),
      localizer.stamp(), relocalization_.minCandidateScore(estimate_score_));
    return true;
  }

  /// The outcome of a finished search, once; if it found better candidates, `localizer` restarted
  /// around them and its current estimate, with its initial particle number. The caller then
  /// resets what referred to the previous particles (and reset() this). Rethrows the search's
  /// exception.
  std::optional<Outcome> poll(Localizer & localizer)
  {
    std::optional<GlobalSearchTask::Outcome> finished = task_.poll();
    if (!finished || discard_ || !localizer.isInitialized()) {
      discard_ = discard_ && !finished;
      return std::nullopt;
    }
    const BranchAndBoundSearch::Result & result = finished->result;
    Outcome outcome;
    outcome.candidate_num = result.candidates.size();
    outcome.estimate_score = estimate_score_;
    outcome.seconds = result.seconds;
    outcome.restart_num = restart_num_;
    if (result.candidates.empty()) {
      return outcome;
    }
    outcome.best_score = result.candidates.front().score;
    outcome.best_distance =
      (result.candidates.front().pose.position - estimate_.pose.position).norm();
    const MixturePoseSampler sampler(
      relocalization_.restartComponents(result.candidates, estimate_.pose, localizer.estimate()));
    localizer.initialize(
      [&sampler](RandomGenerator & rng) { return sampler.sample(rng); },
      localizer.params().initial_particle_num, localizer.stamp());
    outcome.restart_num = ++restart_num_;
    return outcome;
  }

  /// After (re)initialization: the poor scans so far no longer count, and the result of a running
  /// search, which refers to the previous estimate, is dropped.
  void reset()
  {
    relocalization_.reset();
    discard_ = task_.running();
  }

private:
  SearchRelocalization relocalization_;
  GlobalSearchTask task_;
  PoseWithCovariance estimate_;  // when the running search started
  double estimate_score_ = 0.0;
  bool discard_ = false;  // the result of the running search
  size_t restart_num_ = 0;
};

}  // namespace amcl_3d

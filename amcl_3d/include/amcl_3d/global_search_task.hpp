#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <utility>

#include "amcl_3d_core/global_search/branch_and_bound_search.hpp"
#include "amcl_3d_core/pose_sampler/mixture_pose_sampler.hpp"
#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// A BranchAndBoundSearch in the background (it takes up to its timeout), polled from the
/// node's callbacks, which keep running meanwhile.
class GlobalSearchTask
{
public:
  struct Outcome
  {
    BranchAndBoundSearch::Result result;
    Time stamp;  // of the scan searched
  };

  /// Starts a search of `scan` (base frame) taken at `stamp`; false if one is running.
  bool start(
    std::shared_ptr<const BranchAndBoundSearch> search, std::shared_ptr<const PointCloud> scan,
    const Eigen::Quaterniond & attitude, const SearchRegion & region, const Time & stamp)
  {
    if (running()) {
      return false;
    }
    future_ = std::async(
      std::launch::async,
      [search = std::move(search), scan = std::move(scan), attitude, region, stamp]() {
        return Outcome{search->search(*scan, attitude, region), stamp};
      });
    return true;
  }

  /// Started and not yet polled.
  bool running() const { return future_.valid(); }

  /// The outcome of a finished search, once. Rethrows its exception.
  std::optional<Outcome> poll()
  {
    if (
      !future_.valid() || future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return std::nullopt;
    }
    return future_.get();
  }

private:
  std::future<Outcome> future_;
};

/// The particles of a global search: a Gaussian of `stddev` (x, y, z, roll, pitch, yaw) around
/// each candidate, of equal weights, for MixturePoseSampler.
inline std::vector<MixturePoseSampler::Component> candidateComponents(
  const std::vector<PoseCandidate> & candidates, const Vector6d & stddev)
{
  std::vector<MixturePoseSampler::Component> components;
  for (const PoseCandidate & candidate : candidates) {
    components.push_back({candidate.pose, stddev.cwiseAbs2().asDiagonal().toDenseMatrix(), 1.0});
  }
  return components;
}

}  // namespace amcl_3d

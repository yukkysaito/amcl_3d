#include "amcl_3d_core/global_search/search_relocalization.hpp"

#include <cmath>
#include <stdexcept>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
void SearchRelocalization::validate(const Params & params)
{
  if (
    !(params.suspect_inlier_ratio >= 0.0 && params.suspect_inlier_ratio <= 1.0) ||
    params.poor_scan_num == 0 || !(params.search_interval >= 0.0) ||
    !(params.min_score_gain >= 0.0) || !(params.radius > 0.0) || !(params.half_height >= 0.0) ||
    !(params.yaw_range > 0.0) || !(params.estimate_weight >= 0.0 && params.estimate_weight < 1.0) ||
    !params.candidate_stddev.allFinite()) {
    throw std::invalid_argument(
      "SearchRelocalization: suspect_inlier_ratio must be in [0, 1], poor_scan_num and radius "
      "and yaw_range positive, search_interval, min_score_gain and half_height not negative and "
      "estimate_weight in [0, 1)");
  }
}

SearchRelocalization::SearchRelocalization(const Params & params) : params_(params)
{
  validate(params_);
}

bool SearchRelocalization::addScan(std::optional<double> inlier_ratio, const Time & stamp)
{
  if (!inlier_ratio) {
    return false;
  }
  poor_scan_num_ = *inlier_ratio < params_.suspect_inlier_ratio ? poor_scan_num_ + 1 : 0;
  if (
    poor_scan_num_ < params_.poor_scan_num ||
    (last_search_ && !(stamp < *last_search_) && stamp - *last_search_ < params_.search_interval)) {
    return false;
  }
  poor_scan_num_ = 0;
  last_search_ = stamp;
  return true;
}

SearchRegion SearchRelocalization::region(const Pose & estimate) const
{
  SearchRegion region =
    SearchRegion::around(estimate.position, params_.radius, params_.half_height);
  if (params_.yaw_range < M_PI) {
    const Eigen::Matrix3d rotation = estimate.orientation.toRotationMatrix();
    const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
    region.min_yaw = yaw - params_.yaw_range;
    region.max_yaw = yaw + params_.yaw_range;
  }
  return region;
}

std::vector<MixturePoseSampler::Component> SearchRelocalization::restartComponents(
  const std::vector<PoseCandidate> & candidates, const Pose & searched_estimate,
  const PoseWithCovariance & estimate) const
{
  if (candidates.empty()) {
    throw std::invalid_argument("SearchRelocalization: no candidates to restart from");
  }
  std::vector<MixturePoseSampler::Component> components;
  // the motion since the search, in the frame of the estimate then
  Pose motion;
  const Eigen::Quaterniond inverse = searched_estimate.orientation.conjugate();
  motion.position = inverse * (estimate.pose.position - searched_estimate.position);
  motion.orientation = inverse * estimate.pose.orientation;
  const Matrix6d covariance = params_.candidate_stddev.cwiseAbs2().asDiagonal();
  const double candidate_weight =
    (1.0 - params_.estimate_weight) / static_cast<double>(candidates.size());
  for (const PoseCandidate & candidate : candidates) {
    components.push_back({compose(candidate.pose, motion), covariance, candidate_weight});
  }
  if (params_.estimate_weight > 0.0) {
    components.push_back({estimate.pose, estimate.covariance, params_.estimate_weight});
  }
  return components;
}

}  // namespace amcl_3d

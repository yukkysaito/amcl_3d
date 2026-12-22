#include "amcl_3d_mapping/submap_alignment.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "amcl_3d_core/global_search/gravity_attitude.hpp"
#include "amcl_3d_core/math.hpp"
#include "amcl_3d_core/scan_filter.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace
{
constexpr double kRotationLength = 10.0;  // [m] per rad, to compare corrections
/// A searched pose replaces the alignment's if it scores this much more (the scores are fractions
/// of the points: ties are not better).
constexpr double kScoreMargin = 0.02;
/// An alignment within this of a verified pose is not searched again [m] (1 rad: 10 m).
constexpr double kVerifiedTolerance = 0.5;

double correction(const Pose & pose, const Pose & start)
{
  const Vector6d d = localDifference(pose, start);
  return std::max(d.head<3>().norm(), kRotationLength * d.tail<3>().norm());
}

PointCloud toCloud(const std::vector<Eigen::Vector3f> & points, const Eigen::Quaterniond & rotation)
{
  PointCloud cloud;
  cloud.reserve(points.size());
  for (const auto & p : points) {
    const Eigen::Vector3d q = rotation * p.cast<double>();
    cloud.push_back(pcl::PointXYZ(
      static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z())));
  }
  return cloud;
}

std::vector<Eigen::Vector3d> toDouble(const SharedPoints & points, const char * what)
{
  if (!points) {
    throw std::invalid_argument(std::string(what) + ": null points");
  }
  std::vector<Eigen::Vector3d> result;
  result.reserve(points->size());
  for (const auto & p : *points) {
    result.push_back(p.cast<double>());
  }
  return result;
}
}  // namespace

AlignmentSource::AlignmentSource(SharedPoints source_points, double voxel_size)
: points(std::move(source_points))
{
  ScanFilter::Params filter;
  filter.voxel_size = voxel_size;
  for (const auto & p : ScanFilter(filter).downsample(toDouble(points, "AlignmentSource"))) {
    centroids.push_back(p.cast<float>());
  }
}

AlignmentTarget::AlignmentTarget(SharedPoints target_points, const VoxelMomentsMap::Params & params)
: points(std::move(target_points)), distributions(params)
{
  distributions.add(toDouble(points, "AlignmentTarget"));
}

Matrix6d floorCovariance(const Matrix6d & information, const Vector6d & sigma)
{
  // in the coordinates x' = x / sigma: H' = S H S, covariance S^-1 (H'^-1 + I) S^-1
  const Matrix6d scale = sigma.asDiagonal();
  const Matrix6d scaled = scale * information * scale;
  Eigen::SelfAdjointEigenSolver<Matrix6d> eigen(0.5 * (scaled + scaled.transpose()));
  const Vector6d values = eigen.eigenvalues().cwiseMax(0.0);
  const Vector6d floored = values.array() / (1.0 + values.array());
  const Matrix6d inverse_scale = sigma.cwiseInverse().asDiagonal();
  return inverse_scale * eigen.eigenvectors() * floored.asDiagonal() *
         eigen.eigenvectors().transpose() * inverse_scale;
}

SubmapAligner::SubmapAligner(const Params & params)
: params_(params), registration_(params.registration)
{
  if (
    !(params.search_radius > 0.0) || !(params.search_half_height >= 0.0) ||
    !(params.min_inlier_ratio >= 0.0) || !(params.max_correction > 0.0) ||
    !(params.translation_sigma > 0.0) || !(params.rotation_sigma > 0.0)) {
    throw std::invalid_argument("SubmapAligner: invalid parameters");
  }
}

SubmapAligner::Result SubmapAligner::align(
  const AlignmentTarget & target, const Eigen::Quaterniond & level, const AlignmentSource & source,
  const Pose & estimate, const Pose * verified)
{
  Result result;
  if (target.points->empty() || source.centroids.empty()) {
    return result;
  }
  Vector6d floor;
  floor << Eigen::Vector3d::Constant(params_.translation_sigma),
    Eigen::Vector3d::Constant(params_.rotation_sigma);
  registration_.setTarget(target.distributions, estimate.position);
  auto aligned = [&](const ScanRegistration::Result & r, const Pose & start) {
    return r.inlier_ratio >= params_.min_inlier_ratio &&
           correction(r.pose, start) <= params_.max_correction;
  };
  auto finish = [&](const ScanRegistration::Result & r, double score) {
    result.pose = r.pose;
    result.information = floorCovariance(r.information, floor);
    result.inlier_ratio = r.inlier_ratio;
    result.score = score;
    return result;
  };
  auto alignment = registration_.align(source.centroids, estimate);
  bool found = aligned(alignment, estimate);
  if (found && verified != nullptr && correction(alignment.pose, *verified) <= kVerifiedTolerance) {
    result.accepted = true;
    return finish(alignment, 0.0);
  }

  // the search in the levelled frame of the target
  const Pose level_pose{Eigen::Vector3d::Zero(), level};
  const BranchAndBoundSearch search(
    std::make_shared<const MultiResolutionVoxelMap>(
      toCloud(*target.points, level), params_.search_map),
    params_.search);
  const PointCloud scan = toCloud(*source.points, Eigen::Quaterniond::Identity());
  double score = 0.0;
  double bar = params_.search.min_score;
  if (found) {
    score = search.score(scan, compose(level_pose, alignment.pose));
    bar = std::max(bar, score + kScoreMargin);
  }
  const Pose start = compose(level_pose, found ? alignment.pose : estimate);
  const auto better = search.search(
    scan, attitudeOf(start.orientation),
    SearchRegion::around(start.position, params_.search_radius, params_.search_half_height), bar);
  if (!better.candidates.empty()) {
    const Pose candidate = compose(inverse(level_pose), better.candidates.front().pose);
    const auto refined = registration_.align(source.centroids, candidate);
    if (aligned(refined, candidate)) {
      alignment = refined;
      score = better.candidates.front().score;
      found = true;
      result.searched = true;
    }
  }
  result.accepted = found && score >= params_.search.min_score;
  return finish(alignment, score);
}

}  // namespace mapping
}  // namespace amcl_3d

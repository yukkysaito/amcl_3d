#include "amcl_3d_core/mapping/loop_closure.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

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
/// A loop aligned within this of where it was verified is not searched again [m] (1 rad: 10 m).
constexpr double kVerifiedTolerance = 0.5;

double correction(const Pose & pose, const Pose & start)
{
  const Vector6d d = localDifference(pose, start);
  return std::max(d.head<3>().norm(), kRotationLength * d.tail<3>().norm());
}
}  // namespace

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

/// A submap as the detector uses it: its points (submap frame), the aligned points and the
/// alignment's target.
struct LoopDetector::Submap
{
  std::vector<Eigen::Vector3d> points;
  std::vector<Eigen::Vector3f> source;
  std::unique_ptr<VoxelMomentsMap> target;
};

LoopDetector::LoopDetector(
  const std::string & directory, const std::vector<SubmapInfo> & submaps, const Params & params)
: directory_(directory), submaps_(submaps), params_(params), registration_(params.registration)
{
  if (
    !(params.candidate_distance > 0.0) || !(params.min_path_gap >= 0.0) ||
    !(params.search_radius > 0.0) || !(params.search_half_height >= 0.0) ||
    !(params.source_voxel_size > 0.0) || !(params.min_inlier_ratio >= 0.0) ||
    !(params.max_correction > 0.0) || !(params.registration_translation_sigma > 0.0) ||
    !(params.registration_rotation_sigma > 0.0)) {
    throw std::invalid_argument("LoopDetector: invalid parameters");
  }
}

LoopDetector::~LoopDetector() = default;

const LoopDetector::Submap & LoopDetector::submap(size_t index)
{
  auto & entry = cache_[index];
  if (!entry) {
    entry = std::make_unique<Submap>();
    for (const auto & p : readSubmapPoints(directory_, submaps_[index].id)) {
      entry->points.push_back(p.cast<double>());
    }
    ScanFilter::Params filter;
    filter.voxel_size = params_.source_voxel_size;
    for (const auto & p : ScanFilter(filter).downsample(entry->points)) {
      entry->source.push_back(p.cast<float>());
    }
    entry->target = std::make_unique<VoxelMomentsMap>(params_.target_map);
    entry->target->add(entry->points);
  }
  return *entry;
}

std::vector<Loop> LoopDetector::detect(const std::vector<Pose> & poses, Statistics * statistics)
{
  const auto start = std::chrono::steady_clock::now();
  if (poses.size() != submaps_.size()) {
    throw std::invalid_argument("LoopDetector::detect: a pose per submap expected");
  }
  Statistics stats;
  // distance along the path, between the origins
  std::vector<double> path(poses.size(), 0.0);
  for (size_t i = 1; i < poses.size(); ++i) {
    path[i] = path[i - 1] + (poses[i].position - poses[i - 1].position).norm();
  }
  Vector6d floor;
  floor << Eigen::Vector3d::Constant(params_.registration_translation_sigma),
    Eigen::Vector3d::Constant(params_.registration_rotation_sigma);

  std::vector<Loop> loops;
  for (size_t to = 0; to < poses.size(); ++to) {
    size_t from = to;
    double nearest = params_.candidate_distance;
    for (size_t i = 0; i < to && path[to] - path[i] >= params_.min_path_gap; ++i) {
      const double d = (poses[i].position - poses[to].position).head<2>().norm();
      if (d < nearest) {
        nearest = d;
        from = i;
      }
    }
    if (from == to) {
      continue;
    }
    const Submap & target = submap(from);
    const Submap & source = submap(to);
    if (target.points.empty() || source.source.empty()) {
      continue;
    }
    ++stats.candidates;
    registration_.setTarget(*target.target, Eigen::Vector3d::Zero());
    auto aligned = [&](const ScanRegistration::Result & result, const Pose & start) {
      return result.inlier_ratio >= params_.min_inlier_ratio &&
             correction(result.pose, start) <= params_.max_correction;
    };
    Loop loop;
    loop.from = from;
    loop.to = to;
    const Pose estimate = compose(inverse(poses[from]), poses[to]);
    auto result = registration_.align(source.source, estimate);
    bool found = aligned(result, estimate);
    // a loop verified before, still where it was: no need to search again
    const auto verified = verified_.find({from, to});
    if (
      found && verified != verified_.end() &&
      correction(result.pose, verified->second.relative) <= kVerifiedTolerance) {
      loop = verified->second;
      loop.relative = result.pose;
      loop.inlier_ratio = result.inlier_ratio;
      loop.information = floorCovariance(result.information, floor);
      loops.push_back(loop);
      ++stats.accepted;
      continue;
    }

    // The global search, in the frame of `from` levelled (rotated by its roll and pitch: the
    // search wants a gravity-aligned map), the roll and pitch of `to` from the poses. The
    // alignment converges to the wrong place too when its start is too far off, and its inlier
    // ratio does not tell (the ground fits anywhere): the search looks for a pose that fits
    // better than the alignment's.
    const Eigen::Quaterniond levelled = attitudeOf(poses[from].orientation);
    const Pose level{Eigen::Vector3d::Zero(), levelled};
    PointCloud map;
    for (const auto & p : target.points) {
      const Eigen::Vector3d q = levelled * p;
      map.push_back(pcl::PointXYZ(
        static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z())));
    }
    PointCloud scan;
    for (const auto & p : source.points) {
      scan.push_back(pcl::PointXYZ(
        static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())));
    }
    const BranchAndBoundSearch search(
      std::make_shared<const MultiResolutionVoxelMap>(map, params_.search_map), params_.search);
    double bar = params_.search.min_score;
    if (found) {
      loop.score = search.score(scan, compose(level, result.pose));
      bar = std::max(bar, loop.score + kScoreMargin);
    }
    const Pose start = compose(level, found ? result.pose : estimate);
    const auto better = search.search(
      scan, attitudeOf(start.orientation),
      SearchRegion::around(start.position, params_.search_radius, params_.search_half_height), bar);
    if (!better.candidates.empty()) {
      const Pose candidate = compose(inverse(level), better.candidates.front().pose);
      const auto refined = registration_.align(source.source, candidate);
      if (aligned(refined, candidate)) {
        result = refined;
        loop.score = better.candidates.front().score;
        found = true;
        ++stats.searched;
      }
    }
    if (!found || loop.score < params_.search.min_score) {
      continue;
    }
    loop.relative = result.pose;
    loop.inlier_ratio = result.inlier_ratio;
    loop.information = floorCovariance(result.information, floor);
    loops.push_back(loop);
    verified_[{from, to}] = loop;
    ++stats.accepted;
  }
  stats.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  if (statistics != nullptr) {
    *statistics = stats;
  }
  return loops;
}

}  // namespace mapping
}  // namespace amcl_3d

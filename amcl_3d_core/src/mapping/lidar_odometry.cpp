#include "amcl_3d_core/mapping/lidar_odometry.hpp"

#include <cmath>
#include <stdexcept>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace
{
ScanFilter::Params withVoxel(ScanFilter::Params params, double voxel_size)
{
  params.voxel_size = voxel_size;
  return params;
}
}  // namespace

LidarOdometry::LidarOdometry(const Params & params)
: params_(params),
  filter_(params.scan_filter),
  keyframe_filter_(withVoxel(params.scan_filter, params.local_map_point_voxel_size)),
  local_map_(params.local_map),
  registration_(params.registration)
{
  if (
    !(params.local_map_point_voxel_size >= 0.0) || !(params.keyframe_distance > 0.0) ||
    !(params.keyframe_angle > 0.0) || !(params.local_map_length > 0.0) ||
    !(params.translation_noise > 0.0) || !(params.translation_noise_ratio >= 0.0) ||
    !(params.rotation_noise > 0.0) || !(params.rotation_noise_ratio >= 0.0)) {
    throw std::invalid_argument("LidarOdometry: invalid parameters");
  }
}

void LidarOdometry::addKeyframe(const Pose & pose, const std::vector<Eigen::Vector3d> & body_points)
{
  Keyframe keyframe;
  keyframe.pose = pose;
  keyframe.path_position = path_position_;
  keyframe.points.reserve(body_points.size());
  for (const auto & p : body_points) {
    keyframe.points.push_back(pose.position + pose.orientation * p);
  }
  local_map_.add(keyframe.points);
  keyframes_.push_back(std::move(keyframe));
  while (keyframes_.size() > 1 &&
         keyframes_.front().path_position < path_position_ - params_.local_map_length) {
    local_map_.remove(keyframes_.front().points);
    keyframes_.pop_front();
  }
  registration_.setTarget(local_map_, pose.position);
}

LidarOdometry::Estimate LidarOdometry::process(const PointCloud & scan, const Pose & motion)
{
  Estimate estimate;
  if (!started_) {
    started_ = true;
    last_pose_ = initial_pose_;
    addKeyframe(initial_pose_, keyframe_filter_.apply(scan));
    estimate.pose = initial_pose_;
    estimate.keyframe = true;
    return estimate;
  }

  const std::vector<Eigen::Vector3d> points = filter_.apply(scan);
  std::vector<Eigen::Vector3f> source;
  source.reserve(points.size());
  for (const auto & p : points) {
    source.push_back(p.cast<float>());
  }
  estimate.point_num = source.size();

  ScanRegistration::Prior prior;
  prior.mean = compose(last_pose_, motion);
  const double distance = motion.position.norm();
  const double translation = params_.translation_noise + params_.translation_noise_ratio * distance;
  const double rotation = params_.rotation_noise + params_.rotation_noise_ratio * distance;
  Vector6d variance;
  variance << Eigen::Vector3d::Constant(translation * translation),
    Eigen::Vector3d::Constant(rotation * rotation);
  prior.information = variance.cwiseInverse().asDiagonal();

  if (source.empty() || !registration_.hasTarget()) {
    estimate.pose = prior.mean;
  } else {
    const ScanRegistration::Result result = registration_.align(source, prior.mean, &prior);
    estimate.pose = result.pose;
    estimate.information = result.information;
    estimate.inlier_ratio = result.inlier_ratio;
    estimate.iterations = result.iterations;
    estimate.correction = localDifference(result.pose, prior.mean);
  }
  path_position_ += (estimate.pose.position - last_pose_.position).norm();
  last_pose_ = estimate.pose;

  const Keyframe & last = keyframes_.back();
  const Vector6d since = localDifference(estimate.pose, last.pose);
  if (
    since.head<3>().norm() >= params_.keyframe_distance ||
    since.tail<3>().norm() >= params_.keyframe_angle) {
    addKeyframe(estimate.pose, keyframe_filter_.apply(scan));
    estimate.keyframe = true;
  }
  return estimate;
}

}  // namespace mapping
}  // namespace amcl_3d

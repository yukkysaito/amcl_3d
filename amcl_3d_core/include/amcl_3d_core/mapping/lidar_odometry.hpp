// The front end of the mapping: LiDAR odometry aided by the vehicle's odometry.
#pragma once

#include <Eigen/Core>
#include <deque>
#include <vector>

#include "amcl_3d_core/mapping/scan_registration.hpp"
#include "amcl_3d_core/mapping/voxel_moments_map.hpp"
#include "amcl_3d_core/scan_filter.hpp"
#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
namespace mapping
{
/// Estimates the pose of each scan: the motion since the previous scan (e.g. wheel speed and IMU)
/// predicts it, and the scan is aligned to a local map of the recent keyframes with the prediction
/// as a prior, so that the directions the scan does not constrain (a tunnel, an open field) follow
/// the odometry. A scan becomes a keyframe after the vehicle moved or turned enough; the local map
/// holds the keyframes within the last local_map_length of the path.
class LidarOdometry
{
public:
  struct Params
  {
    /// Points of a scan aligned: within the range limits, centroids of voxel_size voxels.
    ScanFilter::Params scan_filter = [] {
      ScanFilter::Params p;
      p.min_range = 2.0;
      p.max_range = 100.0;
      p.voxel_size = 0.5;
      return p;
    }();
    /// Points of a keyframe added to the local map: within the range limits of scan_filter,
    /// centroids of local_map_point_voxel_size voxels.
    double local_map_point_voxel_size = 0.25;  // [m]
    VoxelMomentsMap::Params local_map;
    ScanRegistration::Params registration;
    double keyframe_distance = 1.0;   // [m]
    double keyframe_angle = 0.1;      // [rad]
    double local_map_length = 100.0;  // [m] of the path
    /// Standard deviation of the predicted motion: noise + ratio * distance travelled, per axis
    /// (translation [m]; rotation [rad]).
    double translation_noise = 0.02;
    double translation_noise_ratio = 0.01;
    double rotation_noise = 0.002;
    double rotation_noise_ratio = 0.002;
  };

  struct Estimate
  {
    Pose pose;
    Matrix6d information = Matrix6d::Zero();  // of the scan alignment, see ScanRegistration
    double inlier_ratio = 0.0;
    int iterations = 0;
    /// The alignment's change to the predicted pose (localDifference(pose, prediction)).
    Vector6d correction = Vector6d::Zero();
    bool keyframe = false;
    size_t point_num = 0;  // points aligned
  };

  /// Throws std::invalid_argument for invalid parameters.
  explicit LidarOdometry(const Params & params);

  /// Processes the next scan (body frame). `motion`: the motion since the previous scan in the
  /// body frame of the previous scan (ignored for the first one). The first scan is at
  /// `initial_pose` and becomes the first keyframe.
  Estimate process(const PointCloud & scan, const Pose & motion);

  void setInitialPose(const Pose & pose) { initial_pose_ = pose; }
  const Params & params() const { return params_; }

private:
  struct Keyframe
  {
    Pose pose;
    double path_position;                 // [m]
    std::vector<Eigen::Vector3d> points;  // map frame, as added to the local map
  };

  void addKeyframe(const Pose & pose, const std::vector<Eigen::Vector3d> & body_points);

  Params params_;
  ScanFilter filter_;
  ScanFilter keyframe_filter_;
  VoxelMomentsMap local_map_;
  ScanRegistration registration_;
  std::deque<Keyframe> keyframes_;
  Pose initial_pose_;
  Pose last_pose_;
  bool started_ = false;
  double path_position_ = 0.0;  // [m] travelled
};

}  // namespace mapping
}  // namespace amcl_3d

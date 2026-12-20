// The mapping's back end: the submap poses optimized against the odometry and GNSS.
#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <vector>

#include "amcl_3d_core/mapping/pose_graph.hpp"
#include "amcl_3d_core/mapping/submap_store.hpp"
#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
namespace mapping
{
/// A GNSS position of the body origin, in the map frame.
struct GnssMeasurement
{
  int64_t stamp = 0;  // [ns]
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();
};

struct SubmapOptimizationParams
{
  /// The odometry between consecutive submaps: a deviation growing with the distance d between
  /// their origins, sigma + drift * d, per axis of the later submap's frame. The defaults are the
  /// drift the odometry showed over 20 m (docs/mapping.md): roll and pitch drift several times
  /// more than yaw (gravity is not observed), and yaw makes the horizontal error.
  double translation_sigma = 0.01;   // [m]
  double translation_drift = 0.006;  // [m/m]
  double rotation_sigma = 1e-4;      // [rad]
  double tilt_drift = 2.5e-4;        // [rad/m] roll and pitch
  double yaw_drift = 8e-5;           // [rad/m]
  /// The first submap held at its pose (the frame of the map), with these deviations. Without
  /// it, the GNSS positions define the frame.
  bool anchor = true;
  double anchor_translation_sigma = 0.01;  // [m]
  double anchor_rotation_sigma = 1e-4;     // [rad]
  /// GNSS: one measurement per interval (consecutive errors are correlated, multipath).
  double gnss_interval = 1.0;  // [s]
  /// A constant offset of the GNSS positions from the map frame (e.g. the geoid height between
  /// ellipsoidal and orthometric heights): its prior mean and deviation per axis; an axis of
  /// deviation 0 is fixed at the mean.
  Eigen::Vector3d gnss_bias_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d gnss_bias_sigma = Eigen::Vector3d::Zero();
  PoseGraph::Params graph;
};

struct SubmapOptimizationResult
{
  std::vector<Pose> poses;  // of the submaps, in their order
  Eigen::Vector3d gnss_bias = Eigen::Vector3d::Zero();
  size_t gnss_num = 0;      // GNSS measurements used
  size_t gnss_inliers = 0;  // of them, within the robust threshold at the optimum
  PoseGraph::Summary summary;
};

/// Optimizes the submap origins: consecutive submaps related by the odometry (their poses in
/// `submaps`), each GNSS measurement attached to the submap of the keyframe before it, at the
/// position interpolated between that keyframe and the next one. GNSS measurements outside the
/// keyframes' time span are not used. Throws std::invalid_argument for keyframes of an unknown
/// submap.
SubmapOptimizationResult optimizeSubmaps(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  const std::vector<GnssMeasurement> & gnss, const SubmapOptimizationParams & params);

/// The keyframes moved with their submaps from the origins of `submaps` to `poses` (in the order
/// of `submaps`).
std::vector<Keyframe> moveKeyframes(
  const std::vector<SubmapInfo> & submaps, const std::vector<Pose> & poses,
  const std::vector<Keyframe> & keyframes);

}  // namespace mapping
}  // namespace amcl_3d

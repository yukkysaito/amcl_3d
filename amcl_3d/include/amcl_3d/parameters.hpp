#pragma once

#include <rclcpp/node.hpp>
#include <string>

#include "amcl_3d_core/localizer.hpp"
#include "amcl_3d_core/point_cloud_likelihood/point_cloud_likelihood_factory.hpp"
#include "amcl_3d_core/pose_sampler/ground_pose_sampler.hpp"

namespace amcl_3d
{
/// Parameters of the ROS wrapper. Algorithm parameters live in LocalizerParams.
struct NodeParams
{
  std::string global_frame_id;
  std::string odom_frame_id;
  std::string base_frame_id;
  /// Map loaded at startup. Empty: wait for the map topic.
  std::string map_pcd_file;
  /// Future dating of the published map->odom transform [s].
  double transform_tolerance;
  /// How long to wait for a transform [s].
  double tf_timeout;
  /// Inputs stamped more than this ahead of the node clock are dropped [s].
  double max_stamp_lead;
  /// A scan older than the newest one by more than this means that time jumped back (e.g. a
  /// looping rosbag): the filter restarts at its estimate [s].
  double time_jump_threshold;
  bool publish_tf;
  bool publish_particles;
  /// Used when the initial pose message has no covariance: x, y, z, roll, pitch, yaw.
  Vector6d default_initial_pose_stddev;
  /// Take the angular velocity from the IMU instead of the odometry.
  bool use_imu;

  /// Scan likelihood and the map representation it is built on.
  PointCloudLikelihoodParams point_cloud_likelihood;

  struct GlobalLocalization
  {
    size_t particle_num;
    GroundPoseSampler::Params sampler;
  } global_localization;

  /// Absolute pose of the base frame (e.g. GNSS, motion capture, another localizer) on
  /// ~/input/pose. Its sensor reset is LocalizerParams::pose_sensor.
  struct PoseInput
  {
    bool enabled;
    /// Components used, in the global frame: x, y, z, roll, pitch, yaw.
    PoseComponents components;
    /// Multiplies the message covariance.
    double covariance_scale;
  } pose_input;
};

struct Amcl3dParams
{
  LocalizerParams localizer;
  NodeParams node;
};

/// Declares all parameters on `node` and returns their values. Throws std::invalid_argument for
/// invalid values.
Amcl3dParams declareParams(rclcpp::Node & node);

}  // namespace amcl_3d

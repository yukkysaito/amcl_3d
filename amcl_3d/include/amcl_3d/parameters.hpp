#pragma once

#include <rclcpp/node.hpp>
#include <string>
#include <vector>

#include "amcl_3d/diagnostics.hpp"
#include "amcl_3d_core/global_search/branch_and_bound_search.hpp"
#include "amcl_3d_core/global_search/multi_resolution_voxel_map.hpp"
#include "amcl_3d_core/global_search/search_relocalization.hpp"
#include "amcl_3d_core/localizer.hpp"
#include "amcl_3d_core/point_cloud_likelihood/point_cloud_likelihood_factory.hpp"
#include "amcl_3d_core/pose_sampler/ground_pose_sampler.hpp"

namespace amcl_3d
{
/// A global search (BranchAndBoundSearch) and the particles started from its candidates.
struct GlobalSearchParams
{
  MultiResolutionVoxelMap::Params map;
  BranchAndBoundSearch::Params search;
  size_t particle_num;
  /// Particles around each candidate: x, y, z [m], roll, pitch, yaw [rad].
  Vector6d candidate_stddev;
};

/// Parameters of the ROS wrapper. Algorithm parameters live in LocalizerParams.
struct NodeParams
{
  std::string global_frame_id;
  std::string odom_frame_id;
  std::string base_frame_id;
  /// Map loaded at startup. Empty: wait for the map topic.
  std::string map_pcd_file;
  /// A map split into PCD tiles, loaded around the estimate (MapTiles); `directory` empty: off.
  struct MapTiles
  {
    std::string directory;
    std::string metadata;    // tile bounds file, empty: read from the tiles at startup
    double load_radius;      // [m] tiles within this of the estimate are loaded
    double update_distance;  // [m] reloaded once the estimate is this far from the last center
  } map_tiles;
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
  /// Publish the pose and map->odom at each twist (odometry or IMU), the estimate extrapolated
  /// with the twists since the newest measurement, instead of at each measurement.
  bool publish_on_twist;
  bool publish_particles;
  /// Used when the initial pose message has no covariance: x, y, z, roll, pitch, yaw.
  Vector6d default_initial_pose_stddev;
  /// Where the twist of the prediction comes from. `estimate`: the localizer's own estimates
  /// (VelocityEstimator, a constant velocity model), for a platform without odometry or a gyro.
  struct VelocitySource
  {
    enum class Linear
    {
      kOdometry,
      kEstimate
    } linear;
    enum class Angular
    {
      kOdometry,
      kImu,
      kEstimate
    } angular;
    double window;  // [s] of the estimates the velocity is taken over
    bool usesOdometry() const
    {
      return linear == Linear::kOdometry || angular == Angular::kOdometry;
    }
    bool usesEstimate() const
    {
      return linear == Linear::kEstimate || angular == Angular::kEstimate;
    }
  } velocity_source;
  /// LiDAR scans (sensor_msgs/PointCloud2), each a sensor of its own fused at its own stamps with
  /// LocalizerParams::point_cloud_sensor's settings; the first is that sensor.
  std::vector<std::string> point_cloud_topics;
  /// Motion compensation of the scans from a per-point time field (Localizer::
  /// updateWithPointCloud()). Drivers differ: e.g. nebula "time_stamp" (uint32 ns after the
  /// header stamp), Ouster "t" (uint32 ns after it), Velodyne "time" (float32 s after it), some
  /// "timestamp" (float64 s, absolute).
  struct ScanDeskew
  {
    std::string time_field;  // empty: disabled
    double time_scale;       // seconds per unit of the field
    bool time_absolute;      // the field holds absolute times, not times after the header stamp
  } scan_deskew;

  /// Scan likelihood and the map representation it is built on.
  PointCloudLikelihoodParams point_cloud_likelihood;

  /// ~/global_localization: `kSearch` finds the newest scan in the map (BranchAndBoundSearch)
  /// and starts a particle cluster around each candidate; `kUniform` spreads `particle_num`
  /// particles over the ground of the map (GroundPoseSampler).
  struct GlobalLocalization
  {
    enum class Method
    {
      kSearch,
      kUniform
    } method;
    size_t particle_num;
    GroundPoseSampler::Params sampler;
    GlobalSearchParams search;
  } global_localization;

  /// Recovery from localization failure (SearchRelocalization): a scan that fits poorly is
  /// searched around the estimate with the search of global_localization.search, and a clearly
  /// better candidate restarts the particles. Builds that search with the map in any
  /// global_localization.method.
  struct Relocalization
  {
    bool enabled;
    SearchRelocalization::Params params;
  } relocalization;

  /// Absolute poses of the base frame (e.g. GNSS position, GNSS heading, motion capture, another
  /// localizer), each fused as a sensor of its own (Localizer::updateWithPose()).
  struct PoseInput
  {
    std::string name;
    /// geometry_msgs/PoseWithCovarianceStamped. Several inputs may share it, e.g. the position
    /// and the heading of one GNSS with their own outlier handling.
    std::string topic;
    /// Components used (in the global frame) and outlier floor.
    PoseObservationParams observation;
    /// Multiplies the message covariance.
    double covariance_scale;
    /// Per component (x, y, z, roll, pitch, yaw): > 0 replaces the std dev of the message, scaled
    /// or not, and drops its correlations (for drivers that report placeholders); 0 keeps it.
    Vector6d stddev_override;
    /// Name and sensor resetting; never drives recovery.
    SensorParams sensor;
  };
  std::vector<PoseInput> pose_inputs;

  /// Health on /diagnostics every `diagnostics_period` [s] (0: disabled).
  double diagnostics_period;
  LocalizationDiagnostics::Params diagnostics;
};

struct Amcl3dParams
{
  LocalizerParams localizer;
  NodeParams node;
};

/// Declares all parameters on `node` and returns their values. Throws std::invalid_argument for
/// invalid values.
Amcl3dParams declareParams(rclcpp::Node & node);

// Parts of declareParams(), for other ROS wrappers of the localizer (same names and defaults).
// All throw std::invalid_argument for invalid values.

/// The parameter `name`, read once at startup (read only).
template <typename T>
T declare(
  rclcpp::Node & node, const std::string & name, const T & default_value,
  const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  descriptor.read_only = true;
  return node.declare_parameter<T>(name, default_value, descriptor);
}
/// A non-negative integer parameter.
size_t declareCount(
  rclcpp::Node & node, const std::string & name, size_t default_value,
  const std::string & description);
/// x, y, z, roll, pitch, yaw.
Vector6d declareVector6(
  rclcpp::Node & node, const std::string & name, const Vector6d & default_value,
  const std::string & description);
/// `thread_num`: CPU threads of every parallel step of the filter.
size_t declareThreadNum(rclcpp::Node & node);
/// The algorithm parameters (everything but point_cloud_likelihood.*).
LocalizerParams declareLocalizerParams(rclcpp::Node & node, size_t thread_num);
/// `point_cloud_likelihood.*`.
PointCloudLikelihoodParams declarePointCloudLikelihoodParams(
  rclcpp::Node & node, size_t thread_num);
/// `<prefix>.*` of a global search.
GlobalSearchParams declareGlobalSearchParams(
  rclcpp::Node & node, const std::string & prefix, size_t thread_num);
/// `<prefix>.*` of SearchRelocalization; the candidates spread by `candidate_stddev`.
NodeParams::Relocalization declareRelocalizationParams(
  rclcpp::Node & node, const std::string & prefix, const Vector6d & candidate_stddev);
/// `diagnostics.*` but the period.
LocalizationDiagnostics::Params declareDiagnosticsParams(rclcpp::Node & node);

}  // namespace amcl_3d

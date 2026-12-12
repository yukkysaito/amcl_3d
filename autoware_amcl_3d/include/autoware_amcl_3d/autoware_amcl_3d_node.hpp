#pragma once

#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <Eigen/Geometry>
#include <autoware_internal_localization_msgs/srv/pose_with_covariance_stamped.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <future>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <string>

#include "amcl_3d/background_relocalization.hpp"
#include "amcl_3d/diagnostics.hpp"
#include "amcl_3d/global_search_task.hpp"
#include "amcl_3d/parameters.hpp"
#include "amcl_3d_core/global_search/gravity_attitude.hpp"
#include "amcl_3d_core/localizer.hpp"
#include "amcl_3d_core/point_cloud_likelihood/point_cloud_likelihood_factory.hpp"
#include "autoware_amcl_3d/differential_map.hpp"
#include "autoware_amcl_3d/kinematic_filters.hpp"

namespace autoware_amcl_3d
{
/// Parameters of the Autoware wrapper; the algorithm takes amcl_3d's (same names).
struct NodeParams
{
  std::string map_frame_id;
  std::string base_frame_id;
  /// Rate of the outputs: the newest estimate moved on to the current time with the twists [Hz].
  double output_rate;
  double tf_timeout;  // [s]
  /// Used when an initial pose has no covariance: x, y, z [m], roll, pitch, yaw [rad].
  amcl_3d::Vector6d default_initial_pose_stddev;
  /// Map cells within `radius` of the estimate are loaded, again once it moved `update_distance`.
  struct Map
  {
    double radius;           // [m]
    double update_distance;  // [m]
  } map;
  /// ndt_align_srv: the next scan is searched in the map around the guess (e.g. GNSS, unknown
  /// yaw; BranchAndBoundSearch), within `search_sigmas` of its horizontal std dev but at least
  /// `search_min_radius`, plus the distance driven since the guess (the map loads first; the yaw,
  /// hence the direction, is unknown), `search_half_height` vertically. The particles start as a
  /// mixture: `search.particle_num` around the candidates and `particle_num` from the guess (its
  /// spread grown by the distance driven), which stays a prior of its own so that wrong
  /// candidates cannot take every particle away from it. Then the scans are fused until all
  /// particles gather (not only the best cluster), after at least `min_scan_num` and at most
  /// `timeout`.
  struct Align
  {
    amcl_3d::GlobalSearchParams search;
    double search_min_radius;  // [m]
    double search_sigmas;
    double search_half_height;  // [m]
    size_t particle_num;
    size_t min_scan_num;
    double max_position_stddev;  // [m] horizontal, of all particles
    double max_yaw_stddev;       // [rad] of all particles
    double timeout;              // [s]
  } align;
  /// Recovery from localization failure (amcl_3d's relocalization.*), with the search of
  /// align.search.
  amcl_3d::NodeParams::Relocalization relocalization;
  /// stop_filter: zero twist in kinematic_state below these.
  double stop_vx_threshold;  // [m/s]
  double stop_wz_threshold;  // [rad/s]
  /// twist2accel
  double accel_lowpass_gain;
  bool publish_particles;
  double diagnostics_period;  // [s]
  amcl_3d::LocalizationDiagnostics::Params diagnostics;
  /// Names of the statuses that Autoware's diagnostic graph reads for the pose estimator and the
  /// fusion filter.
  std::string scan_matching_diagnostic_name;
  std::string fusion_diagnostic_name;
  /// fusion status: WARN when no velocity or IMU arrived for this long [s].
  double max_twist_age;
};

/// amcl_3d as Autoware's localization: in place of the point cloud preprocessing,
/// ndt_scan_matcher, gyro_odometer, ekf_localizer, stop_filter and twist2accel, with their
/// interfaces. Autoware's pose_initializer drives the initialization.
///
/// Subscriptions:
///   input/pointcloud  (sensor_msgs/PointCloud2)  deskewed scans, e.g. the concatenated one
///   input/twist       (geometry_msgs/TwistWithCovarianceStamped)  vehicle velocity (linear)
///   input/imu         (sensor_msgs/Imu)          angular velocity
///   input/initialpose (geometry_msgs/PoseWithCovarianceStamped)  /initialpose3d
/// Publications (Autoware's names in the launch file), at output_rate unless noted:
///   output/kinematic_state       (nav_msgs/Odometry)  twist zeroed at standstill
///   output/acceleration          (geometry_msgs/AccelWithCovarianceStamped)
///   output/pose                  (geometry_msgs/PoseStamped)
///   output/pose_with_covariance  (geometry_msgs/PoseWithCovarianceStamped)
///   output/twist_with_covariance (geometry_msgs/TwistWithCovarianceStamped)  not stop filtered
///   tf                           map -> base_link
///   debug/scan_pose_with_covariance (geometry_msgs/PoseWithCovarianceStamped) per scan
///   debug/particles              (geometry_msgs/PoseArray) per scan
///   /diagnostics                 scan_matching_diagnostic_name and fusion_diagnostic_name
/// Services:
///   ndt_align_srv     (autoware_internal_localization_msgs/PoseWithCovarianceStamped)
///   ekf_trigger_node, ndt_trigger_node (std_srvs/SetBool) one activation for both
/// Client:
///   pcd_loader_service (autoware_map_msgs/GetDifferentialPointCloudMap)
///
/// Deactivated (the default, until pose_initializer activates it), the node publishes nothing and
/// uses scans only for an alignment. All callbacks share one mutually exclusive callback group.
class AutowareAmcl3dNode : public rclcpp::Node
{
public:
  explicit AutowareAmcl3dNode(const rclcpp::NodeOptions & options);

private:
  using AlignService = autoware_internal_localization_msgs::srv::PoseWithCovarianceStamped;

  void onPointCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);
  void onTwist(const geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr & msg);
  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg);
  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg);
  void onAlign(
    const std::shared_ptr<rmw_request_id_t> & header,
    const std::shared_ptr<AlignService::Request> & request);
  void onTrigger(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response);

  /// After (re)initialization: forgets the scan history and loads the map around the new pose.
  void onInitialized();
  /// Answers the pending alignment once its particles gathered or it timed out.
  void updateAlignment();
  /// Searches `scan` around the guess once the map there is loaded.
  void startSearch(
    const std::shared_ptr<const amcl_3d::PointCloud> & scan, const amcl_3d::Time & stamp);
  /// Starts the particles around the candidates of a finished search.
  void pollSearch();
  /// Restarts the particles at the better candidates of a finished relocalization search.
  void pollRelocalization();
  void finishAlignment(bool converged);
  /// Where the map is loaded: the guess of an alignment that is searching, else the estimate.
  std::optional<Eigen::Vector2d> mapCenter() const;

  /// Requests the map cells around the estimate once it moved update_distance, and swaps in a
  /// finished build of the likelihood (built in the background; the previous map stays in use).
  void updateMap();
  void onMapResponse(rclcpp::Client<DifferentialMap::Service>::SharedFuture future);

  void publishOutputs();
  void publishScanEstimate();
  void publishDiagnostics();

  /// Transform mapping points from `source_frame` to `target_frame` at `stamp` (zero: latest).
  std::optional<Eigen::Isometry3d> lookupTransform(
    const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & stamp);

  // declaration order matters: the parameters are declared before the localizer is built
  size_t thread_num_;
  NodeParams params_;
  amcl_3d::PointCloudLikelihoodParams likelihood_params_;
  std::unique_ptr<amcl_3d::Localizer> localizer_;
  amcl_3d::LocalizationDiagnostics diagnostics_;
  AccelerationEstimator acceleration_estimator_;

  bool activated_ = false;
  struct Alignment
  {
    enum class Stage
    {
      kSearching,   // waiting for the map and a scan, then for the search
      kConverging,  // fusing scans until the particles gather
    } stage = Stage::kSearching;
    amcl_3d::PoseWithCovariance guess;
    amcl_3d::Time guess_stamp;
    std::shared_ptr<rmw_request_id_t> header;
    rclcpp::Time deadline;
    size_t scan_num = 0;
    double driven = 0.0;  // [m] from the guess to the searched scan
  };
  std::optional<Alignment> alignment_;
  /// The answer of the last alignment: pose_initializer resets to it (/initialpose3d) with a
  /// covariance of its own, which would spread the gathered particles again.
  std::optional<geometry_msgs::msg::Pose> aligned_pose_;

  DifferentialMap map_;
  std::shared_ptr<const amcl_3d::BranchAndBoundSearch> search_;  // of the map in use
  amcl_3d::GlobalSearchTask search_task_;
  std::optional<amcl_3d::BackgroundRelocalization> relocalization_;  // if enabled
  amcl_3d::GravityAttitude gravity_;
  bool has_map_ = false;
  bool map_request_pending_ = false;
  std::optional<Eigen::Vector2d> map_center_;  // of the last request
  /// The cells of a response applied to a copy of map_ and their likelihood, both built in the
  /// background (converting and merging the cells takes long too); map_ is replaced on success.
  struct MapBuild
  {
    DifferentialMap map;
    std::shared_ptr<const amcl_3d::PointCloudLikelihood> likelihood;  // null without cells
    std::shared_ptr<const amcl_3d::BranchAndBoundSearch> search;      // null without cells
  };
  std::future<MapBuild> map_build_;

  /// Newest inputs of the twist, in the base frame.
  std::optional<geometry_msgs::msg::TwistWithCovarianceStamped> vehicle_twist_;
  std::optional<Eigen::Vector3d> angular_velocity_;  // [rad/s] raw, bias not removed
  Eigen::Matrix3d angular_velocity_covariance_ = Eigen::Matrix3d::Zero();
  std::optional<Eigen::Quaterniond> base_from_imu_;  // static, looked up once
  std::optional<rclcpp::Time> last_imu_time_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr kinematic_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::AccelWithCovarianceStamped>::SharedPtr acceleration_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    pose_with_covariance_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr
    twist_with_covariance_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr scan_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::Service<AlignService>::SharedPtr align_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr ekf_trigger_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr ndt_trigger_srv_;
  rclcpp::Client<DifferentialMap::Service>::SharedPtr map_client_;
  rclcpp::TimerBase::SharedPtr output_timer_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace autoware_amcl_3d

#pragma once

#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <Eigen/Geometry>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <future>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>

#include "amcl_3d/background_relocalization.hpp"
#include "amcl_3d/global_search_task.hpp"
#include "amcl_3d/map_tiles.hpp"
#include "amcl_3d/parameters.hpp"
#include "amcl_3d_core/global_search/gravity_attitude.hpp"
#include "amcl_3d_core/localizer.hpp"
#include "amcl_3d_core/pose_sampler/ground_pose_sampler.hpp"
#include "amcl_3d_core/velocity_estimator.hpp"

namespace amcl_3d
{
/// ROS 2 interface of the 3D Monte Carlo localization.
///
/// Subscriptions:
///   ~/input/map         (sensor_msgs/PointCloud2, transient local) map points, unless
///                       map_pcd_file or map_tiles.directory is set
///   ~/input/initialpose (geometry_msgs/PoseWithCovarianceStamped)  (re)initializes the particles
///   ~/input/odom        (nav_msgs/Odometry)    twist used for prediction (see velocity_source)
///   ~/input/imu         (sensor_msgs/Imu)      angular velocity, if velocity_source.angular: imu
///   point_cloud_topics  (sensor_msgs/PointCloud2)                  LiDAR scans used for correction,
///                       ~/input/points by default, one sensor per topic
///   pose_inputs.<name>.topic (geometry_msgs/PoseWithCovarianceStamped) absolute poses of the
///                       base frame used for correction (e.g. GNSS), one sensor per pose input
/// Publications, estimate in the global frame:
///   ~/output/pose                 (geometry_msgs/PoseStamped)
///   ~/output/pose_with_covariance (geometry_msgs/PoseWithCovarianceStamped)
///   ~/debug/particles             (geometry_msgs/PoseArray)
///   tf                            global_frame -> odom_frame
///   /diagnostics                  (diagnostic_msgs/DiagnosticArray) health, see
///                                 LocalizationDiagnostics
/// Services:
///   ~/global_localization (std_srvs/Trigger)              global localization without a pose:
///                         global_localization.method `search` finds the newest scan in the map
///                         in the background (scans are not fused meanwhile), `uniform` spreads
///                         particles over it
///
/// All callbacks share the default mutually exclusive callback group, so the localizer is never
/// accessed concurrently.
class Amcl3dNode : public rclcpp::Node
{
public:
  explicit Amcl3dNode(const rclcpp::NodeOptions & options);

private:
  void onMap(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);
  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg);
  void onOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);
  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg);
  void onPointCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg, SensorId sensor);
  void onPose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg,
    const NodeParams::PoseInput & input, SensorId sensor);
  void onGlobalLocalization(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response);

  /// Everything derived from the map: the scan likelihood and the global localization sampler.
  struct MapBuild
  {
    std::shared_ptr<const PointCloudLikelihood> likelihood;
    std::unique_ptr<GroundPoseSampler> sampler;          // method uniform
    std::shared_ptr<const BranchAndBoundSearch> search;  // method search
    size_t point_num = 0;
  };
  /// On any thread. Throws std::exception for an unusable map.
  static MapBuild buildMap(const PointCloud::Ptr & map, const NodeParams & params);
  void setMap(MapBuild build);
  /// buildMap() and setMap(), logging an unusable map.
  void setMapPoints(const PointCloud::Ptr & map);
  /// map_tiles: swaps in a finished load, and starts loading the tiles around the estimate once
  /// it is update_distance from the center of the loaded ones (or the filter was initialized
  /// elsewhere). The previous map stays in use while the next one is built.
  void updateMapTiles();
  void addTwist(const Twist & twist, const builtin_interfaces::msg::Time & stamp);
  /// Whether `stamp` is more than max_stamp_lead ahead of the node clock (warns if so).
  bool isAhead(const rclcpp::Time & stamp);
  /// After a measurement: the pose (unless publish_on_twist) and the particles.
  void publishEstimate(const rclcpp::Time & stamp);
  /// After a measurement at the newest stamp: feeds the velocity estimator and, if neither the
  /// odometry nor the IMU drives the prediction, adds its twist.
  void onEstimated();
  /// After (re)initialization: forgets what referred to the previous particles (and, with
  /// map_tiles, loads the tiles around the new estimate).
  void onInitialized();
  /// Initializes the particles around the candidates of a finished global search.
  void pollGlobalSearch();
  /// Restarts the particles at the better candidates of a finished relocalization search.
  void pollRelocalization();
  void publishDiagnostics();
  void publishPose(const rclcpp::Time & stamp, const PoseWithCovariance & estimate);
  void publishMapToOdom(const rclcpp::Time & stamp, const Pose & base_in_map);

  /// Transform mapping points from `source_frame` to `target_frame` at `stamp` (zero: latest).
  std::optional<Eigen::Isometry3d> lookupTransform(
    const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & stamp);

  // declaration order matters: parameters are declared before the localizer is built
  Amcl3dParams params_;
  std::unique_ptr<Localizer> localizer_;
  std::unique_ptr<GroundPoseSampler> global_sampler_;
  std::shared_ptr<const BranchAndBoundSearch> global_search_;
  GlobalSearchTask global_search_task_;
  std::optional<BackgroundRelocalization> relocalization_;  // if enabled
  /// The newest scan in the base frame, for a global search.
  std::shared_ptr<const PointCloud> last_scan_;
  Time last_scan_stamp_;
  GravityAttitude gravity_;  // from the IMU, if subscribed
  std::unique_ptr<MapTiles> map_tiles_;
  std::optional<Eigen::Vector2d> map_center_;  // of the loaded tiles
  std::future<MapBuild> map_load_;             // being built, around map_load_center_
  Eigen::Vector2d map_load_center_ = Eigen::Vector2d::Zero();

  std::optional<Eigen::Vector3d> odom_linear_velocity_;  // latest, used with the IMU
  VelocityEstimator velocity_estimator_;
  std::optional<Eigen::Quaterniond> base_from_imu_;  // static, looked up once
  size_t reported_expansion_resets_ = 0;
  size_t reported_sensor_resets_ = 0;
  LocalizationDiagnostics diagnostics_;
  std::vector<SensorId> scan_sensors_;  // one per point cloud topic

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr>
    points_subs_;  // one per point cloud topic
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr>
    pose_subs_;  // one per pose input
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    pose_with_covariance_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr global_localization_srv_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr map_tiles_timer_;
  rclcpp::TimerBase::SharedPtr global_search_timer_;
};

}  // namespace amcl_3d

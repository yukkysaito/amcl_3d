// End-to-end tests of the Autoware interface with a synthetic map, served by a fake map loader,
// and synthetic scans, velocity and IMU.
#include <gtest/gtest.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "amcl_3d/conversions.hpp"
#include "autoware_amcl_3d/autoware_amcl_3d_node.hpp"

namespace autoware_amcl_3d
{
namespace
{
using namespace std::chrono_literals;
using AlignService = autoware_internal_localization_msgs::srv::PoseWithCovarianceStamped;
using PoseMsg = geometry_msgs::msg::PoseWithCovarianceStamped;

/// 8 m x 5 m room with a box and a pillar (no rotational symmetry).
amcl_3d::PointCloud::Ptr makeRoomMap()
{
  amcl_3d::PointCloud::Ptr map(new amcl_3d::PointCloud);
  auto add = [&map](double x, double y, double z) {
    map->push_back(
      pcl::PointXYZ(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)));
  };
  for (double z = 0.0; z <= 2.5; z += 0.1) {
    for (double x = 0.0; x <= 8.0; x += 0.1) {
      add(x, 0.0, z);
      add(x, 5.0, z);
    }
    for (double y = 0.0; y <= 5.0; y += 0.1) {
      add(0.0, y, z);
      add(8.0, y, z);
    }
    if (z <= 1.0) {
      for (double t = 0.0; t <= 1.0; t += 0.1) {
        add(5.0 + t, 3.5, z);
        add(5.0, 3.5 + t, z);
      }
    }
    for (double a = 0.0; a < 2.0 * M_PI; a += 0.3) {
      add(1.5 + 0.3 * std::cos(a), 1.0 + 0.3 * std::sin(a), z);
    }
  }
  for (double x = 0.0; x <= 8.0; x += 0.2) {
    for (double y = 0.0; y <= 5.0; y += 0.2) {
      add(x, y, 0.0);
    }
  }
  return map;
}

geometry_msgs::msg::TransformStamped makeTransform(
  const std::string & parent, const std::string & child,
  const Eigen::Isometry3d & parent_from_child)
{
  geometry_msgs::msg::TransformStamped transform = tf2::eigenToTransform(parent_from_child);
  transform.header.frame_id = parent;
  transform.child_frame_id = child;
  return transform;
}
}  // namespace

/// Runs the node with a peer node that plays Autoware around it: the map loader, the sensors
/// (a vehicle standing at `true_pose_`) and pose_initializer.
class AutowareAmcl3dNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    true_pose_.position = Eigen::Vector3d(3.0, 2.0, 0.0);
    true_pose_.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()));
    const Eigen::Isometry3d base_from_map = amcl_3d::toIsometry(true_pose_).inverse();
    pcl::transformPointCloud(*makeRoomMap(), scan_, base_from_map.matrix().cast<float>());

    rclcpp::NodeOptions options;
    options.parameter_overrides({
      // the synthetic map is grid aligned with 0.1 m spacing (see amcl_3d's node test)
      {"point_cloud_likelihood.likelihood_field.map.resolution", 0.1},
      {"random_seed", 1},
      {"initial_particle_num", 300},
      {"scan_filter.voxel_size", 0.2},
      {"align.particle_num", 3000},
      // a room: finer than the default 1 m
      {"align.search.resolution", 0.2},
      {"align.search.level_num", 5},
      {"motion_model.twist.linear_noise_bias", 0.02},
      {"motion_model.twist.angular_noise_bias", 0.005},
    });
    node_ = std::make_shared<AutowareAmcl3dNode>(options);
    io_ = rclcpp::Node::make_shared("autoware_amcl_3d_test_io");
    executor_.add_node(node_);
    executor_.add_node(io_);

    // the IMU is mounted upside down: its yaw rate is the opposite of the base's
    static_tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(io_);
    Eigen::Isometry3d base_from_imu = Eigen::Isometry3d::Identity();
    base_from_imu.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
    static_tf_->sendTransform(makeTransform("base_link", "imu_link", base_from_imu));
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(io_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, io_, false);

    map_srv_ = io_->create_service<DifferentialMap::Service>(
      "/pcd_loader_service", [this](
                               const DifferentialMap::Service::Request::SharedPtr request,
                               DifferentialMap::Service::Response::SharedPtr response) {
        ++map_request_count_;
        if (request->cached_ids.empty()) {
          response->new_pointcloud_with_ids.emplace_back();
          response->new_pointcloud_with_ids[0].cell_id = "room";
          pcl::toROSMsg(*makeRoomMap(), response->new_pointcloud_with_ids[0].pointcloud);
        }
      });
    align_client_ = io_->create_client<AlignService>("/ndt_align_srv");
    trigger_client_ = io_->create_client<std_srvs::srv::SetBool>("/ekf_trigger_node");
    initial_pose_pub_ = io_->create_publisher<PoseMsg>("/input/initialpose", 1);
    points_pub_ = io_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/input/pointcloud", rclcpp::SensorDataQoS());
    twist_pub_ =
      io_->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("/input/twist", 10);
    imu_pub_ = io_->create_publisher<sensor_msgs::msg::Imu>("/input/imu", rclcpp::SensorDataQoS());
    kinematic_state_sub_ = io_->create_subscription<nav_msgs::msg::Odometry>(
      "/output/kinematic_state", 10, [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        last_kinematic_state_ = msg;
        ++kinematic_state_count_;
      });
    diagnostics_sub_ = io_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [this](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
        for (const auto & status : msg->status) {
          diagnostic_names_.push_back(status.name);
        }
      });
  }

  void TearDown() override
  {
    executor_.remove_node(node_);
    executor_.remove_node(io_);
  }

  /// Spins, playing the sensors: scans at 10 Hz, velocity and IMU at 50 Hz (standing still, the
  /// gyro with a yaw rate bias of `gyro_bias_`).
  bool spinUntil(const std::function<bool()> & condition, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      const rclcpp::Time now = io_->now();
      if ((now - last_twist_).seconds() >= 0.02) {
        last_twist_ = now;
        geometry_msgs::msg::TwistWithCovarianceStamped twist;
        twist.header.stamp = now;
        twist.header.frame_id = "base_link";
        twist_pub_->publish(twist);
        sensor_msgs::msg::Imu imu;
        imu.header = twist.header;
        imu.header.frame_id = "imu_link";
        imu.angular_velocity.z = -gyro_bias_;  // upside down
        imu_pub_->publish(imu);
      }
      if ((now - last_scan_).seconds() >= 0.1) {
        last_scan_ = now;
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(scan_, msg);
        msg.header.frame_id = "base_link";
        msg.header.stamp = now;
        points_pub_->publish(msg);
      }
      executor_.spin_some(5ms);
      if (condition()) {
        return true;
      }
    }
    return false;
  }

  /// Calls ndt_align_srv as pose_initializer does with a GNSS guess: off by (0.4, -0.3) m, yaw
  /// unknown.
  AlignService::Response::SharedPtr align()
  {
    auto request = std::make_shared<AlignService::Request>();
    auto & guess = request->pose_with_covariance;
    guess.header.frame_id = "map";
    guess.pose.pose.position.x = 3.4;
    guess.pose.pose.position.y = 1.7;
    guess.pose.pose.orientation.w = 1.0;
    guess.pose.covariance[0] = 0.25;
    guess.pose.covariance[7] = 0.25;
    guess.pose.covariance[14] = 0.01;
    guess.pose.covariance[21] = 0.0001;
    guess.pose.covariance[28] = 0.0001;
    guess.pose.covariance[35] = 10.0;
    EXPECT_TRUE(spinUntil([&] { return align_client_->service_is_ready(); }, 2s));
    auto future = align_client_->async_send_request(request);
    if (!spinUntil([&] { return future.wait_for(0s) == std::future_status::ready; }, 30s)) {
      ADD_FAILURE() << "no alignment";
      return std::make_shared<AlignService::Response>();
    }
    return future.get();
  }

  void trigger(bool activate)
  {
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = activate;
    auto future = trigger_client_->async_send_request(request);
    ASSERT_TRUE(spinUntil([&] { return future.wait_for(0s) == std::future_status::ready; }, 2s));
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<AutowareAmcl3dNode> node_;
  rclcpp::Node::SharedPtr io_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Service<DifferentialMap::Service>::SharedPtr map_srv_;
  rclcpp::Client<AlignService>::SharedPtr align_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr trigger_client_;
  rclcpp::Publisher<PoseMsg>::SharedPtr initial_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr kinematic_state_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;

  nav_msgs::msg::Odometry::SharedPtr last_kinematic_state_;
  int kinematic_state_count_ = 0;
  int map_request_count_ = 0;
  std::vector<std::string> diagnostic_names_;
  double gyro_bias_ = 0.0;
  rclcpp::Time last_twist_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_scan_{0, 0, RCL_ROS_TIME};

  amcl_3d::PointCloud scan_;
  amcl_3d::Pose true_pose_;
};

TEST_F(AutowareAmcl3dNodeTest, AlignsAGuessWithUnknownYawThenPublishesWhenActivated)
{
  const auto response = align();
  ASSERT_TRUE(response->success);
  EXPECT_TRUE(response->reliable);
  EXPECT_GE(map_request_count_, 1);
  const amcl_3d::Pose aligned = amcl_3d::fromMsg(response->pose_with_covariance.pose.pose);
  // a start: each scan moves the gathered particles only a little (scan_max_effective_points)
  EXPECT_LT((aligned.position - true_pose_.position).head<2>().norm(), 0.2);
  EXPECT_LT(aligned.orientation.angularDistance(true_pose_.orientation), 0.05);

  // pose_initializer resets to the answer, then activates
  PoseMsg reset = response->pose_with_covariance;
  reset.pose.covariance.fill(0.0);
  reset.pose.covariance[0] = 1.0;
  initial_pose_pub_->publish(reset);
  EXPECT_FALSE(spinUntil([&] { return kinematic_state_count_ > 0; }, 300ms))
    << "published while deactivated";
  trigger(true);
  ASSERT_TRUE(spinUntil([&] { return kinematic_state_count_ >= 150; }, 5s));
  EXPECT_EQ(last_kinematic_state_->header.frame_id, "map");
  EXPECT_EQ(last_kinematic_state_->child_frame_id, "base_link");
  const amcl_3d::Pose pose = amcl_3d::fromMsg(last_kinematic_state_->pose.pose);
  EXPECT_LT((pose.position - true_pose_.position).head<2>().norm(), 0.1);
  // the reset kept the aligned particles: the covariance is the filter's, not the reset's 1 m^2
  EXPECT_LT(last_kinematic_state_->pose.covariance[0], 0.1);

  ASSERT_TRUE(spinUntil(
    [&] { return tf_buffer_->canTransform("map", "base_link", tf2::TimePointZero); }, 2s));
  ASSERT_TRUE(spinUntil([&] { return diagnostic_names_.size() >= 2; }, 2s));
  EXPECT_NE(
    std::find(
      diagnostic_names_.begin(), diagnostic_names_.end(), "ndt_scan_matcher: scan_matching_status"),
    diagnostic_names_.end());
  EXPECT_NE(
    std::find(diagnostic_names_.begin(), diagnostic_names_.end(), "localization: ekf_localizer"),
    diagnostic_names_.end());

  // deactivated: the outputs stop
  trigger(false);
  spinUntil([] { return false; }, 100ms);
  const int count = kinematic_state_count_;
  spinUntil([] { return false; }, 300ms);
  EXPECT_EQ(kinematic_state_count_, count);
}

TEST_F(AutowareAmcl3dNodeTest, ZeroTwistAtStandstillAndTheGyroInTheBaseFrame)
{
  PoseMsg initial_pose;
  initial_pose.header.frame_id = "map";
  initial_pose.pose.pose = amcl_3d::toMsg(true_pose_);
  initial_pose.pose.covariance[0] = 0.01;
  initial_pose.pose.covariance[7] = 0.01;
  initial_pose.pose.covariance[35] = 0.001;
  ASSERT_TRUE(spinUntil([&] { return io_->count_subscribers("/input/initialpose"); }, 2s));
  initial_pose_pub_->publish(initial_pose);
  trigger(true);

  // turning slowly in place by the gyro: above the stop filter's 0.02 rad/s
  gyro_bias_ = 0.05;
  ASSERT_TRUE(spinUntil([&] { return kinematic_state_count_ >= 5; }, 3s));
  // minus the bias estimate, which follows the scans slowly (time constant 20 s)
  EXPECT_NEAR(last_kinematic_state_->twist.twist.angular.z, 0.05, 0.005);
  gyro_bias_ = 0.01;
  const int count = kinematic_state_count_;
  ASSERT_TRUE(spinUntil([&] { return kinematic_state_count_ >= count + 5; }, 3s));
  EXPECT_DOUBLE_EQ(last_kinematic_state_->twist.twist.angular.z, 0.0);
}

}  // namespace autoware_amcl_3d

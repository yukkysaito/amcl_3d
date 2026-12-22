// End-to-end tests of the ROS 2 interface with a synthetic map and scans.
#include <gtest/gtest.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <nav_msgs/msg/odometry.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "amcl_3d/amcl_3d_node.hpp"
#include "amcl_3d/conversions.hpp"
#include "amcl_3d_core/map/cuda_distance_field_map.hpp"

namespace amcl_3d
{
namespace
{
using namespace std::chrono_literals;
using PoseMsg = geometry_msgs::msg::PoseWithCovarianceStamped;

/// 8 m x 5 m room with a box and a pillar (no rotational symmetry).
PointCloud::Ptr makeRoomMap()
{
  PointCloud::Ptr map(new PointCloud);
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

sensor_msgs::msg::PointCloud2 toMsg(
  const PointCloud & cloud, const std::string & frame_id, const rclcpp::Time & stamp)
{
  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  return msg;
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

/// Runs the node with a test peer node that publishes the map, tf and scans observed from
/// `true_pose_` by a lidar mounted on the vehicle.
class Amcl3dNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    map_ = makeRoomMap();
    true_pose_.position = Eigen::Vector3d(3.0, 2.0, 0.0);
    true_pose_.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()));
    base_from_lidar_ = Eigen::Isometry3d::Identity();
    base_from_lidar_.translation() = Eigen::Vector3d(0.5, 0.0, 1.5);
    base_from_lidar_.linear() =
      Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Isometry3d lidar_from_map = (toIsometry(true_pose_) * base_from_lidar_).inverse();
    pcl::transformPointCloud(*map_, scan_, lidar_from_map.matrix().cast<float>());
  }

  void TearDown() override
  {
    if (node_) {
      executor_.remove_node(node_);
    }
    if (io_) {
      executor_.remove_node(io_);
    }
  }

  /// Starts the node under test and the peer, and publishes the map and static tf.
  void start(const std::vector<rclcpp::Parameter> & parameters)
  {
    rclcpp::NodeOptions options;
    std::vector<rclcpp::Parameter> all = {
      // The synthetic map is grid aligned with 0.1 m spacing, which aliases with coarser
      // distance field voxels (not an issue on real data, see the KITTI evaluation in the README).
      {"point_cloud_likelihood.likelihood_field.map.resolution", 0.1},
      {"random_seed", 1},
      {"initial_particle_num", 300},
      {"scan_sample_num", 200},
      {"scan_filter.voxel_size", 0.2},
      {"motion_model.twist.linear_noise_bias", 0.02},
      {"motion_model.twist.angular_noise_bias", 0.005},
      // scans are published much faster than their stamps advance (0.1 s each)
      {"max_stamp_lead", 10.0},
    };
    all.insert(all.end(), parameters.begin(), parameters.end());
    options.parameter_overrides(all);
    node_ = std::make_shared<Amcl3dNode>(options);
    io_ = rclcpp::Node::make_shared("amcl_3d_test_io");
    executor_.add_node(node_);
    executor_.add_node(io_);

    static_tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(io_);
    static_tf_->sendTransform({
      makeTransform("odom", "base_link", Eigen::Isometry3d::Identity()),
      makeTransform("base_link", "lidar", base_from_lidar_),
    });
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(io_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, io_, false);

    map_pub_ = io_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/amcl_3d/input/map", rclcpp::QoS(1).transient_local());
    initial_pose_pub_ = io_->create_publisher<PoseMsg>("/amcl_3d/input/initialpose", 1);
    points_pub_ = io_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/amcl_3d/input/points", rclcpp::SensorDataQoS());
    pose_sub_ = io_->create_subscription<PoseMsg>(
      "/amcl_3d/output/pose_with_covariance", 10, [this](PoseMsg::SharedPtr msg) {
        last_pose_ = msg;
        ++pose_count_;
      });

    map_pub_->publish(toMsg(*map_, "map", io_->now()));
    spinUntil([] { return false; }, 300ms);  // let the node build the map
  }

  bool spinUntil(const std::function<bool()> & condition, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(10ms);
      if (condition()) {
        return true;
      }
    }
    return false;
  }

  /// Publishes an initial guess off by (0.3, -0.2) m and -0.1 rad.
  void publishInitialPose()
  {
    PoseMsg initial_pose;
    initial_pose.header.frame_id = "map";
    initial_pose.header.stamp = io_->now();
    initial_pose.pose.pose.position.x = 3.3;
    initial_pose.pose.pose.position.y = 1.8;
    initial_pose.pose.pose.orientation =
      tf2::toMsg(Eigen::Quaterniond(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ())));
    initial_pose.pose.covariance[0] = 0.1;
    initial_pose.pose.covariance[7] = 0.1;
    initial_pose.pose.covariance[35] = 0.02;
    const int expected_count = pose_count_ + 1;
    initial_pose_pub_->publish(initial_pose);
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s));
  }

  /// Publishes scans stamped 0.1 s apart (a 10 Hz lidar), waiting for the pose of each.
  void publishScans(int scan_num)
  {
    const rclcpp::Time start = io_->now();
    for (int i = 0; i < scan_num; ++i) {
      const int expected_count = pose_count_ + 1;
      points_pub_->publish(
        toMsg(scan_, "lidar", start + rclcpp::Duration::from_seconds(0.1 * (i + 1))));
      ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s))
        << "no pose for scan " << i;
    }
  }

  double positionError() const
  {
    return (fromMsg(last_pose_->pose.pose).position - true_pose_.position).head<2>().norm();
  }
  double orientationError() const
  {
    return fromMsg(last_pose_->pose.pose).orientation.angularDistance(true_pose_.orientation);
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<Amcl3dNode> node_;
  rclcpp::Node::SharedPtr io_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<PoseMsg>::SharedPtr initial_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
  rclcpp::Subscription<PoseMsg>::SharedPtr pose_sub_;
  PoseMsg::SharedPtr last_pose_;
  int pose_count_ = 0;

  PointCloud::Ptr map_;
  PointCloud scan_;
  Pose true_pose_;
  Eigen::Isometry3d base_from_lidar_;
};

TEST_F(Amcl3dNodeTest, LocalizesFromScansAndPublishesTf)
{
  start({});
  publishInitialPose();
  publishScans(30);
  EXPECT_EQ(last_pose_->header.frame_id, "map");
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.0 * M_PI / 180.0);

  // odom == base_link, so map->odom equals the estimated pose
  ASSERT_TRUE(
    spinUntil([&] { return tf_buffer_->canTransform("map", "odom", tf2::TimePointZero); }, 2s));
  const Eigen::Isometry3d map_from_odom =
    tf2::transformToEigen(tf_buffer_->lookupTransform("map", "odom", tf2::TimePointZero));
  EXPECT_LT((map_from_odom.translation() - fromMsg(last_pose_->pose.pose).position).norm(), 1e-6);
}

TEST_F(Amcl3dNodeTest, DropsInputsFromTheFuture)
{
  start({});
  publishInitialPose();
  publishScans(10);
  const builtin_interfaces::msg::Time before = last_pose_->header.stamp;
  // e.g. a sensor on another clock: accepting it would make every later scan stale
  const int count = pose_count_;
  points_pub_->publish(toMsg(scan_, "lidar", io_->now() + rclcpp::Duration::from_seconds(3600.0)));
  spinUntil([] { return false; }, 300ms);
  EXPECT_EQ(pose_count_, count);
  EXPECT_EQ(last_pose_->header.stamp, before);
  publishScans(10);  // still localizing
  EXPECT_LT(positionError(), 0.1);
}

TEST_F(Amcl3dNodeTest, RestartsWhenTimeJumpsBack)
{
  start({});
  publishInitialPose();
  publishScans(20);
  ASSERT_LT(positionError(), 0.1);
  // a looping rosbag: the scans start over 60 s earlier
  const rclcpp::Time start = io_->now() - rclcpp::Duration::from_seconds(60.0);
  for (int i = 0; i < 10; ++i) {
    const rclcpp::Time stamp = start + rclcpp::Duration::from_seconds(0.1 * (i + 1));
    const int expected_count = pose_count_ + 1;
    points_pub_->publish(toMsg(scan_, "lidar", stamp));
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s)) << "scan " << i;
    EXPECT_EQ(rclcpp::Time(last_pose_->header.stamp), stamp);
  }
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.0 * M_PI / 180.0);
}

class Amcl3dNodeDelayTest : public Amcl3dNodeTest, public ::testing::WithParamInterface<bool>
{
};

TEST_P(Amcl3dNodeDelayTest, FusesDelayedScansAndPublishesTheNewestEstimate)
{
  start({{"scan_tempered_smc.enabled", GetParam()}});
  publishInitialPose();
  const rclcpp::Time start = io_->now();
  rclcpp::Time newest = start;
  for (int i = 0; i < 30; ++i) {
    // swap every other pair: the scan of 0.2 s arrives after the one of 0.3 s, and so on
    const int slot = i % 4 == 1 ? i + 1 : (i % 4 == 2 ? i - 1 : i);
    const rclcpp::Time stamp = start + rclcpp::Duration::from_seconds(0.1 * (slot + 1));
    newest = std::max(newest, stamp);
    const int expected_count = pose_count_ + 1;
    points_pub_->publish(toMsg(scan_, "lidar", stamp));
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s)) << "scan " << i;
    EXPECT_EQ(rclcpp::Time(last_pose_->header.stamp), newest) << "scan " << i;
  }
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.0 * M_PI / 180.0);
}

// replayed with one importance update per scan and with tempered SMC
INSTANTIATE_TEST_SUITE_P(Updates, Amcl3dNodeDelayTest, ::testing::Bool());

TEST_F(Amcl3dNodeTest, GlobalLocalizationSearchesTheNewestScanInTheMap)
{
  start({
    // a room: finer than the default 1 m
    {"global_localization.search.resolution", 0.2},
    {"global_localization.search.level_num", 5},
  });
  auto client = io_->create_client<std_srvs::srv::Trigger>("/amcl_3d/global_localization");
  ASSERT_TRUE(client->wait_for_service(2s));
  const auto call = [&]() {
    auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>())
                    .future.share();
    EXPECT_TRUE(spinUntil([&] { return future.wait_for(0s) == std::future_status::ready; }, 2s));
    return future.get();
  };
  EXPECT_FALSE(call()->success) << "no scan yet";

  // not initialized: the scan is kept for the search, no pose
  points_pub_->publish(toMsg(scan_, "lidar", io_->now()));
  spinUntil([] { return false; }, 200ms);
  ASSERT_EQ(pose_count_, 0);
  const auto response = call();
  ASSERT_TRUE(response->success) << response->message;
  // the particles start around the candidates once the search finished
  ASSERT_TRUE(spinUntil([&] { return pose_count_ > 0; }, 10s));
  // the candidates' particles start with 0.03 rad of roll and pitch (a gravity off the map's
  // vertical): the scans settle them
  publishScans(40);
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.5 * M_PI / 180.0);
}

TEST_F(Amcl3dNodeTest, RelocalizesAConfidentlyWrongEstimate)
{
  start({
    {"global_localization.search.resolution", 0.2},
    {"global_localization.search.level_num", 5},
    {"relocalization.radius", 4.0},
    // the floor, half of the room's points, fits anywhere in the room
    {"relocalization.suspect_inlier_ratio", 0.8},
  });
  // confidently 1.5 m off: the scans fit poorly there, and the motion noise alone would take long
  PoseMsg wrong;
  wrong.header.frame_id = "map";
  wrong.header.stamp = io_->now();
  wrong.pose.pose.position.x = 4.5;
  wrong.pose.pose.position.y = 2.0;
  wrong.pose.pose.orientation = tf2::toMsg(true_pose_.orientation);
  wrong.pose.covariance[0] = 0.0001;
  wrong.pose.covariance[7] = 0.0001;
  wrong.pose.covariance[35] = 0.0001;
  const int expected_count = pose_count_ + 1;
  initial_pose_pub_->publish(wrong);
  ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s));
  ASSERT_GT(positionError(), 1.0);
  // 5 poor scans start the search (in the background, while the scans go on); it restarts the
  // particles at the scan's pose, which the following scans settle. The scans are counted from
  // the restart: how many pass during the search depends on the machine's speed.
  const auto publish_scan = [&] {
    const int expected_count = pose_count_ + 1;
    points_pub_->publish(toMsg(scan_, "lidar", io_->now()));
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s));
    spinUntil([] { return false; }, 20ms);
  };
  for (int i = 0; i < 200 && positionError() > 1.0; ++i) {
    publish_scan();
  }
  ASSERT_LT(positionError(), 1.0) << "not relocalized";
  for (int i = 0; i < 100; ++i) {
    publish_scan();
  }
  EXPECT_LT(positionError(), 0.1);
  // the yaw (roll and pitch settle slowly from the candidates' spread, as after a global search)
  const Eigen::Vector3d heading =
    fromMsg(last_pose_->pose.pose).orientation * Eigen::Vector3d::UnitX();
  EXPECT_NEAR(std::atan2(heading.y(), heading.x()), 0.3, 1.5 * M_PI / 180.0);
}

TEST_F(Amcl3dNodeTest, GlobalLocalizationSpreadsParticlesUniformly)
{
  start({
    {"global_localization.method", "uniform"},
    {"resampling.type", "kld"},
    {"resampling.kld.max_particle_num", 20000},
    {"global_localization.particle_num", 20000},
    {"global_localization.cell_size", 0.5},
    {"scan_sample_num", 100},
  });
  auto client = io_->create_client<std_srvs::srv::Trigger>("/amcl_3d/global_localization");
  ASSERT_TRUE(client->wait_for_service(2s));
  auto future =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()).future.share();
  ASSERT_TRUE(spinUntil([&] { return future.wait_for(0s) == std::future_status::ready; }, 2s));
  const auto response = future.get();
  ASSERT_TRUE(response->success) << response->message;

  // the same static scan over and over: the tempered likelihood (scan_max_effective_points) needs
  // about 100 of them to settle from the whole map
  publishScans(100);
  // the distance field trades ~1-2 cm of accuracy for speed (see DistanceFieldMap)
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.5 * M_PI / 180.0);
}

TEST_F(Amcl3dNodeTest, DeskewsScansWithThePointTimeField)
{
  // driving at 1 m/s, every point fired 0.2 s after the scan stamp (seen 0.2 m further on), its
  // time in a float field (intensity, [s])
  start({{"scan_deskew.time_field", "intensity"}, {"scan_deskew.time_scale", 1.0}});
  const rclcpp::Time start = io_->now();
  auto odom_pub = io_->create_publisher<nav_msgs::msg::Odometry>("/amcl_3d/input/odom", 10);
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = start;
  odom.child_frame_id = "base_link";
  odom.twist.twist.linear.x = 1.0;
  odom_pub->publish(odom);
  spinUntil([] { return false; }, 100ms);

  PoseMsg initial;
  initial.header.frame_id = "map";
  initial.header.stamp = start;
  initial.pose.pose = toMsg(true_pose_);
  initial.pose.covariance[0] = initial.pose.covariance[7] = 0.01;
  initial.pose.covariance[35] = 1e-4;
  int expected_count = pose_count_ + 1;
  initial_pose_pub_->publish(initial);
  ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s));

  const auto pose_at = [&](double t) {
    Pose pose = true_pose_;
    pose.position += true_pose_.orientation * Eigen::Vector3d(t, 0.0, 0.0);
    return pose;
  };
  double t = 0.0;
  for (int i = 1; i <= 10; ++i) {
    t = 0.1 * i;
    const Eigen::Isometry3d lidar_from_map =
      (toIsometry(pose_at(t + 0.2)) * base_from_lidar_).inverse();
    PointCloud seen;
    pcl::transformPointCloud(*map_, seen, lidar_from_map.matrix().cast<float>());
    pcl::PointCloud<pcl::PointXYZI> timed;
    for (const auto & p : seen.points) {
      pcl::PointXYZI q;
      q.x = p.x;
      q.y = p.y;
      q.z = p.z;
      q.intensity = 0.2f;
      timed.push_back(q);
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(timed, msg);
    msg.header.frame_id = "lidar";
    msg.header.stamp = start + rclcpp::Duration::from_seconds(t);
    expected_count = pose_count_ + 1;
    points_pub_->publish(msg);
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s)) << "scan " << i;
  }
  // without the time field the estimate leads by 0.2 m
  EXPECT_LT((fromMsg(last_pose_->pose.pose).position - pose_at(t).position).head<2>().norm(), 0.06);
}

TEST_F(Amcl3dNodeTest, LocalizesWithTwoLidarsEachSeeingHalfTheRoom)
{
  start({{"point_cloud_topics", std::vector<std::string>{"~/input/points", "/rear_points"}}});
  auto rear_pub =
    io_->create_publisher<sensor_msgs::msg::PointCloud2>("/rear_points", rclcpp::SensorDataQoS());
  PointCloud front_scan, rear_scan;
  for (const auto & point : scan_.points) {
    (point.x >= 0.0f ? front_scan : rear_scan).push_back(point);
  }
  publishInitialPose();
  const rclcpp::Time start = io_->now();
  for (int i = 0; i < 20; ++i) {  // not synchronized: each at its own stamps
    int expected_count = pose_count_ + 1;
    points_pub_->publish(
      toMsg(front_scan, "lidar", start + rclcpp::Duration::from_seconds(0.1 * i + 0.06)));
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s)) << "front " << i;
    expected_count = pose_count_ + 1;
    rear_pub->publish(
      toMsg(rear_scan, "lidar", start + rclcpp::Duration::from_seconds(0.1 * i + 0.1)));
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s)) << "rear " << i;
  }
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.0 * M_PI / 180.0);
}

TEST_F(Amcl3dNodeTest, PoseInputsResetAFailedFilter)
{
  // the position and the heading of one GNSS, from one topic
  start(
    {{"pose_inputs.names", std::vector<std::string>{"gnss", "heading"}},
     {"pose_inputs.gnss.topic", "/gnss"},
     {"pose_inputs.gnss.components", std::vector<bool>{true, true, false, false, false, false}},
     {"pose_inputs.gnss.covariance_scale", 4.0},
     {"pose_inputs.gnss.reset.update_num", 3},
     {"pose_inputs.heading.topic", "/gnss"},
     {"pose_inputs.heading.components", std::vector<bool>{false, false, false, false, false, true}},
     {"pose_inputs.heading.stddev_override", std::vector<double>{0, 0, 0, 0, 0, 0.02}},
     {"pose_inputs.heading.outlier_distance", 5.0}});
  auto pose_input_pub = io_->create_publisher<PoseMsg>("/gnss", 10);
  // converged 20 m off, turned by 3 degrees
  PoseMsg wrong;
  wrong.header.frame_id = "map";
  wrong.header.stamp = io_->now();
  Pose wrong_pose = true_pose_;
  wrong_pose.position.x() += 20.0;
  wrong_pose.orientation =
    Eigen::Quaterniond(Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ())) * wrong_pose.orientation;
  wrong.pose.pose = toMsg(wrong_pose);
  wrong.pose.covariance[0] = wrong.pose.covariance[7] = 0.01;
  wrong.pose.covariance[35] = 0.001;
  int expected_count = pose_count_ + 1;
  initial_pose_pub_->publish(wrong);
  ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s));

  // GNSS-like: x and y with 0.5 m std dev (1 m after scaling), the yaw with a placeholder
  // variance (0.02 rad after the override); z, roll and pitch unknown (zero)
  PoseMsg fix;
  fix.header.frame_id = "map";
  fix.pose.pose = toMsg(true_pose_);
  fix.pose.covariance[0] = fix.pose.covariance[7] = 0.25;
  fix.pose.covariance[35] = 1.0;
  const rclcpp::Time start = io_->now();
  for (int i = 0; i < 3; ++i) {
    fix.header.stamp = start + rclcpp::Duration::from_seconds(0.1 * (i + 1));
    expected_count = pose_count_ + 2;
    pose_input_pub->publish(fix);
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s))
      << "no estimate for pose input " << i;  // each of both inputs publishes the estimate
  }
  EXPECT_LT(positionError(), 1.0);  // drawn from the fix
  // corrected by the heading as far as the particles reach without motion noise (0.05 before),
  // and kept by the reset of the position
  EXPECT_LT(orientationError(), 0.035);

  // the scans refine it
  publishScans(30);
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.5 * M_PI / 180.0);
}

TEST_F(Amcl3dNodeTest, PublishesAtEachTwistWithPublishOnTwist)
{
  start({{"publish_on_twist", true}});
  auto odom_pub = io_->create_publisher<nav_msgs::msg::Odometry>("/amcl_3d/input/odom", 10);
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_link";
  const auto publish_odom = [&](const rclcpp::Time & stamp, double velocity) {
    odom.header.stamp = stamp;
    odom.twist.twist.linear.x = velocity;
    const int expected_count = pose_count_ + 1;
    odom_pub->publish(odom);
    EXPECT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s));
    EXPECT_EQ(rclcpp::Time(last_pose_->header.stamp), stamp);
  };

  const rclcpp::Time start = io_->now();
  PoseMsg initial_pose;
  initial_pose.header.frame_id = "map";
  initial_pose.header.stamp = start;
  initial_pose.pose.pose = toMsg(true_pose_);
  initial_pose.pose.covariance[0] = initial_pose.pose.covariance[7] = 0.01;
  initial_pose.pose.covariance[35] = 0.001;
  initial_pose_pub_->publish(initial_pose);
  spinUntil([] { return false; }, 200ms);
  EXPECT_EQ(pose_count_, 0);  // only the twists publish the pose

  // standing still: one pose per twist, none per scan
  for (int i = 1; i <= 10; ++i) {
    const rclcpp::Time stamp = start + rclcpp::Duration::from_seconds(0.1 * i);
    points_pub_->publish(toMsg(scan_, "lidar", stamp));
    spinUntil([] { return false; }, 50ms);  // let the node process it
    publish_odom(stamp + rclcpp::Duration::from_seconds(0.05), 0.0);
  }
  EXPECT_EQ(pose_count_, 10);
  EXPECT_LT(positionError(), 0.1);

  // moving at 1 m/s for 0.5 s with no scan: the pose moves 0.5 m forward
  const Pose before = fromMsg(last_pose_->pose.pose);
  const rclcpp::Time moving = start + rclcpp::Duration::from_seconds(1.1);
  publish_odom(moving, 1.0);
  publish_odom(moving + rclcpp::Duration::from_seconds(0.5), 1.0);
  const Pose after = fromMsg(last_pose_->pose.pose);
  const Eigen::Vector3d expected = before.orientation * Eigen::Vector3d(0.5, 0.0, 0.0);
  EXPECT_LT((after.position - before.position - expected).norm(), 5e-3);
}

TEST_F(Amcl3dNodeTest, LocalizesWithoutOdometry)
{
  // the twist from the estimates: the initial correction must not run away as a velocity
  start({{"velocity_source.linear", "estimate"}, {"velocity_source.angular", "estimate"}});
  publishInitialPose();
  publishScans(60);
  EXPECT_LT(positionError(), 0.1);
  // nothing holds the heading between the scans
  EXPECT_LT(orientationError(), 1.5 * M_PI / 180.0);
}
TEST_F(Amcl3dNodeTest, ReportsHealthOnDiagnostics)
{
  start({{"diagnostics.period", 0.1}});
  using diagnostic_msgs::msg::DiagnosticArray;
  using diagnostic_msgs::msg::DiagnosticStatus;
  DiagnosticArray::SharedPtr last;
  const auto sub = io_->create_subscription<DiagnosticArray>(
    "/diagnostics", 10, [&last](DiagnosticArray::SharedPtr msg) { last = msg; });
  const auto level_becomes = [&](unsigned char level) {
    last.reset();
    return spinUntil([&] { return last && last->status.at(0).level == level; }, 2s);
  };
  EXPECT_TRUE(level_becomes(DiagnosticStatus::ERROR));  // not initialized
  publishInitialPose();
  publishScans(10);
  ASSERT_TRUE(level_becomes(DiagnosticStatus::OK)) << last->status.at(0).message;
  EXPECT_EQ(last->status.at(0).name, "amcl_3d: localization");

  // scans of nothing in the map (lifted 50 m): lost
  PointCloud lifted = scan_;
  for (auto & point : lifted) {
    point.z += 50.0f;
  }
  // after the last scan: an older one would be fused into the past as a delayed scan
  const rclcpp::Time start(last_pose_->header.stamp);
  for (int i = 0; i < 6; ++i) {
    const int expected_count = pose_count_ + 1;
    points_pub_->publish(
      toMsg(lifted, "lidar", start + rclcpp::Duration::from_seconds(0.1 * (i + 1))));
    ASSERT_TRUE(spinUntil([&] { return pose_count_ >= expected_count; }, 2s));
  }
  ASSERT_TRUE(level_becomes(DiagnosticStatus::ERROR));
  EXPECT_NE(last->status.at(0).message.find("do not fit"), std::string::npos);
}

TEST_F(Amcl3dNodeTest, LoadsMapTilesAroundTheEstimate)
{
  // the room in two tiles, and a far one that must not be loaded (unreadable)
  namespace fs = std::filesystem;
  const fs::path directory = fs::temp_directory_path() / "amcl_3d_node_map_tiles";
  fs::remove_all(directory);
  fs::create_directories(directory);
  PointCloud west, east;
  for (const auto & point : *map_) {
    (point.x < 4.0f ? west : east).push_back(point);
  }
  pcl::io::savePCDFileBinary((directory / "west.pcd").string(), west);
  pcl::io::savePCDFileBinary((directory / "east.pcd").string(), east);
  std::ofstream((directory / "far.pcd").string()) << "not a pcd";
  std::ofstream((directory / "metadata.yaml").string())
    << "x_resolution: 4\ny_resolution: 6\n"
    << "west.pcd: [0, -0.5]\neast.pcd: [4, -0.5]\nfar.pcd: [1000, 1000]\n";

  start(
    {{"map_tiles.directory", directory.string()},
     {"map_tiles.metadata", (directory / "metadata.yaml").string()},
     {"map_tiles.load_radius", 30.0},
     {"map_tiles.update_distance", 10.0},
     {"diagnostics.period", 0.1}});
  using diagnostic_msgs::msg::DiagnosticArray;
  bool has_map = false;
  const auto sub = io_->create_subscription<DiagnosticArray>(
    "/diagnostics", 10, [&has_map](DiagnosticArray::SharedPtr msg) {
      has_map = msg->status.at(0).message != "no map";
    });
  publishInitialPose();  // loads the tiles around it
  ASSERT_TRUE(spinUntil([&] { return has_map; }, 5s));
  publishScans(30);
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.0 * M_PI / 180.0);
  fs::remove_all(directory);
}

TEST_F(Amcl3dNodeTest, RejectsInconsistentInputsAtStartup)
{
  const std::vector<std::vector<rclcpp::Parameter>> invalid{
    {{"point_cloud_topics", std::vector<std::string>{"/points", "/points"}}},
    {{"use_imu", true}},  // replaced by velocity_source.angular
    {{"velocity_source.linear", "imu"}},
    {{"velocity_source.angular", "wheel"}},
    {{"velocity_source.window", 0.0}},
    {{"diagnostics.poor_scan_num", 0}},
    {{"map_tiles.directory", "/tmp"}, {"map_pcd_file", "/tmp/map.pcd"}},
    {{"map_tiles.load_radius", 50.0}, {"map_tiles.update_distance", 50.0}},
    {{"pose_inputs.names", std::vector<std::string>{"gnss", "gnss"}}},
    {{"pose_inputs.names", std::vector<std::string>{"gnss"}},
     {"pose_inputs.gnss.components", std::vector<bool>(6, false)}},
    // beyond the outlier distance every particle is alike: no reset could ever trigger
    {{"pose_inputs.names", std::vector<std::string>{"gnss"}},
     {"pose_inputs.gnss.outlier_distance", 3.0},
     {"pose_inputs.gnss.reset.update_num", 5},
     {"pose_inputs.gnss.reset.mahalanobis_distance", 4.0}},
  };
  for (const auto & parameters : invalid) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    EXPECT_THROW(Amcl3dNode{options}, std::invalid_argument) << parameters.front().get_name();
  }
}

TEST_F(Amcl3dNodeTest, LocalizesWithCuda)
{
  if (!CudaDistanceFieldMap::available()) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"point_cloud_likelihood.likelihood_field.map.device", "cuda"}});
    EXPECT_THROW(Amcl3dNode{options}, std::invalid_argument);  // reported at startup
    GTEST_SKIP() << "no CUDA device (or built without CUDA)";
  }
  start(
    {{"point_cloud_likelihood.likelihood_field.map.device", "cuda"},
     {"initial_particle_num", 3000}});
  publishInitialPose();
  publishScans(30);
  EXPECT_LT(positionError(), 0.1);
  EXPECT_LT(orientationError(), 1.0 * M_PI / 180.0);
}

}  // namespace amcl_3d

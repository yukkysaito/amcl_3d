#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "amcl_3d/diagnostics.hpp"
#include "amcl_3d_core/map/distance_field_map.hpp"
#include "amcl_3d_core/point_cloud_likelihood/likelihood_field.hpp"

namespace amcl_3d
{
namespace
{
using diagnostic_msgs::msg::DiagnosticStatus;

std::string valueOf(const DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return "";
}

class LocalizationDiagnosticsTest : public ::testing::Test
{
protected:
  LocalizationDiagnosticsTest() : localizer_(LocalizerParams{}), diagnostics_(params_) {}

  void initialize(double position_stddev)
  {
    PoseWithCovariance pose;
    pose.covariance.diagonal() << position_stddev * position_stddev,
      position_stddev * position_stddev, 0.01, 0.001, 0.001, 0.01;
    localizer_.initialize(pose, Time{0});
    diagnostics_.reset();
  }

  LocalizationDiagnostics::Params params_;
  Localizer localizer_;
  LocalizationDiagnostics diagnostics_;
};

TEST_F(LocalizationDiagnosticsTest, ErrorUntilThereIsAMapAndAnInitialPose)
{
  EXPECT_EQ(diagnostics_.status(localizer_, false, 0.0).level, DiagnosticStatus::ERROR);
  const DiagnosticStatus status = diagnostics_.status(localizer_, true, 0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_NE(status.message.find("not initialized"), std::string::npos);
}

TEST_F(LocalizationDiagnosticsTest, OkWhileScansFitAndKeepComing)
{
  initialize(0.2);
  EXPECT_EQ(diagnostics_.status(localizer_, true, 0.0).level, DiagnosticStatus::WARN);  // no scan
  diagnostics_.onInput("points", 1.0);
  diagnostics_.onScan(0.7, 0.05, 1.0);
  const DiagnosticStatus status = diagnostics_.status(localizer_, true, 1.5);
  EXPECT_EQ(status.level, DiagnosticStatus::OK) << status.message;
  EXPECT_EQ(valueOf(status, "points age [s]"), "0.500");
  // stopped scans: the filter only predicts
  EXPECT_EQ(diagnostics_.status(localizer_, true, 2.5).level, DiagnosticStatus::WARN);
}

TEST_F(LocalizationDiagnosticsTest, ErrorAfterPoorScansInARow)
{
  initialize(0.2);
  double now = 0.0;
  for (size_t i = 0; i + 1 < params_.poor_scan_num; ++i) {
    diagnostics_.onScan(0.1, 1e-5, now += 0.1);
  }
  EXPECT_EQ(diagnostics_.status(localizer_, true, now).level, DiagnosticStatus::OK);
  diagnostics_.onScan(0.1, 1e-5, now += 0.1);
  const DiagnosticStatus lost = diagnostics_.status(localizer_, true, now);
  EXPECT_EQ(lost.level, DiagnosticStatus::ERROR);
  EXPECT_NE(lost.message.find("do not fit"), std::string::npos);
  EXPECT_EQ(valueOf(lost, "scan inlier ratio (points near the map at the estimate)"), "0.10");
  // one good scan clears it, and so does a reinitialization
  diagnostics_.onScan(0.7, 0.05, now += 0.1);
  EXPECT_EQ(diagnostics_.status(localizer_, true, now).level, DiagnosticStatus::OK);
  for (size_t i = 0; i < params_.poor_scan_num; ++i) {
    diagnostics_.onScan(0.1, 1e-5, now += 0.1);
  }
  initialize(0.2);
  diagnostics_.onScan(0.7, 0.05, now += 0.1);
  EXPECT_EQ(diagnostics_.status(localizer_, true, now).level, DiagnosticStatus::OK);
  // a likelihood that cannot tell its inliers never makes the scans poor
  for (size_t i = 0; i < params_.poor_scan_num; ++i) {
    diagnostics_.onScan(std::nullopt, 1e-5, now += 0.1);
  }
  EXPECT_EQ(diagnostics_.status(localizer_, true, now).level, DiagnosticStatus::OK);
}

TEST_F(LocalizationDiagnosticsTest, WarnsWhenUncertain)
{
  initialize(2.0);
  diagnostics_.onScan(0.7, 0.05, 0.0);
  const DiagnosticStatus status = diagnostics_.status(localizer_, true, 0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_NE(status.message.find("uncertain"), std::string::npos);
}

TEST(LocalizationDiagnostics, WarnsWhenTheScansLeaveADirectionUnconstrained)
{
  // walls at y = +-4 and a floor, 60 m long: a tunnel along x; with a wall across at x = 10 the
  // scans constrain x as well
  const auto make = [](bool end_wall) {
    PointCloud::Ptr points(new PointCloud);
    const auto add = [&points](double x, double y, double z) {
      points->push_back(
        pcl::PointXYZ(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)));
    };
    for (double x = -30.0; x <= 30.0; x += 0.5) {
      for (double z = 0.0; z <= 4.0; z += 0.5) {
        add(x, -4.0, z);
        add(x, 4.0, z);
      }
      for (double y = -4.0; y <= 4.0; y += 0.5) {
        add(x, y, 0.0);
      }
    }
    for (double y = -4.0; end_wall && y <= 4.0; y += 0.5) {
      for (double z = 0.0; z <= 4.0; z += 0.5) {
        add(10.0, y, z);
      }
    }
    return points;
  };
  const auto status = [&make](bool end_wall, double min_ratio) {
    LocalizerParams params;
    params.scan_constraints.enabled = true;
    Localizer localizer(params);
    const PointCloud::Ptr map = make(end_wall);
    localizer.setPointCloudLikelihood(std::make_shared<LikelihoodField>(
      std::make_shared<DistanceFieldMap>(*map, DistanceFieldMap::Params{0.2, 1.0}),
      LikelihoodField::Params{}));
    PoseWithCovariance pose;
    pose.covariance.diagonal() << 0.01, 0.01, 0.01, 0.001, 0.001, 0.001;
    localizer.initialize(pose, Time{0});
    EXPECT_EQ(localizer.updateWithPointCloud(*map, Time{100'000'000}), LocalizerStatus::kOk);
    LocalizationDiagnostics::Params diagnostics_params;
    diagnostics_params.min_scan_constraint_ratio = min_ratio;
    LocalizationDiagnostics diagnostics(diagnostics_params);
    diagnostics.onScan(0.7, 0.05, 0.1);
    return diagnostics.status(localizer, true, 0.1);
  };

  const DiagnosticStatus tunnel = status(false, 0.01);
  EXPECT_EQ(tunnel.level, DiagnosticStatus::WARN);
  EXPECT_NE(tunnel.message.find("scan degenerate"), std::string::npos);
  EXPECT_LT(std::stod(valueOf(tunnel, "scan constraint ratio")), 0.001);
  const std::string direction = valueOf(tunnel, "least constrained direction (global frame)");
  EXPECT_NEAR(std::abs(std::stod(direction)), 1.0, 0.01) << direction;  // x

  const DiagnosticStatus closed = status(true, 0.01);
  EXPECT_EQ(closed.level, DiagnosticStatus::OK) << closed.message;

  const DiagnosticStatus unchecked = status(false, 0.0);
  EXPECT_EQ(unchecked.level, DiagnosticStatus::OK) << unchecked.message;
  EXPECT_EQ(valueOf(unchecked, "scan constraint ratio"), "");
}

}  // namespace
}  // namespace amcl_3d

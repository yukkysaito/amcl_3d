#include <gtest/gtest.h>

#include <string>

#include "amcl_3d/diagnostics.hpp"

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
  diagnostics_.onScan(0.05, 1.0);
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
    diagnostics_.onScan(1e-5, now += 0.1);
  }
  EXPECT_EQ(diagnostics_.status(localizer_, true, now).level, DiagnosticStatus::OK);
  diagnostics_.onScan(1e-5, now += 0.1);
  const DiagnosticStatus lost = diagnostics_.status(localizer_, true, now);
  EXPECT_EQ(lost.level, DiagnosticStatus::ERROR);
  EXPECT_NE(lost.message.find("do not fit"), std::string::npos);
  // one good scan clears it, and so does a reinitialization
  diagnostics_.onScan(0.05, now += 0.1);
  EXPECT_EQ(diagnostics_.status(localizer_, true, now).level, DiagnosticStatus::OK);
  for (size_t i = 0; i < params_.poor_scan_num; ++i) {
    diagnostics_.onScan(1e-5, now += 0.1);
  }
  initialize(0.2);
  diagnostics_.onScan(0.05, now += 0.1);
  EXPECT_EQ(diagnostics_.status(localizer_, true, now).level, DiagnosticStatus::OK);
}

TEST_F(LocalizationDiagnosticsTest, WarnsWhenUncertain)
{
  initialize(2.0);
  diagnostics_.onScan(0.05, 0.0);
  const DiagnosticStatus status = diagnostics_.status(localizer_, true, 0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_NE(status.message.find("uncertain"), std::string::npos);
}

}  // namespace
}  // namespace amcl_3d

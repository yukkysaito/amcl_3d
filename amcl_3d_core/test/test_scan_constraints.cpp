#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "amcl_3d_core/scan_constraints.hpp"

namespace amcl_3d
{
namespace
{
/// Walls at y = +-w and a floor at z = -1.5 from x = -length to +length, seen from the origin.
std::vector<Eigen::Vector3d> corridor(double length, double w = 4.0, double step = 0.5)
{
  std::vector<Eigen::Vector3d> points;
  for (double x = -length; x <= length; x += step) {
    for (double z = -1.5; z <= 3.0; z += step) {
      points.emplace_back(x, -w, z);
      points.emplace_back(x, w, z);
    }
    for (double y = -w; y <= w; y += step) {
      points.emplace_back(x, y, -1.5);
    }
  }
  return points;
}

TEST(ScanConstraints, TheAxisOfACorridorIsUnconstrained)
{
  const WeakestDirection weakest = weakestPositionDirection(scanConstraints(corridor(30.0)));
  EXPECT_LT(weakest.ratio, 1e-3);
  EXPECT_GT(std::abs(weakest.direction.x()), 0.99);
}

TEST(ScanConstraints, AnEndWallConstrainsTheAxis)
{
  std::vector<Eigen::Vector3d> points = corridor(30.0);
  for (double y = -4.0; y <= 4.0; y += 0.5) {
    for (double z = -1.5; z <= 3.0; z += 0.5) {
      points.emplace_back(25.0, y, z);
    }
  }
  EXPECT_GT(weakestPositionDirection(scanConstraints(points)).ratio, 0.05);
}

TEST(ScanConstraints, SkipsSparseAndNonPlanarPoints)
{
  // isolated points: no neighbors within the distance
  std::vector<Eigen::Vector3d> sparse;
  for (int i = 0; i < 20; ++i) {
    sparse.emplace_back(100.0 * i, 0.0, 0.0);
  }
  EXPECT_TRUE(scanConstraints(sparse).isZero());
  EXPECT_EQ(weakestPositionDirection(scanConstraints(sparse)).ratio, 0.0);

  // a line: no plane
  std::vector<Eigen::Vector3d> line;
  for (int i = 0; i < 50; ++i) {
    line.emplace_back(0.1 * i, 0.0, 0.0);
  }
  EXPECT_TRUE(scanConstraints(line).isZero());
}

}  // namespace
}  // namespace amcl_3d

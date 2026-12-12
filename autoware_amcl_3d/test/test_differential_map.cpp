#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <string>

#include "autoware_amcl_3d/differential_map.hpp"

namespace autoware_amcl_3d
{
namespace
{
autoware_map_msgs::msg::PointCloudMapCellWithID cell(const std::string & id, size_t point_num)
{
  amcl_3d::PointCloud points;
  for (size_t i = 0; i < point_num; ++i) {
    points.push_back(pcl::PointXYZ(static_cast<float>(i), 0.0f, 0.0f));
  }
  autoware_map_msgs::msg::PointCloudMapCellWithID msg;
  msg.cell_id = id;
  pcl::toROSMsg(points, msg.pointcloud);
  return msg;
}
}  // namespace

TEST(DifferentialMap, AddsAndRemovesTheCellsOfTheResponses)
{
  DifferentialMap map;
  DifferentialMap::Service::Response response;
  response.new_pointcloud_with_ids = {cell("a", 2), cell("b", 3)};
  EXPECT_TRUE(map.apply(response));
  EXPECT_EQ(map.cellNum(), 2u);
  EXPECT_EQ(map.merged()->size(), 5u);

  response.new_pointcloud_with_ids = {cell("c", 4)};
  response.ids_to_remove = {"a"};
  EXPECT_TRUE(map.apply(response));
  EXPECT_EQ(map.cellNum(), 2u);
  EXPECT_EQ(map.merged()->size(), 7u);

  EXPECT_FALSE(map.apply(DifferentialMap::Service::Response{}));
}

TEST(DifferentialMap, RequestsTheAreaListingTheLoadedCells)
{
  DifferentialMap map;
  DifferentialMap::Service::Response response;
  response.new_pointcloud_with_ids = {cell("a", 1), cell("b", 1)};
  map.apply(response);
  const auto request = map.request(Eigen::Vector2d(10.0, -20.0), 150.0);
  EXPECT_FLOAT_EQ(request->area.center_x, 10.0f);
  EXPECT_FLOAT_EQ(request->area.center_y, -20.0f);
  EXPECT_FLOAT_EQ(request->area.radius, 150.0f);
  EXPECT_EQ(request->cached_ids, (std::vector<std::string>{"a", "b"}));
}

TEST(DifferentialMap, DropsPointsThatAreNotFinite)
{
  amcl_3d::PointCloud points;
  points.push_back(pcl::PointXYZ(1.0f, 2.0f, 3.0f));
  points.push_back(pcl::PointXYZ(std::nanf(""), 0.0f, 0.0f));
  points.is_dense = false;
  DifferentialMap::Service::Response response;
  response.new_pointcloud_with_ids.emplace_back();
  response.new_pointcloud_with_ids[0].cell_id = "a";
  pcl::toROSMsg(points, response.new_pointcloud_with_ids[0].pointcloud);
  DifferentialMap map;
  map.apply(response);
  EXPECT_EQ(map.merged()->size(), 1u);
}

}  // namespace autoware_amcl_3d

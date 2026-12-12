#pragma once

#include <Eigen/Core>
#include <autoware_map_msgs/srv/get_differential_point_cloud_map.hpp>
#include <map>
#include <string>

#include "amcl_3d_core/types.hpp"

namespace autoware_amcl_3d
{
/// The cells of Autoware's point cloud map loaded around the vehicle, kept up to date with the
/// differential map loading service of the map loader (/map/get_differential_pointcloud_map):
/// a request lists the cells already loaded, and the response adds the new cells within the area
/// and removes the ones that left it.
class DifferentialMap
{
public:
  using Service = autoware_map_msgs::srv::GetDifferentialPointCloudMap;

  /// A request for the cells within `radius` of `center` (x, y in the map frame).
  Service::Request::SharedPtr request(const Eigen::Vector2d & center, double radius) const;
  /// Adds and removes the cells of `response`. Returns whether any cell changed.
  bool apply(const Service::Response & response);
  /// The finite points of all cells, merged.
  amcl_3d::PointCloud::Ptr merged() const;

  size_t cellNum() const { return cells_.size(); }

private:
  std::map<std::string, amcl_3d::PointCloud::Ptr> cells_;
};

}  // namespace autoware_amcl_3d

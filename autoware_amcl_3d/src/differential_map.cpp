#include "autoware_amcl_3d/differential_map.hpp"

#include <pcl/filters/filter.h>
#include <pcl_conversions/pcl_conversions.h>

#include <vector>

namespace autoware_amcl_3d
{
DifferentialMap::Service::Request::SharedPtr DifferentialMap::request(
  const Eigen::Vector2d & center, double radius) const
{
  auto request = std::make_shared<Service::Request>();
  request->area.center_x = static_cast<float>(center.x());
  request->area.center_y = static_cast<float>(center.y());
  request->area.radius = static_cast<float>(radius);
  for (const auto & cell : cells_) {
    request->cached_ids.push_back(cell.first);
  }
  return request;
}

bool DifferentialMap::apply(const Service::Response & response)
{
  bool changed = false;
  for (const std::string & id : response.ids_to_remove) {
    changed |= cells_.erase(id) > 0;
  }
  for (const auto & cell : response.new_pointcloud_with_ids) {
    amcl_3d::PointCloud::Ptr points(new amcl_3d::PointCloud);
    pcl::fromROSMsg(cell.pointcloud, *points);
    std::vector<int> kept;
    pcl::removeNaNFromPointCloud(*points, *points, kept);
    cells_[cell.cell_id] = points;
    changed = true;
  }
  return changed;
}

amcl_3d::PointCloud::Ptr DifferentialMap::merged() const
{
  amcl_3d::PointCloud::Ptr map(new amcl_3d::PointCloud);
  size_t size = 0;
  for (const auto & cell : cells_) {
    size += cell.second->size();
  }
  map->reserve(size);
  for (const auto & cell : cells_) {
    *map += *cell.second;
  }
  return map;
}

}  // namespace autoware_amcl_3d

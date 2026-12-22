#include "amcl_3d_mapping/tile_map.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "amcl_3d_core/pcd_io.hpp"

namespace amcl_3d
{
namespace mapping
{
TileMap::TileMap(const std::string & directory) : directory_(directory)
{
  const std::string path = directory + "/pointcloud_map_metadata.yaml";
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot read " + path);
  }
  // "key: value" lines: x_resolution, y_resolution, and "<name>: [x, y]" per tile
  double x_resolution = 0.0;
  double y_resolution = 0.0;
  std::string line;
  while (std::getline(in, line)) {
    const auto colon = line.find(':');
    if (colon == std::string::npos || line[0] == '#') {
      continue;
    }
    const std::string key = line.substr(0, colon);
    std::string value = line.substr(colon + 1);
    if (key == "x_resolution") {
      x_resolution = std::stod(value);
    } else if (key == "y_resolution") {
      y_resolution = std::stod(value);
    } else {
      std::replace(value.begin(), value.end(), '[', ' ');
      std::replace(value.begin(), value.end(), ']', ' ');
      std::replace(value.begin(), value.end(), ',', ' ');
      std::istringstream stream(value);
      Tile tile;
      tile.name = key;
      if (!(stream >> tile.corner.x() >> tile.corner.y())) {
        throw std::runtime_error("unexpected line in " + path + ": " + line);
      }
      tiles_.push_back(tile);
    }
  }
  if (!(x_resolution > 0.0) || x_resolution != y_resolution) {
    throw std::runtime_error("square tiles expected (x_resolution, y_resolution): " + path);
  }
  tile_size_ = x_resolution;
}

std::vector<size_t> TileMap::tilesNear(const Eigen::Vector2d & xy, double radius) const
{
  std::vector<size_t> near;
  for (size_t i = 0; i < tiles_.size(); ++i) {
    const Eigen::Vector2d lower = tiles_[i].corner;
    const Eigen::Vector2d nearest =
      xy.cwiseMax(lower).cwiseMin(lower + Eigen::Vector2d::Constant(tile_size_));
    if ((nearest - xy).norm() <= radius) {
      near.push_back(i);
    }
  }
  return near;
}

std::vector<Eigen::Vector3d> TileMap::read(size_t tile) const { return readPcd(path(tile)); }

std::string TileMap::path(size_t tile) const
{
  return directory_ + "/pointcloud_map.pcd/" + tiles_.at(tile).name;
}

}  // namespace mapping
}  // namespace amcl_3d

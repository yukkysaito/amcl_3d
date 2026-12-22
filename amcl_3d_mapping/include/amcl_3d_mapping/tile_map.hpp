// Autoware's divided point cloud map: tiles <map>/pointcloud_map.pcd/<name>.pcd of a square
// grid, listed with their lower-left corners in <map>/pointcloud_map_metadata.yaml.
#pragma once

#include <Eigen/Core>
#include <string>
#include <vector>

namespace amcl_3d
{
namespace mapping
{

/// The tiles of a divided map, read from its metadata.
class TileMap
{
public:
  struct Tile
  {
    std::string name;                                  // file name under pointcloud_map.pcd
    Eigen::Vector2d corner = Eigen::Vector2d::Zero();  // lower-left [m]
  };

  /// Reads <directory>/pointcloud_map_metadata.yaml. Throws std::runtime_error.
  explicit TileMap(const std::string & directory);

  const std::string & directory() const { return directory_; }
  double tileSize() const { return tile_size_; }
  const std::vector<Tile> & tiles() const { return tiles_; }
  /// Indices of the tiles whose square lies within `radius` of `xy` (horizontally).
  std::vector<size_t> tilesNear(const Eigen::Vector2d & xy, double radius) const;
  /// Points of a tile (absolute coordinates). Throws std::runtime_error.
  std::vector<Eigen::Vector3d> read(size_t tile) const;
  std::string path(size_t tile) const;

private:
  std::string directory_;
  double tile_size_ = 0.0;
  std::vector<Tile> tiles_;
};

}  // namespace mapping
}  // namespace amcl_3d

#pragma once

#include <Eigen/Geometry>
#include <string>
#include <vector>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// A map split into PCD files (tiles) in one directory, in the global frame, of which only those
/// around a position are loaded: a large map need not fit in memory as one likelihood field.
class MapTiles
{
public:
  struct Tile
  {
    std::string path;
    Eigen::AlignedBox2d bounds;  // x, y
  };

  /// Reads the bounds of the tiles in `directory`: from `metadata` if given, a file with
  /// "x_resolution: <m>", "y_resolution: <m>" and one "<file>: [<min x>, <min y>]" per tile (e.g.
  /// Autoware's pointcloud_map_metadata.yaml), else from the points of every .pcd file (each read
  /// once). Throws std::runtime_error if unreadable or empty.
  MapTiles(const std::string & directory, const std::string & metadata);

  /// The tiles whose bounds come within `radius` of `center` (x, y).
  std::vector<Tile> near(const Eigen::Vector2d & center, double radius) const;

  /// The points of `tiles`, merged. Throws std::runtime_error if a file cannot be read.
  static PointCloud::Ptr load(const std::vector<Tile> & tiles);

  const std::vector<Tile> & tiles() const { return tiles_; }

private:
  std::vector<Tile> tiles_;
};

}  // namespace amcl_3d

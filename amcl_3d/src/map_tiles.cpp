#include "amcl_3d/map_tiles.hpp"

#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace amcl_3d
{
namespace
{
std::string trim(const std::string & text)
{
  const auto begin = text.find_first_not_of(" \t\r");
  const auto end = text.find_last_not_of(" \t\r");
  return begin == std::string::npos ? "" : text.substr(begin, end - begin + 1);
}

PointCloud::Ptr readTile(const std::string & path)
{
  PointCloud::Ptr points(new PointCloud);
  if (pcl::io::loadPCDFile(path, *points) != 0) {
    throw std::runtime_error("cannot read the map tile " + path);
  }
  return points;
}

/// "x_resolution: 20", "<file>: [91080, 43320] # comment"
std::vector<MapTiles::Tile> readMetadata(const std::string & directory, const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot read the map tile metadata " + path);
  }
  double x_resolution = 0.0;
  double y_resolution = 0.0;
  std::vector<std::pair<std::string, Eigen::Vector2d>> corners;
  std::string line;
  while (std::getline(in, line)) {
    line = trim(line.substr(0, line.find('#')));
    const auto colon = line.find(':');
    if (line.empty() || colon == std::string::npos) {
      continue;
    }
    const std::string key = trim(line.substr(0, colon));
    std::string value = trim(line.substr(colon + 1));
    if (key == "x_resolution") {
      x_resolution = std::stod(value);
    } else if (key == "y_resolution") {
      y_resolution = std::stod(value);
    } else if (value.size() > 2 && value.front() == '[' && value.back() == ']') {
      std::replace(value.begin(), value.end(), ',', ' ');
      std::istringstream numbers(value.substr(1, value.size() - 2));
      Eigen::Vector2d corner;
      if (!(numbers >> corner.x() >> corner.y())) {
        throw std::runtime_error("bad tile entry in " + path + ": " + line);
      }
      corners.emplace_back(key, corner);
    }
  }
  if (!(x_resolution > 0.0 && y_resolution > 0.0)) {
    throw std::runtime_error("no positive x_resolution and y_resolution in " + path);
  }
  std::vector<MapTiles::Tile> tiles;
  for (const auto & [file, corner] : corners) {
    tiles.push_back(
      {directory + "/" + file,
       Eigen::AlignedBox2d(corner, corner + Eigen::Vector2d(x_resolution, y_resolution))});
  }
  return tiles;
}

std::vector<MapTiles::Tile> scanTiles(const std::string & directory)
{
  std::vector<MapTiles::Tile> tiles;
  for (const auto & entry : std::filesystem::directory_iterator(directory)) {
    if (entry.path().extension() != ".pcd") {
      continue;
    }
    MapTiles::Tile tile{entry.path().string(), Eigen::AlignedBox2d()};
    const PointCloud::Ptr points = readTile(tile.path);  // alive through the loop
    for (const auto & point : *points) {
      tile.bounds.extend(Eigen::Vector2d(point.x, point.y));
    }
    if (!tile.bounds.isEmpty()) {
      tiles.push_back(std::move(tile));
    }
  }
  std::sort(
    tiles.begin(), tiles.end(), [](const auto & a, const auto & b) { return a.path < b.path; });
  return tiles;
}
}  // namespace

MapTiles::MapTiles(const std::string & directory, const std::string & metadata)
: tiles_(metadata.empty() ? scanTiles(directory) : readMetadata(directory, metadata))
{
  if (tiles_.empty()) {
    throw std::runtime_error("no map tiles in " + directory);
  }
}

std::vector<MapTiles::Tile> MapTiles::near(const Eigen::Vector2d & center, double radius) const
{
  std::vector<Tile> near;
  for (const Tile & tile : tiles_) {
    if (tile.bounds.squaredExteriorDistance(center) <= radius * radius) {
      near.push_back(tile);
    }
  }
  return near;
}

PointCloud::Ptr MapTiles::load(const std::vector<Tile> & tiles)
{
  PointCloud::Ptr map(new PointCloud);
  for (const Tile & tile : tiles) {
    *map += *readTile(tile.path);
  }
  return map;
}

}  // namespace amcl_3d

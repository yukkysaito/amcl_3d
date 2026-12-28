// How sharp a map is, without a ground truth: the thickness of its surfaces.
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace amcl_3d
{
namespace mapping
{
/// The map's points in voxels; a voxel whose points lie on a plane is a surface, and its thickness
/// is the spread of its points along the plane's normal (the upper minus the lower percentile of
/// their distances to the plane). A wall seen from poses that disagree is thicker: walls measure
/// the error across them (horizontal), the ground the error in height. With the points of several
/// sources (drives), each one's surfaces are measured alone too, and where two of them saw the same
/// surface, the distance between their two planes (along the voxel's normal) is their offset.
struct MapQualityParams
{
  double voxel_size = 1.0;         // [m]
  size_t min_point_num = 20;       // in a voxel; and of a source, for its own plane
  double max_flatness = 0.3;       // the smallest over the middle eigenvalue (a plane: small)
  double min_extent = 0.15;        // [m] the plane's spread in its narrower direction (not a pole)
  double max_wall_normal_z = 0.2;  // |normal z| below: a wall
  double min_ground_normal_z = 0.9;  // |normal z| above: the ground (or a ceiling)
  double lower = 0.05;               // the percentiles of the thickness
  double upper = 0.95;
};

/// Per surface voxel, in the order the voxels were measured.
struct SurfaceValues
{
  std::vector<float> walls;   // [m]
  std::vector<float> ground;  // [m]
  void append(const SurfaceValues & other);
};

struct MapQuality
{
  explicit MapQuality(size_t source_num = 1);
  size_t sourceNum() const { return source_thickness.size(); }
  /// The index of a pair of sources a < b in pair_offset.
  size_t pairIndex(size_t a, size_t b) const;
  void append(const MapQuality & other);

  SurfaceValues thickness;                      // all the sources' points together
  std::vector<SurfaceValues> source_thickness;  // each source's points alone
  std::vector<SurfaceValues> pair_offset;       // between two sources' planes in the same voxel
};

/// Measures the voxels of `points` (`sources[i]` < quality->sourceNum(): the source of point i;
/// empty: all of source 0) into `quality`. A voxel's points must all be in one call: a map is
/// measured block by block, each block a whole number of voxels.
void measureMapQuality(
  const std::vector<Eigen::Vector3f> & points, const std::vector<uint16_t> & sources,
  const MapQualityParams & params, size_t thread_num, MapQuality * quality);

/// A distribution of values: their number, median and 90th percentile (0 when empty).
struct ValueSummary
{
  size_t num = 0;
  double median = 0.0;
  double p90 = 0.0;
};
ValueSummary summarize(std::vector<float> values);

}  // namespace mapping
}  // namespace amcl_3d

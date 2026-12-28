#include "amcl_3d_mapping/map_quality.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

#include "amcl_3d_mapping/voxel_key.hpp"
#include "parallel_for.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace
{
enum class Surface
{
  kNone,
  kWall,
  kGround
};

struct Plane
{
  Surface surface = Surface::kNone;
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
};

/// The plane of points[indices], if they lie on one.
Plane fitPlane(
  const std::vector<Eigen::Vector3f> & points, const std::vector<uint32_t> & indices,
  const MapQualityParams & params)
{
  Plane plane;
  if (indices.size() < params.min_point_num) {
    return plane;
  }
  for (const uint32_t i : indices) {
    plane.mean += points[i].cast<double>();
  }
  plane.mean /= static_cast<double>(indices.size());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const uint32_t i : indices) {
    const Eigen::Vector3d d = points[i].cast<double>() - plane.mean;
    covariance += d * d.transpose();
  }
  covariance /= static_cast<double>(indices.size());
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance);
  const Eigen::Vector3d & values = eigen.eigenvalues();  // ascending
  if (
    eigen.info() != Eigen::Success || values(1) < params.min_extent * params.min_extent ||
    values(0) > params.max_flatness * values(1)) {
    return plane;
  }
  plane.normal = eigen.eigenvectors().col(0);
  const double z = std::abs(plane.normal.z());
  plane.surface = z < params.max_wall_normal_z     ? Surface::kWall
                  : z > params.min_ground_normal_z ? Surface::kGround
                                                   : Surface::kNone;
  return plane;
}

/// The upper minus the lower percentile of the points' distances to the plane.
float thickness(
  const std::vector<Eigen::Vector3f> & points, const std::vector<uint32_t> & indices,
  const Plane & plane, const MapQualityParams & params)
{
  std::vector<double> distances;
  distances.reserve(indices.size());
  for (const uint32_t i : indices) {
    distances.push_back(plane.normal.dot(points[i].cast<double>() - plane.mean));
  }
  auto at = [&](double fraction) {
    const size_t k = std::min(
      distances.size() - 1, static_cast<size_t>(std::lround(fraction * (distances.size() - 1))));
    std::nth_element(distances.begin(), distances.begin() + k, distances.end());
    return distances[k];
  };
  const double lower = at(params.lower);
  return static_cast<float>(at(params.upper) - lower);
}

void add(SurfaceValues * values, Surface surface, float value)
{
  if (surface == Surface::kWall) {
    values->walls.push_back(value);
  } else if (surface == Surface::kGround) {
    values->ground.push_back(value);
  }
}
}  // namespace

void SurfaceValues::append(const SurfaceValues & other)
{
  walls.insert(walls.end(), other.walls.begin(), other.walls.end());
  ground.insert(ground.end(), other.ground.begin(), other.ground.end());
}

MapQuality::MapQuality(size_t source_num)
: source_thickness(source_num), pair_offset(source_num * (source_num - 1) / 2)
{
  if (source_num == 0) {
    throw std::invalid_argument("MapQuality: no source");
  }
}

size_t MapQuality::pairIndex(size_t a, size_t b) const
{
  const size_t n = sourceNum();
  if (!(a < b && b < n)) {
    throw std::out_of_range("MapQuality::pairIndex");
  }
  return a * n - a * (a + 1) / 2 + (b - a - 1);
}

void MapQuality::append(const MapQuality & other)
{
  if (other.sourceNum() != sourceNum()) {
    throw std::invalid_argument("MapQuality::append: different source numbers");
  }
  thickness.append(other.thickness);
  for (size_t s = 0; s < sourceNum(); ++s) {
    source_thickness[s].append(other.source_thickness[s]);
  }
  for (size_t p = 0; p < pair_offset.size(); ++p) {
    pair_offset[p].append(other.pair_offset[p]);
  }
}

void measureMapQuality(
  const std::vector<Eigen::Vector3f> & points, const std::vector<uint16_t> & sources,
  const MapQualityParams & params, size_t thread_num, MapQuality * quality)
{
  if (!sources.empty() && sources.size() != points.size()) {
    throw std::invalid_argument("measureMapQuality: a source per point");
  }
  const size_t source_num = quality->sourceNum();
  std::unordered_map<Eigen::Vector3i, std::vector<uint32_t>, VoxelKeyHash> voxels;
  for (size_t i = 0; i < points.size(); ++i) {
    if (!sources.empty() && sources[i] >= source_num) {
      throw std::invalid_argument("measureMapQuality: a source out of range");
    }
    const Eigen::Vector3i key =
      (points[i].cast<double>() / params.voxel_size).array().floor().cast<int>();
    voxels[key].push_back(static_cast<uint32_t>(i));
  }
  // in a fixed order: the values do not depend on the hash table's
  std::vector<std::pair<Eigen::Vector3i, const std::vector<uint32_t> *>> list;
  list.reserve(voxels.size());
  for (const auto & [key, indices] : voxels) {
    if (indices.size() >= params.min_point_num) {
      list.emplace_back(key, &indices);
    }
  }
  std::sort(list.begin(), list.end(), [](const auto & a, const auto & b) {
    return std::lexicographical_compare(
      a.first.data(), a.first.data() + 3, b.first.data(), b.first.data() + 3);
  });
  // per voxel, its values: (where, its index, the surface, the value), few
  enum class Kind
  {
    kAll,
    kSource,
    kPair
  };
  struct Value
  {
    Kind kind;
    size_t index;
    Surface surface;
    float value;
  };
  std::vector<std::vector<Value>> results(list.size());
  parallelFor(static_cast<int64_t>(list.size()), thread_num, [&](int64_t v) {
    const std::vector<uint32_t> & indices = *list[v].second;
    std::vector<Value> & result = results[v];
    const Plane plane = fitPlane(points, indices, params);
    if (plane.surface == Surface::kNone) {
      return;
    }
    const float all = thickness(points, indices, plane, params);
    result.push_back({Kind::kAll, 0, plane.surface, all});
    if (sources.empty()) {
      result.push_back({Kind::kSource, 0, plane.surface, all});
      return;
    }
    std::vector<std::vector<uint32_t>> by_source(source_num);
    for (const uint32_t i : indices) {
      by_source[sources[i]].push_back(i);
    }
    std::vector<size_t> seen;  // the sources with a plane of the voxel's kind
    std::vector<Plane> planes(source_num);
    for (size_t s = 0; s < source_num; ++s) {
      if (by_source[s].size() == indices.size()) {  // the only source
        result.push_back({Kind::kSource, s, plane.surface, all});
        return;
      }
      planes[s] = fitPlane(points, by_source[s], params);
      if (planes[s].surface == plane.surface) {
        seen.push_back(s);
        result.push_back(
          {Kind::kSource, s, plane.surface, thickness(points, by_source[s], planes[s], params)});
      }
    }
    for (size_t i = 0; i < seen.size(); ++i) {
      for (size_t j = i + 1; j < seen.size(); ++j) {
        const double offset =
          std::abs(plane.normal.dot(planes[seen[i]].mean - planes[seen[j]].mean));
        result.push_back(
          {Kind::kPair, quality->pairIndex(seen[i], seen[j]), plane.surface,
           static_cast<float>(offset)});
      }
    }
  });
  for (const auto & result : results) {
    for (const Value & v : result) {
      SurfaceValues * values = v.kind == Kind::kAll      ? &quality->thickness
                               : v.kind == Kind::kSource ? &quality->source_thickness[v.index]
                                                         : &quality->pair_offset[v.index];
      add(values, v.surface, v.value);
    }
  }
}

ValueSummary summarize(std::vector<float> values)
{
  ValueSummary summary;
  summary.num = values.size();
  if (values.empty()) {
    return summary;
  }
  auto at = [&](double fraction) {
    const size_t k = static_cast<size_t>(std::lround(fraction * (values.size() - 1)));
    std::nth_element(values.begin(), values.begin() + k, values.end());
    return static_cast<double>(values[k]);
  };
  summary.median = at(0.5);
  summary.p90 = at(0.9);
  return summary;
}

}  // namespace mapping
}  // namespace amcl_3d

#include "amcl_3d_core/map/gaussian_voxel_map.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <stdexcept>
#include <unordered_map>

namespace amcl_3d
{
namespace
{
/// Voxel coordinates are kept within +-kGridLimit (e.g. +-1e6 km at 1 m, enough for UTM).
constexpr double kGridLimit = 1 << 30;

struct CoordinateHash
{
  size_t operator()(const Eigen::Vector3i & key) const
  {
    // large primes (Teschner et al., 2003)
    return static_cast<size_t>(key.x()) * 73856093u ^ static_cast<size_t>(key.y()) * 19349663u ^
           static_cast<size_t>(key.z()) * 83492791u;
  }
};

using LocalPoints = std::vector<Eigen::Vector3f>;  // relative to the corner of their voxel

/// Splits the points [begin, end) of a voxel (corner relative to the root voxel's) into
/// distributions, see GaussianVoxelMap.
class Splitter
{
public:
  Splitter(const GaussianVoxelMap::Params & params, std::vector<GaussianVoxelMap::Voxel> & voxels)
  : params_(params), voxels_(voxels)
  {
  }

  void split(
    const Eigen::Vector3d & root_corner, LocalPoints::iterator begin, LocalPoints::iterator end,
    const Eigen::Vector3f & corner, float size)
  {
    const auto count = static_cast<size_t>(end - begin);
    if (count < params_.min_point_num) {
      return;
    }
    // moments relative to the voxel corner: accurate in large map coordinates
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d sum_outer = Eigen::Matrix3d::Zero();
    for (auto it = begin; it != end; ++it) {
      const Eigen::Vector3d local = (*it - corner).cast<double>();
      sum += local;
      sum_outer += local * local.transpose();
    }
    const double n = static_cast<double>(count);
    const Eigen::Vector3d local_mean = sum / n;
    GaussianVoxelMap::Voxel voxel;
    voxel.corner = root_corner + corner.cast<double>();
    voxel.size = size;
    voxel.mean = voxel.corner + local_mean;
    voxel.covariance = sum_outer / n - local_mean * local_mean.transpose();
    voxel.point_num = count;

    const float half = size / 2.0f;
    if (half < params_.min_resolution * (1.0 - 1e-6) || isOneSurface(voxel.covariance)) {
      voxels_.push_back(voxel);
      return;
    }
    // octants: partition by x, then each half by y, then each quarter by z
    const Eigen::Vector3f middle = corner + Eigen::Vector3f::Constant(half);
    std::array<LocalPoints::iterator, 9> bounds;
    bounds[0] = begin;
    bounds[8] = end;
    bounds[4] = std::partition(begin, end, [&](const auto & p) { return p.x() < middle.x(); });
    for (int i = 0; i < 8; i += 4) {
      bounds[i + 2] = std::partition(
        bounds[i], bounds[i + 4], [&](const auto & p) { return p.y() < middle.y(); });
    }
    for (int i = 0; i < 8; i += 2) {
      bounds[i + 1] = std::partition(
        bounds[i], bounds[i + 2], [&](const auto & p) { return p.z() < middle.z(); });
    }
    size_t kept = 0;
    for (int i = 0; i < 8; ++i) {
      const auto child_count = static_cast<size_t>(bounds[i + 1] - bounds[i]);
      kept += child_count >= params_.min_point_num ? child_count : 0;
    }
    if (2 * kept < count) {
      // too sparse to split: most points would be dropped with the small octants
      voxels_.push_back(voxel);
      return;
    }
    for (int i = 0; i < 8; ++i) {
      // bit 2: x, bit 1: y, bit 0: z (the partition order above)
      const Eigen::Vector3f offset(
        (i & 4) != 0 ? half : 0.0f, (i & 2) != 0 ? half : 0.0f, (i & 1) != 0 ? half : 0.0f);
      split(root_corner, bounds[i], bounds[i + 1], corner + offset, half);
    }
  }

private:
  bool isOneSurface(const Eigen::Matrix3d & covariance) const
  {
    const Eigen::Vector3d l =
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(covariance, Eigen::EigenvaluesOnly)
        .eigenvalues();  // increasing
    return l(0) <= params_.max_flatness * l(1) || l(1) <= params_.max_flatness * l(2);
  }

  const GaussianVoxelMap::Params & params_;
  std::vector<GaussianVoxelMap::Voxel> & voxels_;
};
}  // namespace

void GaussianVoxelMap::validate(const Params & params)
{
  if (
    !(params.resolution > 0.0) || !(params.min_resolution >= 0.0) || params.min_point_num == 0 ||
    !(params.max_flatness >= 0.0)) {
    throw std::invalid_argument(
      "GaussianVoxelMap: resolution and min_point_num must be positive, min_resolution and "
      "max_flatness not negative");
  }
  if (params.min_resolution == 0.0) {
    return;  // no split
  }
  const double levels = std::log2(params.resolution / params.min_resolution);
  if (levels < -1e-6 || std::abs(levels - std::round(levels)) > 1e-6) {
    throw std::invalid_argument("GaussianVoxelMap: min_resolution must be resolution / 2^n");
  }
}

GaussianVoxelMap::GaussianVoxelMap(const PointCloud & cloud, const Params & params)
: params_(params)
{
  validate(params_);
  if (params_.min_resolution == 0.0) {
    params_.min_resolution = params_.resolution;
  }
  std::unordered_map<Eigen::Vector3i, LocalPoints, CoordinateHash> roots;
  for (const auto & p : cloud) {
    const Eigen::Vector3d point(p.x, p.y, p.z);
    if (!point.allFinite()) {
      continue;
    }
    const Eigen::Vector3d scaled = (point / params_.resolution).array().floor();
    if (!(scaled.cwiseAbs().maxCoeff() < kGridLimit)) {
      throw std::invalid_argument("GaussianVoxelMap: the map exceeds the grid range");
    }
    const Eigen::Vector3i coordinate = scaled.cast<int>();
    roots[coordinate].push_back(
      (point - coordinate.cast<double>() * params_.resolution).cast<float>());
  }
  // in coordinate order: the same map whatever the order of the cloud
  std::map<std::array<int, 3>, LocalPoints *> ordered;
  for (auto & [coordinate, points] : roots) {
    ordered.emplace(std::array<int, 3>{coordinate.x(), coordinate.y(), coordinate.z()}, &points);
  }
  Splitter splitter(params_, voxels_);
  for (auto & [coordinate, points] : ordered) {
    const Eigen::Vector3d corner =
      Eigen::Vector3d(coordinate[0], coordinate[1], coordinate[2]) * params_.resolution;
    splitter.split(
      corner, points->begin(), points->end(), Eigen::Vector3f::Zero(),
      static_cast<float>(params_.resolution));
    LocalPoints().swap(*points);
  }
  if (voxels_.empty()) {
    throw std::invalid_argument("GaussianVoxelMap: no voxel has min_point_num points");
  }
}

std::string GaussianVoxelMap::description() const
{
  std::map<double, size_t, std::greater<double>> sizes;
  for (const auto & voxel : voxels_) {
    ++sizes[voxel.size];
  }
  std::string text = "Gaussian voxels: ";
  char part[64];
  bool first = true;
  for (const auto & [size, count] : sizes) {
    std::snprintf(part, sizeof(part), "%s%.2f m x %zu", first ? "" : ", ", size, count);
    text += part;
    first = false;
  }
  return text;
}

}  // namespace amcl_3d

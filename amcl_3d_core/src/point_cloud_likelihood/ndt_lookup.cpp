#include "point_cloud_likelihood/ndt_lookup.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace amcl_3d
{
namespace
{
constexpr size_t kMinSlotNum = 16;

bool inGrid(const Eigen::Vector3d & cell)
{
  // also rejects NaN
  return cell.cwiseAbs().maxCoeff() < static_cast<double>(ndt::kCellLimit);
}

uint64_t packCell(const Eigen::Vector3d & cell)
{
  return ndt::packCell(
    static_cast<int64_t>(cell.x()), static_cast<int64_t>(cell.y()), static_cast<int64_t>(cell.z()));
}

void requireInGrid(const Eigen::Vector3d & cell)
{
  if (!inGrid(cell)) {
    throw std::invalid_argument(
      "NdtLikelihood: the map extends beyond the lookup grid (2^20 cells from its center)");
  }
}

/// Morton (z-order) code of a packed cell: nearby cells get nearby codes.
uint64_t mortonCode(uint64_t packed)
{
  uint64_t code = 0;
  for (int bit = 0; bit < ndt::kCellBits; ++bit) {
    for (int axis = 0; axis < 3; ++axis) {
      const uint64_t value = packed >> ((2 - axis) * ndt::kCellBits);
      code |= ((value >> bit) & 1u) << (3 * bit + (2 - axis));
    }
  }
  return code;
}

/// The center of the voxels' bounding box, on a cell corner.
Eigen::Vector3d centerOf(const std::vector<GaussianVoxelMap::Voxel> & voxels, double cell_size)
{
  Eigen::Vector3d low = voxels.front().corner;
  Eigen::Vector3d high = low;
  for (const auto & voxel : voxels) {
    low = low.cwiseMin(voxel.corner);
    high = high.cwiseMax(voxel.corner);
  }
  return (0.5 * (low + high) / cell_size).array().floor().matrix() * cell_size;
}
}  // namespace

NdtLookup::NdtLookup(const GaussianVoxelMap & map, double sigma, double max_mahalanobis_distance)
{
  const auto & voxels = map.voxels();
  cell_size_ = std::max(map.params().min_resolution, map.params().resolution / 2.0);
  origin_ = centerOf(voxels, cell_size_);

  // spatial order (Morton code of the cell of the mean): the candidates of a cell lie close
  std::vector<std::pair<uint64_t, uint32_t>> order;
  order.reserve(voxels.size());
  for (size_t v = 0; v < voxels.size(); ++v) {
    const Eigen::Vector3d cell = ((voxels[v].mean - origin_) / cell_size_).array().floor();
    requireInGrid(cell);
    order.emplace_back(mortonCode(packCell(cell)), static_cast<uint32_t>(v));
  }
  std::sort(order.begin(), order.end());

  // (cell, distribution) for each cell that the distribution's ellipsoid of the clipping may
  // meet (bounding box, then the slab of each principal axis), within its grown voxel
  const Eigen::Matrix3d noise = sigma * sigma * Eigen::Matrix3d::Identity();
  const double k = max_mahalanobis_distance;
  const double margin = k * sigma;
  const double half_cell = cell_size_ / 2.0;
  std::vector<std::pair<uint64_t, uint32_t>> entries;
  distributions_.reserve(voxels.size());
  for (const auto & [code, v] : order) {
    const auto & voxel = voxels[v];
    const Eigen::Matrix3d covariance = voxel.covariance + noise;
    const Eigen::Matrix3d w =
      Eigen::LLT<Eigen::Matrix3d>(covariance).solve(Eigen::Matrix3d::Identity());
    const Eigen::Vector3d mean = voxel.mean - origin_;
    const auto d = static_cast<uint32_t>(distributions_.size());
    distributions_.push_back(ndt::Distribution{
      {static_cast<float>(mean.x()), static_cast<float>(mean.y()), static_cast<float>(mean.z())},
      {static_cast<float>(w(0, 0)), static_cast<float>(w(0, 1)), static_cast<float>(w(0, 2)),
       static_cast<float>(w(1, 1)), static_cast<float>(w(1, 2)), static_cast<float>(w(2, 2))}});

    const Eigen::Vector3d grown_low = voxel.corner - origin_ - Eigen::Vector3d::Constant(margin);
    const Eigen::Vector3d grown_high =
      grown_low + Eigen::Vector3d::Constant(voxel.size + 2 * margin);
    const Eigen::Vector3d reach = k * covariance.diagonal().cwiseSqrt();
    const Eigen::Vector3d low = ((mean - reach).cwiseMax(grown_low) / cell_size_).array().floor();
    const Eigen::Vector3d high = ((mean + reach).cwiseMin(grown_high) / cell_size_).array().floor();
    requireInGrid(low);
    requireInGrid(high);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> axes(covariance);
    for (int64_t x = low.x(); x <= high.x(); ++x) {
      for (int64_t y = low.y(); y <= high.y(); ++y) {
        for (int64_t z = low.z(); z <= high.z(); ++z) {
          const Eigen::Vector3d center =
            Eigen::Vector3d(x, y, z) * cell_size_ + Eigen::Vector3d::Constant(half_cell);
          bool meets = true;
          for (int a = 0; a < 3 && meets; ++a) {
            const Eigen::Vector3d axis = axes.eigenvectors().col(a);
            meets = std::abs(axis.dot(center - mean)) <=
                    half_cell * axis.cwiseAbs().sum() + k * std::sqrt(axes.eigenvalues()(a));
          }
          if (meets) {
            entries.emplace_back(ndt::packCell(x, y, z), d);
          }
        }
      }
    }
  }
  if (entries.size() > std::numeric_limits<uint32_t>::max()) {
    throw std::invalid_argument(
      "NdtLikelihood: the lookup exceeds 2^32 entries (sigma too large for the voxels?)");
  }
  std::sort(entries.begin(), entries.end());

  // one slot per cell, the table at most half full
  for (size_t i = 0; i < entries.size(); ++i) {
    cell_num_ += i == 0 || entries[i].first != entries[i - 1].first ? 1 : 0;
  }
  size_t slot_num = kMinSlotNum;
  while (slot_num < 2 * cell_num_) {
    slot_num *= 2;
  }
  slots_.assign(slot_num, ndt::Slot{ndt::kEmptyKey, 0, 0});
  candidates_.resize(entries.size());
  for (size_t begin = 0; begin < entries.size();) {
    size_t end = begin;
    while (end < entries.size() && entries[end].first == entries[begin].first) {
      candidates_[end] = entries[end].second;
      ++end;
    }
    uint64_t slot = ndt::slotIndex(entries[begin].first, slot_num - 1);
    while (slots_[slot].key != ndt::kEmptyKey) {
      slot = (slot + 1) & (slot_num - 1);
    }
    slots_[slot] = ndt::Slot{
      entries[begin].first, static_cast<uint32_t>(begin), static_cast<uint32_t>(end - begin)};
    begin = end;
  }
}

uint64_t NdtLookup::cellKey(const Eigen::Vector3d & local) const
{
  const Eigen::Vector3d cell = (local / cell_size_).array().floor();
  return inGrid(cell) ? packCell(cell) : ndt::kEmptyKey;
}

ndt::Table NdtLookup::table() const
{
  return ndt::Table{distributions_.data(), candidates_.data(), slots_.data(), slots_.size() - 1};
}

float NdtLookup::score(const Eigen::Vector3d & local, float clip) const
{
  return ndt::score(
    table(), cellKey(local), static_cast<float>(local.x()), static_cast<float>(local.y()),
    static_cast<float>(local.z()), clip);
}

size_t NdtLookup::memoryBytes() const
{
  return distributions_.size() * sizeof(ndt::Distribution) + candidates_.size() * sizeof(uint32_t) +
         slots_.size() * sizeof(ndt::Slot);
}

}  // namespace amcl_3d

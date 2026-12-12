#include "amcl_3d_core/global_search/multi_resolution_voxel_map.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace amcl_3d
{
namespace
{
constexpr int kIndexBits = 21;
constexpr int kIndexOffset = 1 << (kIndexBits - 1);

/// floor(a / 2^k) for negative a too.
int floorShift(int a, size_t k) { return a >> static_cast<int>(k); }
}  // namespace

// ---- VoxelSet

uint64_t MultiResolutionVoxelMap::VoxelSet::key(const Eigen::Vector3i & index)
{
  const auto field = [](int value) {
    return static_cast<uint64_t>(value + kIndexOffset) & ((uint64_t{1} << kIndexBits) - 1);
  };
  return (field(index.x()) << (2 * kIndexBits)) | (field(index.y()) << kIndexBits) |
         field(index.z());
}

namespace
{
size_t slotOf(uint64_t key, size_t mask)
{
  // splitmix64 finalizer: neighboring voxels spread over the table
  key ^= key >> 30;
  key *= 0xbf58476d1ce4e5b9ULL;
  key ^= key >> 27;
  key *= 0x94d049bb133111ebULL;
  key ^= key >> 31;
  return static_cast<size_t>(key) & mask;
}
}  // namespace

void MultiResolutionVoxelMap::VoxelSet::reserve(size_t size)
{
  size_t capacity = 16;
  while (capacity < 2 * size) {
    capacity *= 2;
  }
  if (capacity <= slots_.size()) {
    return;
  }
  std::vector<uint64_t> old = std::move(slots_);
  slots_.assign(capacity, kEmpty);
  size_ = 0;
  for (const uint64_t k : old) {
    if (k != kEmpty) {
      size_t slot = slotOf(k, slots_.size() - 1);
      while (slots_[slot] != kEmpty) {
        slot = (slot + 1) & (slots_.size() - 1);
      }
      slots_[slot] = k;
      ++size_;
    }
  }
}

void MultiResolutionVoxelMap::VoxelSet::grow() { reserve(slots_.empty() ? 8 : slots_.size()); }

void MultiResolutionVoxelMap::VoxelSet::insert(const Eigen::Vector3i & index)
{
  if (2 * (size_ + 1) > slots_.size()) {
    grow();
  }
  const uint64_t k = key(index);
  const size_t mask = slots_.size() - 1;
  for (size_t slot = slotOf(k, mask);; slot = (slot + 1) & mask) {
    if (slots_[slot] == k) {
      return;
    }
    if (slots_[slot] == kEmpty) {
      slots_[slot] = k;
      ++size_;
      return;
    }
  }
}

bool MultiResolutionVoxelMap::VoxelSet::contains(const Eigen::Vector3i & index) const
{
  if (slots_.empty()) {
    return false;
  }
  const uint64_t k = key(index);
  const size_t mask = slots_.size() - 1;
  for (size_t slot = slotOf(k, mask);; slot = (slot + 1) & mask) {
    if (slots_[slot] == k) {
      return true;
    }
    if (slots_[slot] == kEmpty) {
      return false;
    }
  }
}

// ---- MultiResolutionVoxelMap

MultiResolutionVoxelMap::MultiResolutionVoxelMap(const PointCloud & map, const Params & params)
: params_(params)
{
  if (map.empty()) {
    throw std::invalid_argument("MultiResolutionVoxelMap: empty map");
  }
  if (!(params_.resolution > 0.0) || params_.level_num == 0) {
    throw std::invalid_argument(
      "MultiResolutionVoxelMap: resolution and level_num must be positive");
  }
  levels_.resize(params_.level_num);
  VoxelSet & base = levels_[0];
  base.reserve(map.size() / 4);
  min_index_.setConstant(std::numeric_limits<int>::max());
  max_index_.setConstant(std::numeric_limits<int>::min());
  std::vector<Eigen::Vector3i> voxels;
  for (const auto & p : map) {
    const Eigen::Vector3i v = index(Eigen::Vector3d(p.x, p.y, p.z));
    const size_t before = base.size();
    base.insert(v);
    if (base.size() > before) {
      voxels.push_back(v);
      min_index_ = min_index_.cwiseMin(v);
      max_index_ = max_index_.cwiseMax(v);
    }
  }
  if (
    std::abs(min_index_.minCoeff()) >= kIndexOffset ||
    std::abs(max_index_.maxCoeff()) >= kIndexOffset) {
    throw std::invalid_argument(
      "MultiResolutionVoxelMap: map coordinates beyond the index range (subtract an origin)");
  }
  for (size_t k = 1; k < levels_.size(); ++k) {
    VoxelSet & level = levels_[k];
    level.reserve(voxels.size() / (size_t{1} << k));
    for (const Eigen::Vector3i & b : voxels) {
      // c with 2^k c <= b <= 2^k (c + 2) - 2: from floor((b + 2) / 2^k) - 1 (rounded up) to
      // floor(b / 2^k)
      Eigen::Vector3i low;
      Eigen::Vector3i high;
      for (int axis = 0; axis < 3; ++axis) {
        high(axis) = floorShift(b(axis), k);
        low(axis) = -floorShift(-(b(axis) + 2), k) - 2;  // ceil((b + 2) / 2^k) - 2
      }
      for (int x = low.x(); x <= high.x(); ++x) {
        for (int y = low.y(); y <= high.y(); ++y) {
          for (int z = low.z(); z <= high.z(); ++z) {
            level.insert(Eigen::Vector3i(x, y, z));
          }
        }
      }
    }
  }
}

double MultiResolutionVoxelMap::voxelSize(size_t level) const
{
  return params_.resolution * static_cast<double>(size_t{1} << level);
}

bool MultiResolutionVoxelMap::occupied(size_t level, const Eigen::Vector3i & index) const
{
  return levels_[level].contains(index);
}

Eigen::Vector3i MultiResolutionVoxelMap::index(const Eigen::Vector3d & point) const
{
  return (point / params_.resolution).array().floor().cast<int>();
}

}  // namespace amcl_3d

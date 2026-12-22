// Layout of NdtLookup and its scoring, shared by the CPU and the CUDA code (POD types and inline
// functions only, compiled by both the C++ compiler and nvcc).
#pragma once

#include <cstddef>
#include <cstdint>

#ifdef __CUDACC__
#define AMCL3D_HOST_DEVICE __host__ __device__
#else
#define AMCL3D_HOST_DEVICE
#endif

namespace amcl_3d
{
namespace ndt
{
/// A distribution, relative to the lookup's origin, in single precision.
struct Distribution
{
  float mean[3];
  float information[6];  // (Sigma + sigma^2 I)^-1: xx, xy, xz, yy, yz, zz
};

/// A cell of the open addressing table: its distributions are candidates[begin, begin + count).
struct Slot
{
  uint64_t key;  // kEmptyKey: empty
  uint32_t begin;
  uint32_t count;
};

constexpr uint64_t kEmptyKey = ~uint64_t{0};
/// Cell coordinates relative to the origin are packed in 21 bits per axis.
constexpr int kCellBits = 21;
constexpr int64_t kCellLimit = int64_t{1} << (kCellBits - 1);  // +-, exclusive

/// The table: slot_mask + 1 (a power of two) slots, linear probing, at most half full.
struct Table
{
  const Distribution * distributions;
  const uint32_t * candidates;
  const Slot * slots;
  uint64_t slot_mask;
};

AMCL3D_HOST_DEVICE inline uint64_t packCell(int64_t x, int64_t y, int64_t z)
{
  constexpr uint64_t kMask = (uint64_t{1} << kCellBits) - 1;
  return (static_cast<uint64_t>(x + kCellLimit) & kMask) << (2 * kCellBits) |
         (static_cast<uint64_t>(y + kCellLimit) & kMask) << kCellBits |
         (static_cast<uint64_t>(z + kCellLimit) & kMask);
}

AMCL3D_HOST_DEVICE inline uint64_t slotIndex(uint64_t key, uint64_t slot_mask)
{
  key ^= key >> 31;  // splitmix64 finalizer
  key *= 0x7fb5d329728ea185ULL;
  key ^= key >> 27;
  key *= 0x81dadef4bc2dd44dULL;
  key ^= key >> 33;
  return key & slot_mask;
}

/// The distribution of the cell `key` nearest to (x, y, z) in squared Mahalanobis distance, if
/// below `clip`: its index into table.distributions, and the distance in `distance` (`clip` and
/// kNone otherwise).
constexpr uint32_t kNone = ~uint32_t{0};
AMCL3D_HOST_DEVICE inline uint32_t nearest(
  const Table & table, uint64_t key, float x, float y, float z, float clip, float & distance)
{
  distance = clip;
  if (key == kEmptyKey) {
    return kNone;
  }
  uint64_t slot = slotIndex(key, table.slot_mask);
  while (table.slots[slot].key != key) {
    if (table.slots[slot].key == kEmptyKey) {
      return kNone;
    }
    slot = (slot + 1) & table.slot_mask;
  }
  uint32_t best = kNone;
  const uint32_t * candidate = table.candidates + table.slots[slot].begin;
  for (uint32_t i = 0; i < table.slots[slot].count; ++i) {
    const Distribution & d = table.distributions[candidate[i]];
    const float dx = x - d.mean[0];
    const float dy = y - d.mean[1];
    const float dz = z - d.mean[2];
    const float * w = d.information;
    const float m = w[0] * dx * dx + w[3] * dy * dy + w[5] * dz * dz +
                    2.0f * (w[1] * dx * dy + w[2] * dx * dz + w[4] * dy * dz);
    if (m < distance) {
      distance = m;
      best = candidate[i];
    }
  }
  return best;
}

/// Squared Mahalanobis distance of (x, y, z) to the best distribution of the cell `key`, at most
/// `clip`.
AMCL3D_HOST_DEVICE inline float score(
  const Table & table, uint64_t key, float x, float y, float z, float clip)
{
  float distance;
  nearest(table, key, x, y, z, clip, distance);
  return distance;
}

}  // namespace ndt
}  // namespace amcl_3d

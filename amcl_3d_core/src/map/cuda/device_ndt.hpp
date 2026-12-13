#pragma once

// Internal interface between NdtLikelihood (plain C++) and the CUDA code (see
// device_distance_field.hpp). When the library is built without CUDA, device_ndt_stub.cpp
// implements it.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include "device_common.hpp"
#include "point_cloud_likelihood/ndt_grid.hpp"

namespace amcl_3d
{
namespace cuda
{
class DeviceNdt
{
public:
  /// Copies the arrays of an NdtLookup to `device`. Throws std::runtime_error.
  DeviceNdt(
    int device, double cell_size, const std::vector<ndt::Distribution> & distributions,
    const std::vector<uint32_t> & candidates, const std::vector<ndt::Slot> & slots);
  ~DeviceNdt();

  /// sums[i] = sum_k min(m(T_i * points[k]), clip_squared), m the squared Mahalanobis distance
  /// to the best distribution (NdtLookup::score(), with the cell found in single precision),
  /// T_i relative to the lookup's origin. `points` are x, y, z triples.
  /// Throws std::runtime_error.
  void sumScores(
    const std::vector<Transform> & transforms, const std::vector<float> & points,
    float clip_squared, std::vector<double> & sums);

  size_t memoryBytes() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::mutex mutex_;  // the device buffers are reused between calls
};

}  // namespace cuda
}  // namespace amcl_3d

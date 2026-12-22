#pragma once

// Internal interface between ScanRegistration (plain C++) and the CUDA code. When the library is
// built without CUDA, device_registration_stub.cpp implements it.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "mapping/registration_kernel.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace cuda
{
class DeviceRegistration
{
public:
  /// Throws std::runtime_error.
  explicit DeviceRegistration(int device);
  ~DeviceRegistration();

  /// Copies the target table to the device.
  void setTarget(
    const std::vector<ndt::Distribution> & distributions, const std::vector<uint32_t> & candidates,
    const std::vector<ndt::Slot> & slots);
  /// Copies the scan points (x, y, z triples) to the device.
  void setPoints(const std::vector<float> & points);
  /// The sums of the terms of every point (registration::accumulatePoint) at `transform`.
  void accumulate(
    const registration::Settings & settings, const registration::Transform & transform,
    double * terms);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace cuda
}  // namespace mapping
}  // namespace amcl_3d

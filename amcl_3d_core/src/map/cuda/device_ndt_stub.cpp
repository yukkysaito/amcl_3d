// Stands in for device_ndt.cu when amcl_3d_core is built without CUDA (see
// device_distance_field_stub.cpp).
#include <stdexcept>

#include "device_ndt.hpp"

namespace amcl_3d
{
namespace cuda
{
struct DeviceNdt::Impl
{
};

DeviceNdt::DeviceNdt(
  int, double, const std::vector<ndt::Distribution> &, const std::vector<uint32_t> &,
  const std::vector<ndt::Slot> &)
{
  throw std::runtime_error("amcl_3d_core was built without CUDA (-DAMCL3D_USE_CUDA=ON)");
}

DeviceNdt::~DeviceNdt() = default;

void DeviceNdt::sumScores(
  const std::vector<Transform> &, const std::vector<float> &, float, std::vector<double> &)
{
  throw std::runtime_error("amcl_3d_core was built without CUDA (-DAMCL3D_USE_CUDA=ON)");
}

size_t DeviceNdt::memoryBytes() const { return 0; }

}  // namespace cuda
}  // namespace amcl_3d

// Stands in for device_registration.cu when amcl_3d_core is built without CUDA.
#include <stdexcept>

#include "cuda/device_registration.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace cuda
{
struct DeviceRegistration::Impl
{
};

DeviceRegistration::DeviceRegistration(int)
{
  throw std::runtime_error("amcl_3d_mapping was built without CUDA (-DAMCL3D_USE_CUDA=ON)");
}

DeviceRegistration::~DeviceRegistration() = default;

void DeviceRegistration::setTarget(
  const std::vector<table::Distribution> &, const std::vector<uint32_t> &,
  const std::vector<table::Slot> &)
{
}

void DeviceRegistration::setPoints(const std::vector<float> &) {}

void DeviceRegistration::accumulate(
  const registration::Settings &, const registration::Transform &, double *)
{
}

}  // namespace cuda
}  // namespace mapping
}  // namespace amcl_3d

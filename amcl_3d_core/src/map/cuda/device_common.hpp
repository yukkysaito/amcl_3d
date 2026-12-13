// Internal types shared by the CUDA backends and their C++ callers (POD only, see
// device_distance_field.hpp).
#pragma once

namespace amcl_3d
{
namespace cuda
{
/// Rigid transform of one particle: row-major rotation, then translation.
struct Transform
{
  float rotation[9];
  float translation[3];
};

/// Number of CUDA devices; 0 without CUDA.
int deviceCount();

}  // namespace cuda
}  // namespace amcl_3d

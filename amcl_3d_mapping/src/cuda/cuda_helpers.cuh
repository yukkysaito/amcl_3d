// Internal helpers of the CUDA backends (.cu files only).
#pragma once

#include <cuda_runtime.h>

#include <cstddef>
#include <stdexcept>
#include <string>

namespace amcl_3d
{
namespace mapping
{
namespace cuda
{
inline void check(cudaError_t error, const char * what)
{
  if (error != cudaSuccess) {
    throw std::runtime_error(std::string("CUDA ") + what + ": " + cudaGetErrorString(error));
  }
}

/// Device buffer that only grows, reused between calls.
template <typename T>
class Buffer
{
public:
  Buffer() = default;
  Buffer(const Buffer &) = delete;
  Buffer & operator=(const Buffer &) = delete;
  ~Buffer() { cudaFree(data_); }

  void reserve(size_t size)
  {
    if (size <= capacity_) {
      return;
    }
    cudaFree(data_);
    data_ = nullptr;
    capacity_ = 0;
    check(cudaMalloc(&data_, size * sizeof(T)), "malloc");
    capacity_ = size;
  }
  T * data() const { return data_; }
  size_t bytes() const { return capacity_ * sizeof(T); }

private:
  T * data_ = nullptr;
  size_t capacity_ = 0;
};

}  // namespace cuda
}  // namespace mapping
}  // namespace amcl_3d

#include <vector>

#include "cuda/cuda_helpers.cuh"
#include "cuda/device_registration.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace cuda
{
using amcl_3d::mapping::cuda::Buffer;
using amcl_3d::mapping::cuda::check;

namespace
{
constexpr int kThreads = 256;
constexpr int kMaxBlocks = 256;

/// Each thread sums the terms of a strided subset of the points, the block reduces them in shared
/// memory, and writes one partial sum per block (summed on the host in double: deterministic).
__global__ void accumulateKernel(
  table::Table table, registration::Settings settings, registration::Transform transform,
  const float3 * points, int point_num, float * partials)
{
  __shared__ float shared[kThreads];
  float terms[registration::kTermNum];
  for (int k = 0; k < registration::kTermNum; ++k) {
    terms[k] = 0.0f;
  }
  for (int i = blockIdx.x * blockDim.x + threadIdx.x; i < point_num; i += gridDim.x * blockDim.x) {
    const float3 p = points[i];
    registration::accumulatePoint(table, settings, transform, p.x, p.y, p.z, terms);
  }
  for (int k = 0; k < registration::kTermNum; ++k) {
    shared[threadIdx.x] = terms[k];
    __syncthreads();
    for (int stride = kThreads / 2; stride > 0; stride /= 2) {
      if (threadIdx.x < stride) {
        shared[threadIdx.x] += shared[threadIdx.x + stride];
      }
      __syncthreads();
    }
    if (threadIdx.x == 0) {
      partials[blockIdx.x * registration::kTermNum + k] = shared[0];
    }
    __syncthreads();
  }
}

template <typename T>
void upload(
  Buffer<T> & buffer, const std::vector<T> & values, cudaStream_t stream, const char * what)
{
  buffer.reserve(values.size());
  check(
    cudaMemcpyAsync(
      buffer.data(), values.data(), values.size() * sizeof(T), cudaMemcpyHostToDevice, stream),
    what);
}
}  // namespace

struct DeviceRegistration::Impl
{
  int device = 0;
  cudaStream_t stream = nullptr;
  Buffer<table::Distribution> distributions;
  Buffer<uint32_t> candidates;
  Buffer<table::Slot> slots;
  uint64_t slot_mask = 0;
  Buffer<float3> points;
  int point_num = 0;
  Buffer<float> partials;
  std::vector<float> host_partials;

  ~Impl()
  {
    if (stream != nullptr) {
      cudaStreamDestroy(stream);
    }
  }
};

DeviceRegistration::DeviceRegistration(int device) : impl_(std::make_unique<Impl>())
{
  impl_->device = device;
  check(cudaSetDevice(device), "set device");
  check(cudaStreamCreateWithFlags(&impl_->stream, cudaStreamNonBlocking), "create stream");
  impl_->partials.reserve(kMaxBlocks * registration::kTermNum);
}

DeviceRegistration::~DeviceRegistration() = default;

void DeviceRegistration::setTarget(
  const std::vector<table::Distribution> & distributions, const std::vector<uint32_t> & candidates,
  const std::vector<table::Slot> & slots)
{
  Impl & d = *impl_;
  check(cudaSetDevice(d.device), "set device");
  upload(d.distributions, distributions, d.stream, "upload distributions");
  upload(d.candidates, candidates, d.stream, "upload candidates");
  upload(d.slots, slots, d.stream, "upload slots");
  d.slot_mask = slots.size() - 1;
  check(cudaStreamSynchronize(d.stream), "synchronize");
}

void DeviceRegistration::setPoints(const std::vector<float> & points)
{
  Impl & d = *impl_;
  check(cudaSetDevice(d.device), "set device");
  d.point_num = static_cast<int>(points.size() / 3);
  d.points.reserve(static_cast<size_t>(d.point_num));
  check(
    cudaMemcpyAsync(
      d.points.data(), points.data(), points.size() * sizeof(float), cudaMemcpyHostToDevice,
      d.stream),
    "upload points");
  check(cudaStreamSynchronize(d.stream), "synchronize");
}

void DeviceRegistration::accumulate(
  const registration::Settings & settings, const registration::Transform & transform,
  double * terms)
{
  Impl & d = *impl_;
  for (int k = 0; k < registration::kTermNum; ++k) {
    terms[k] = 0.0;
  }
  if (d.point_num == 0) {
    return;
  }
  check(cudaSetDevice(d.device), "set device");
  int blocks = (d.point_num + kThreads - 1) / kThreads;
  blocks = blocks < kMaxBlocks ? blocks : kMaxBlocks;
  accumulateKernel<<<blocks, kThreads, 0, d.stream>>>(
    table::Table{d.distributions.data(), d.candidates.data(), d.slots.data(), d.slot_mask},
    settings, transform, d.points.data(), d.point_num, d.partials.data());
  check(cudaGetLastError(), "launch");
  d.host_partials.resize(static_cast<size_t>(blocks) * registration::kTermNum);
  check(
    cudaMemcpyAsync(
      d.host_partials.data(), d.partials.data(), d.host_partials.size() * sizeof(float),
      cudaMemcpyDeviceToHost, d.stream),
    "download partials");
  check(cudaStreamSynchronize(d.stream), "synchronize");
  for (int b = 0; b < blocks; ++b) {
    for (int k = 0; k < registration::kTermNum; ++k) {
      terms[k] += d.host_partials[static_cast<size_t>(b) * registration::kTermNum + k];
    }
  }
}

}  // namespace cuda
}  // namespace mapping
}  // namespace amcl_3d

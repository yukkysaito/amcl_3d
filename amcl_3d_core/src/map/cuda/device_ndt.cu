#include <cuda_runtime.h>

#include "cuda_helpers.cuh"
#include "device_ndt.hpp"

namespace amcl_3d
{
namespace cuda
{
namespace
{
constexpr int kThreadsPerParticle = 128;  // one CUDA block per particle
constexpr int kWarpSize = 32;
constexpr float kCellLimit = static_cast<float>(ndt::kCellLimit);

/// NdtLookup::score() of a point relative to the lookup's origin, the cell found in single precision.
__device__ float score(
  const ndt::Table & table, float inverse_cell_size, float x, float y, float z, float clip)
{
  const float cx = floorf(x * inverse_cell_size);
  const float cy = floorf(y * inverse_cell_size);
  const float cz = floorf(z * inverse_cell_size);
  // also rejects NaN, for which every comparison is false
  const bool in_grid = fabsf(cx) < kCellLimit && fabsf(cy) < kCellLimit && fabsf(cz) < kCellLimit;
  const uint64_t key =
    in_grid
      ? ndt::packCell(static_cast<int64_t>(cx), static_cast<int64_t>(cy), static_cast<int64_t>(cz))
      : ndt::kEmptyKey;
  return ndt::score(table, key, x, y, z, clip);
}

__global__ void sumScoresKernel(
  ndt::Table table, float inverse_cell_size, const Transform * transforms, const float3 * points,
  int point_num, float clip_squared, double * sums)
{
  __shared__ Transform transform;
  __shared__ double warp_sums[kThreadsPerParticle / kWarpSize];
  const int particle = blockIdx.x;
  constexpr int kTransformFloats = sizeof(Transform) / sizeof(float);
  if (threadIdx.x < kTransformFloats) {
    reinterpret_cast<float *>(&transform)[threadIdx.x] =
      reinterpret_cast<const float *>(&transforms[particle])[threadIdx.x];
  }
  __syncthreads();

  const float * r = transform.rotation;
  const float * t = transform.translation;
  float sum = 0.0f;  // a few points per thread: single precision is enough here
  for (int k = threadIdx.x; k < point_num; k += blockDim.x) {
    const float3 p = points[k];
    sum += score(
      table, inverse_cell_size, r[0] * p.x + r[1] * p.y + r[2] * p.z + t[0],
      r[3] * p.x + r[4] * p.y + r[5] * p.z + t[1], r[6] * p.x + r[7] * p.y + r[8] * p.z + t[2],
      clip_squared);
  }

  // block reduction in double: warp shuffles, then one value per warp
  double value = sum;
  for (int offset = kWarpSize / 2; offset > 0; offset /= 2) {
    value += __shfl_down_sync(0xffffffff, value, offset);
  }
  if (threadIdx.x % kWarpSize == 0) {
    warp_sums[threadIdx.x / kWarpSize] = value;
  }
  __syncthreads();
  if (threadIdx.x == 0) {
    double total = 0.0;
    for (int w = 0; w < kThreadsPerParticle / kWarpSize; ++w) {
      total += warp_sums[w];
    }
    sums[particle] = total;
  }
}
}  // namespace

struct DeviceNdt::Impl
{
  int device = 0;
  float inverse_cell_size = 1.0f;
  uint64_t slot_mask = 0;
  cudaStream_t stream = nullptr;
  Buffer<ndt::Distribution> distributions;
  Buffer<uint32_t> candidates;
  Buffer<ndt::Slot> slots;
  Buffer<Transform> transforms;
  Buffer<float3> points;
  Buffer<double> sums;

  ~Impl()
  {
    if (stream != nullptr) {
      cudaStreamDestroy(stream);
    }
  }
};

namespace
{
template <typename T>
void upload(Buffer<T> & buffer, const std::vector<T> & values, const char * what)
{
  buffer.reserve(values.size());
  check(
    cudaMemcpy(buffer.data(), values.data(), values.size() * sizeof(T), cudaMemcpyHostToDevice),
    what);
}
}  // namespace

DeviceNdt::DeviceNdt(
  int device, double cell_size, const std::vector<ndt::Distribution> & distributions,
  const std::vector<uint32_t> & candidates, const std::vector<ndt::Slot> & slots)
: impl_(std::make_unique<Impl>())
{
  Impl & d = *impl_;
  d.device = device;
  d.inverse_cell_size = static_cast<float>(1.0 / cell_size);
  d.slot_mask = slots.size() - 1;
  check(cudaSetDevice(device), "set device");
  check(cudaStreamCreateWithFlags(&d.stream, cudaStreamNonBlocking), "create stream");
  upload(d.distributions, distributions, "upload distributions");
  upload(d.candidates, candidates, "upload candidates");
  upload(d.slots, slots, "upload slots");
}

DeviceNdt::~DeviceNdt() = default;

void DeviceNdt::sumScores(
  const std::vector<Transform> & transforms, const std::vector<float> & points, float clip_squared,
  std::vector<double> & sums)
{
  const size_t particle_num = transforms.size();
  const size_t point_num = points.size() / 3;
  sums.assign(particle_num, 0.0);
  if (particle_num == 0 || point_num == 0) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  Impl & d = *impl_;
  check(cudaSetDevice(d.device), "set device");
  d.transforms.reserve(particle_num);
  d.points.reserve(point_num);
  d.sums.reserve(particle_num);
  check(
    cudaMemcpyAsync(
      d.transforms.data(), transforms.data(), particle_num * sizeof(Transform),
      cudaMemcpyHostToDevice, d.stream),
    "upload transforms");
  check(
    cudaMemcpyAsync(
      d.points.data(), points.data(), points.size() * sizeof(float), cudaMemcpyHostToDevice,
      d.stream),
    "upload points");
  sumScoresKernel<<<static_cast<unsigned int>(particle_num), kThreadsPerParticle, 0, d.stream>>>(
    ndt::Table{d.distributions.data(), d.candidates.data(), d.slots.data(), d.slot_mask},
    d.inverse_cell_size, d.transforms.data(), d.points.data(), static_cast<int>(point_num),
    clip_squared, d.sums.data());
  check(cudaGetLastError(), "launch");
  check(
    cudaMemcpyAsync(
      sums.data(), d.sums.data(), particle_num * sizeof(double), cudaMemcpyDeviceToHost, d.stream),
    "download sums");
  check(cudaStreamSynchronize(d.stream), "synchronize");
}

size_t DeviceNdt::memoryBytes() const
{
  const Impl & d = *impl_;
  return d.distributions.bytes() + d.candidates.bytes() + d.slots.bytes() + d.transforms.bytes() +
         d.points.bytes() + d.sums.bytes();
}

}  // namespace cuda
}  // namespace amcl_3d

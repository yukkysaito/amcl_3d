#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "amcl_3d_core/map/gaussian_voxel_map.hpp"
#include "amcl_3d_core/map/map_factory.hpp"
#include "amcl_3d_core/point_cloud_likelihood/point_cloud_likelihood.hpp"

namespace amcl_3d
{
class NdtLookup;
namespace cuda
{
class DeviceNdt;
}  // namespace cuda

/// NDT likelihood (Biber & Strasser, 2003; Magnusson, 2009): each point, transformed by the
/// particle pose, is scored by the normal distribution of the map that explains it best:
///   log p(z | x) = sum_k -0.5 * min(min_v m_kv, max_mahalanobis_distance^2)
///   m_kv = (q_k - mu_v)^T (Sigma_v + sigma^2 I)^-1 (q_k - mu_v),  q_k = R p_k + t
/// The distributions model the local surface shape: a point is penalized by its distance to the
/// surface (normal direction, sharp) much more than along it (spread of the voxel). `sigma` adds
/// the measurement noise and keeps the flat distributions of planes invertible. Clipping makes the
/// model robust to points not in the map, as in LikelihoodField. With an adaptive map
/// (GaussianVoxelMap::Params::min_resolution) the distributions follow the surfaces closely, which
/// allows a smaller sigma.
///
/// A point is compared with the distributions that may score it below the clipping: those whose
/// ellipsoid of max_mahalanobis_distance reaches it, within their voxel grown by the clipping
/// distance across a surface (max_mahalanobis_distance * sigma), listed per cell of a lookup grid
/// (one hash lookup, then a few candidates). The voxel boundaries of the map do not show in the
/// score; the far tail of a large plane past its edge, which a Gaussian would extend, is cut at a
/// cell boundary. The distributions are stored in single precision relative to the center of the
/// map (~1 mm at 10 km from it). On a CUDA device (Params::device) logLikelihood() runs on the
/// GPU, one CUDA block per particle, with the same lookup; the other queries stay on the CPU.
class NdtLikelihood : public PointCloudLikelihood
{
public:
  struct Params
  {
    double sigma = 0.2;                     // [m] measurement noise added to every distribution
    double max_mahalanobis_distance = 5.0;  // per-point clipping, in standard deviations
    /// CPU threads of the evaluation (0: all hardware threads). See LikelihoodField::Params.
    size_t thread_num = 4;
    /// kCuda: logLikelihood() on CUDA device 0 (needs a CUDA build, see MapParams::Device).
    MapParams::Device device = MapParams::Device::kCpu;
  };

  /// Throws std::invalid_argument if a parameter is not positive or CUDA is unavailable.
  static void validate(const Params & params);

  /// Throws std::invalid_argument if the map is null, validate() fails, the map extends beyond
  /// 2^20 lookup cells from its center or the lookup exceeds 2^32 entries (a sigma far beyond the
  /// voxel size), and std::runtime_error if the upload to the GPU fails. Keeps its own compact
  /// copy of the distributions, not the map.
  NdtLikelihood(std::shared_ptr<const GaussianVoxelMap> map, const Params & params);
  ~NdtLikelihood() override;

  Eigen::VectorXd logLikelihood(
    const ParticleSet & particles, const std::vector<Eigen::Vector3d> & points) const override;
  /// Within max_distance of the map, measured as sigma times the Mahalanobis distance to the best
  /// distribution (the distance to the surface for a planar one; at most the clipping).
  std::optional<double> inlierRatio(
    const Pose & pose, const std::vector<Eigen::Vector3d> & points,
    double max_distance) const override;
  std::string description() const override;

  /// Clipped squared Mahalanobis distance of a point in the map frame to its best distribution.
  double scorePoint(const Eigen::Vector3d & point) const;

  /// Bytes of the distributions and the lookup grid.
  size_t memoryBytes() const;

private:
  Params params_;
  double max_squared_distance_;
  std::string map_description_;
  std::unique_ptr<NdtLookup> lookup_;
  std::unique_ptr<cuda::DeviceNdt> device_ndt_;  // with Params::device kCuda
};

}  // namespace amcl_3d

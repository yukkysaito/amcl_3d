#include "amcl_3d_mapping/scan_registration.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "amcl_3d_core/math.hpp"
#include "cuda/device_registration.hpp"
#include "parallel_for.hpp"
#include "registration_kernel.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace
{
constexpr double kRotationLength = 10.0;  // [m] per rad, in the convergence test
constexpr int kChunkNum = 64;  // fixed CPU partition: the sums do not depend on the thread count
}  // namespace

Eigen::Matrix3d ScanRegistration::regularizedInformation(
  const Eigen::Matrix3d & covariance, double noise) const
{
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  const Eigen::Vector3d values = solver.eigenvalues().cwiseMax(0.0);  // ascending
  Eigen::Vector3d variances = values.array() + noise;
  if (values(0) <= params_.max_flatness * values(2)) {
    for (int k = 0; k < 3; ++k) {
      if (values(k) > params_.max_flatness * values(2)) {
        variances(k) = params_.extended_variance;
      }
    }
  }
  return solver.eigenvectors() * variances.cwiseInverse().asDiagonal() *
         solver.eigenvectors().transpose();
}

struct ScanRegistration::Impl
{
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  registration::Settings settings{};
  std::vector<table::Distribution> distributions;
  std::vector<uint32_t> candidates;
  std::vector<table::Slot> slots;
  std::unique_ptr<cuda::DeviceRegistration> device;
  std::vector<float> points;  // the scan of the running align()

  table::Table table() const
  {
    return table::Table{distributions.data(), candidates.data(), slots.data(), slots.size() - 1};
  }
};

ScanRegistration::ScanRegistration(const Params & params)
: params_(params), impl_(std::make_unique<Impl>())
{
  if (
    !(params.sigma > 0.0) || !(params.max_mahalanobis_distance > 0.0) ||
    !(params.robust_scale > 0.0) || params.max_iterations <= 0 || !(params.convergence > 0.0) ||
    !(params.max_flatness >= 0.0) || !(params.extended_variance > 0.0)) {
    throw std::invalid_argument("ScanRegistration: parameters must be positive");
  }
  if (params.backend == Backend::kCuda) {
    impl_->device = std::make_unique<cuda::DeviceRegistration>(params.device);
  }
}

ScanRegistration::~ScanRegistration() = default;

bool ScanRegistration::hasTarget() const { return !impl_->distributions.empty(); }
size_t ScanRegistration::targetSize() const { return impl_->distributions.size(); }

void ScanRegistration::setTarget(const VoxelMomentsMap & map, const Eigen::Vector3d & center)
{
  Impl & d = *impl_;
  const double resolution = map.params().resolution;
  std::vector<VoxelMomentsMap::Distribution> source;
  std::vector<Eigen::Vector3i> voxels;
  map.distributions(source, voxels);
  const Eigen::Vector3i origin_voxel = (center / resolution).array().floor().cast<int>();
  d.origin = origin_voxel.cast<double>() * resolution;
  d.settings.inverse_resolution = static_cast<float>(1.0 / resolution);
  d.settings.clip =
    static_cast<float>(params_.max_mahalanobis_distance * params_.max_mahalanobis_distance);
  d.settings.robust_scale_squared = static_cast<float>(params_.robust_scale * params_.robust_scale);

  // one distribution per cell (the voxel): candidates[i] = i; the distributions beyond the grid
  // (2^20 voxels from the center) dropped
  std::vector<size_t> kept;
  kept.reserve(source.size());
  for (size_t i = 0; i < source.size(); ++i) {
    if (((voxels[i] - origin_voxel).array().abs() < table::kCellLimit).all()) {
      kept.push_back(i);
    }
  }
  const double noise = params_.sigma * params_.sigma;
  d.distributions.resize(kept.size());
  d.candidates.resize(kept.size());
  parallelFor(static_cast<int64_t>(kept.size()), params_.thread_num, [&](int64_t index) {
    const auto k = static_cast<size_t>(index);
    const VoxelMomentsMap::Distribution & in = source[kept[k]];
    const Eigen::Matrix3d information = regularizedInformation(in.covariance, noise);
    const Eigen::Vector3d mean = in.mean - d.origin;
    table::Distribution & out = d.distributions[k];
    for (int a = 0; a < 3; ++a) {
      out.mean[a] = static_cast<float>(mean(a));
    }
    out.information[0] = static_cast<float>(information(0, 0));
    out.information[1] = static_cast<float>(information(0, 1));
    out.information[2] = static_cast<float>(information(0, 2));
    out.information[3] = static_cast<float>(information(1, 1));
    out.information[4] = static_cast<float>(information(1, 2));
    out.information[5] = static_cast<float>(information(2, 2));
    d.candidates[k] = static_cast<uint32_t>(k);
  });
  size_t slot_num = 2;
  while (slot_num < 2 * kept.size()) {
    slot_num *= 2;
  }
  d.slots.assign(slot_num, table::Slot{table::kEmptyKey, 0, 0});
  for (size_t k = 0; k < kept.size(); ++k) {
    const Eigen::Vector3i cell = voxels[kept[k]] - origin_voxel;
    const uint64_t key = table::packCell(cell.x(), cell.y(), cell.z());
    uint64_t slot = table::slotIndex(key, slot_num - 1);
    while (d.slots[slot].key != table::kEmptyKey) {
      slot = (slot + 1) & (slot_num - 1);
    }
    d.slots[slot] = table::Slot{key, static_cast<uint32_t>(k), 1};
  }
  if (d.device) {
    d.device->setTarget(d.distributions, d.candidates, d.slots);
  }
}

void ScanRegistration::accumulate(
  const Pose & pose, Matrix6d & hessian, Vector6d & gradient, double & cost, size_t & inliers) const
{
  const Impl & d = *impl_;
  registration::Transform transform;
  const Eigen::Matrix3d rotation = pose.orientation.toRotationMatrix();
  const Eigen::Vector3d translation = pose.position - d.origin;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      transform.rotation[row * 3 + col] = static_cast<float>(rotation(row, col));
    }
    transform.translation[row] = static_cast<float>(translation(row));
  }
  double sums[registration::kTermNum] = {};
  if (d.device) {
    d.device->accumulate(d.settings, transform, sums);
  } else {
    const table::Table table = d.table();
    const int64_t point_num = static_cast<int64_t>(d.points.size() / 3);
    std::vector<double> chunks(kChunkNum * registration::kTermNum, 0.0);
    parallelFor(kChunkNum, params_.thread_num, [&](int64_t chunk) {
      const int64_t begin = point_num * chunk / kChunkNum;
      const int64_t end = point_num * (chunk + 1) / kChunkNum;
      double * out = &chunks[static_cast<size_t>(chunk) * registration::kTermNum];
      for (int64_t i = begin; i < end; ++i) {
        float terms[registration::kTermNum] = {};
        const float * p = &d.points[static_cast<size_t>(i) * 3];
        registration::accumulatePoint(table, d.settings, transform, p[0], p[1], p[2], terms);
        for (int k = 0; k < registration::kTermNum; ++k) {
          out[k] += terms[k];
        }
      }
    });
    for (int chunk = 0; chunk < kChunkNum; ++chunk) {
      for (int k = 0; k < registration::kTermNum; ++k) {
        sums[k] += chunks[static_cast<size_t>(chunk) * registration::kTermNum + k];
      }
    }
  }
  int index = 0;
  for (int a = 0; a < 6; ++a) {
    for (int b = a; b < 6; ++b) {
      hessian(a, b) = hessian(b, a) = sums[index++];
    }
  }
  for (int a = 0; a < 6; ++a) {
    gradient(a) = sums[21 + a];
  }
  cost = sums[registration::kCost];
  inliers = static_cast<size_t>(std::llround(sums[registration::kInlier]));
}

ScanRegistration::Result ScanRegistration::align(
  const std::vector<Eigen::Vector3f> & points, const Pose & initial, const Prior * prior) const
{
  if (!hasTarget()) {
    throw std::logic_error("ScanRegistration::align: no target");
  }
  Impl & d = *impl_;
  d.points.resize(points.size() * 3);
  for (size_t i = 0; i < points.size(); ++i) {
    d.points[i * 3] = points[i].x();
    d.points[i * 3 + 1] = points[i].y();
    d.points[i * 3 + 2] = points[i].z();
  }
  if (d.device) {
    d.device->setPoints(d.points);
  }

  // total cost: the scan term plus 0.5 eps^T Omega eps of the prior; derivatives in the
  // coordinates of retract() at the pose (the prior's Jacobian approximated by the identity)
  auto evaluate = [&](
                    const Pose & pose, Matrix6d & hessian, Vector6d & gradient, Matrix6d & scan,
                    double & cost, size_t & inliers) {
    Vector6d scan_gradient;
    accumulate(pose, scan, scan_gradient, cost, inliers);
    hessian = scan;
    gradient = scan_gradient;
    if (prior != nullptr) {
      const Vector6d eps = localDifference(pose, prior->mean);
      hessian += prior->information;
      gradient += prior->information * eps;
      cost += 0.5 * eps.dot(prior->information * eps);
    }
  };

  Result result;
  result.pose = initial;
  Matrix6d hessian, scan;
  Vector6d gradient;
  double cost;
  size_t inliers;
  evaluate(result.pose, hessian, gradient, scan, cost, inliers);
  double lambda = 1e-4;
  for (int iteration = 0; iteration < params_.max_iterations; ++iteration) {
    result.iterations = iteration + 1;
    Matrix6d damped = hessian;
    damped.diagonal() += lambda * hessian.diagonal().cwiseMax(1e-6);
    const Vector6d step = damped.ldlt().solve(-gradient);
    if (!step.allFinite()) {
      break;
    }
    const Pose candidate = retract(result.pose, step);
    Matrix6d candidate_hessian, candidate_scan;
    Vector6d candidate_gradient;
    double candidate_cost;
    size_t candidate_inliers;
    evaluate(
      candidate, candidate_hessian, candidate_gradient, candidate_scan, candidate_cost,
      candidate_inliers);
    const double length = std::max(step.head<3>().norm(), kRotationLength * step.tail<3>().norm());
    if (candidate_cost <= cost) {
      result.pose = candidate;
      hessian = candidate_hessian;
      gradient = candidate_gradient;
      scan = candidate_scan;
      cost = candidate_cost;
      inliers = candidate_inliers;
      lambda = std::max(lambda / 10.0, 1e-7);
      if (length < params_.convergence) {
        result.converged = true;
        break;
      }
    } else {
      lambda *= 10.0;
      if (lambda > 1e6 || length < params_.convergence) {
        result.converged = length < params_.convergence;
        break;
      }
    }
  }
  if (inliers == 0) {
    result.converged = false;  // nothing to align to: the steps were zero
  }
  result.information = scan;
  result.inlier_ratio =
    points.empty() ? 0.0 : static_cast<double>(inliers) / static_cast<double>(points.size());
  return result;
}

}  // namespace mapping
}  // namespace amcl_3d

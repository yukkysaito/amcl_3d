#include "amcl_3d_core/point_cloud_likelihood/ndt_likelihood.hpp"

#include <algorithm>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "map/cuda/device_ndt.hpp"
#include "parallel_for.hpp"
#include "point_cloud_likelihood/ndt_lookup.hpp"

namespace amcl_3d
{
void NdtLikelihood::validate(const Params & params)
{
  if (!(params.sigma > 0.0) || !(params.max_mahalanobis_distance > 0.0)) {
    throw std::invalid_argument(
      "NdtLikelihood: sigma and max_mahalanobis_distance must be positive");
  }
  if (params.device == MapParams::Device::kCuda && cuda::deviceCount() == 0) {
    throw std::invalid_argument(
      "NdtLikelihood: device cuda needs amcl_3d_core built with -DAMCL3D_USE_CUDA=ON and a GPU");
  }
}

NdtLikelihood::NdtLikelihood(std::shared_ptr<const GaussianVoxelMap> map, const Params & params)
: params_(params)
{
  if (!map) {
    throw std::invalid_argument("NdtLikelihood: map is null");
  }
  validate(params_);
  max_squared_distance_ = params_.max_mahalanobis_distance * params_.max_mahalanobis_distance;
  map_description_ = map->description();
  lookup_ = std::make_unique<NdtLookup>(*map, params_.sigma, params_.max_mahalanobis_distance);
  if (params_.device == MapParams::Device::kCuda) {
    device_ndt_ = std::make_unique<cuda::DeviceNdt>(
      0, lookup_->cellSize(), lookup_->distributions(), lookup_->candidates(), lookup_->slots());
  }
}

NdtLikelihood::~NdtLikelihood() = default;

double NdtLikelihood::scorePoint(const Eigen::Vector3d & point) const
{
  return lookup_->score(point - lookup_->origin(), static_cast<float>(max_squared_distance_));
}

Eigen::VectorXd NdtLikelihood::logLikelihood(
  const ParticleSet & particles, const std::vector<Eigen::Vector3d> & points) const
{
  const auto clip = static_cast<float>(max_squared_distance_);
  if (device_ndt_) {
    using RowMajorMatrix3f = Eigen::Matrix<float, 3, 3, Eigen::RowMajor>;
    std::vector<cuda::Transform> transforms(particles.size());
    for (size_t i = 0; i < particles.size(); ++i) {
      const Pose pose = particles.pose(i);
      Eigen::Map<RowMajorMatrix3f> rotation(transforms[i].rotation);
      Eigen::Map<Eigen::Vector3f> translation(transforms[i].translation);
      rotation = pose.orientation.toRotationMatrix().cast<float>();
      // relative to the lookup's origin, subtracted in double precision
      translation = (pose.position - lookup_->origin()).cast<float>();
    }
    std::vector<float> flat_points(points.size() * 3);
    for (size_t k = 0; k < points.size(); ++k) {
      Eigen::Map<Eigen::Vector3f> point(&flat_points[k * 3]);
      point = points[k].cast<float>();
    }
    std::vector<double> sums;
    device_ndt_->sumScores(transforms, flat_points, clip, sums);
    return -0.5 *
           Eigen::Map<const Eigen::VectorXd>(sums.data(), static_cast<Eigen::Index>(sums.size()));
  }
  Eigen::VectorXd values(static_cast<Eigen::Index>(particles.size()));
  parallelFor(values.size(), params_.thread_num, [&](int64_t i) {
    const Pose pose = particles.pose(static_cast<size_t>(i));
    const Eigen::Matrix3d rotation = pose.orientation.toRotationMatrix();
    const Eigen::Vector3d translation = pose.position - lookup_->origin();
    double sum = 0.0;
    for (const auto & point : points) {
      sum += lookup_->score(rotation * point + translation, clip);
    }
    values(i) = -0.5 * sum;
  });
  return values;
}

std::optional<double> NdtLikelihood::inlierRatio(
  const Pose & pose, const std::vector<Eigen::Vector3d> & points, double max_distance) const
{
  if (points.empty()) {
    return std::nullopt;
  }
  // scorePoint() clips at the maximum: beyond it no point would be an outlier
  const double stddevs = max_distance / params_.sigma;
  const double squared_distance = std::min(stddevs * stddevs, max_squared_distance_);
  const Eigen::Matrix3d rotation = pose.orientation.toRotationMatrix();
  size_t inliers = 0;
  for (const auto & point : points) {
    if (scorePoint(rotation * point + pose.position) < squared_distance) {
      ++inliers;
    }
  }
  return static_cast<double>(inliers) / static_cast<double>(points.size());
}

size_t NdtLikelihood::memoryBytes() const { return lookup_->memoryBytes(); }

std::string NdtLikelihood::description() const
{
  std::ostringstream out;
  out.precision(3);
  out << "NDT (sigma " << params_.sigma << " m, max Mahalanobis distance "
      << params_.max_mahalanobis_distance << ") on " << map_description_ << "; lookup "
      << lookup_->cellSize() << " m cells: " << lookup_->cellNum() << " x "
      << static_cast<double>(lookup_->candidates().size()) /
           static_cast<double>(std::max<size_t>(lookup_->cellNum(), 1))
      << " candidates, " << static_cast<double>(memoryBytes()) / 1e6 << " MB"
      << (device_ndt_ ? " (on the GPU)" : "");
  return out.str();
}

}  // namespace amcl_3d

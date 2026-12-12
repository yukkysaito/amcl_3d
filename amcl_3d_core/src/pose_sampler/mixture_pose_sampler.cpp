#include "amcl_3d_core/pose_sampler/mixture_pose_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace amcl_3d
{
MixturePoseSampler::MixturePoseSampler(const std::vector<Component> & components)
{
  double total = 0.0;
  for (const Component & component : components) {
    if (!(component.weight >= 0.0) || !std::isfinite(component.weight)) {
      throw std::invalid_argument("MixturePoseSampler: invalid weight");
    }
    total += component.weight;
  }
  if (components.empty() || !(total > 0.0)) {
    throw std::invalid_argument("MixturePoseSampler: no component with a weight");
  }
  double cumulative = 0.0;
  for (const Component & component : components) {
    means_.push_back(component.mean);
    gaussians_.emplace_back(component.covariance);
    cumulative += component.weight / total;
    cumulative_weights_.push_back(cumulative);
  }
  cumulative_weights_.back() = 1.0;
}

Pose MixturePoseSampler::sample(RandomGenerator & rng) const
{
  const double u = std::uniform_real_distribution<double>(0.0, 1.0)(rng);
  const auto it = std::upper_bound(cumulative_weights_.begin(), cumulative_weights_.end(), u);
  const auto i = static_cast<size_t>(std::min<std::ptrdiff_t>(
    it - cumulative_weights_.begin(), static_cast<std::ptrdiff_t>(means_.size()) - 1));
  return gaussians_[i].sample(means_[i], rng);
}

}  // namespace amcl_3d

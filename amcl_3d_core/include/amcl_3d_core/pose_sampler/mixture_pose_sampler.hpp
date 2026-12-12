#pragma once

#include <vector>

#include "amcl_3d_core/pose_sampler/gaussian_pose_sampler.hpp"
#include "amcl_3d_core/random.hpp"
#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Draws poses from a mixture of Gaussians, e.g. the candidates of a global search with the prior
/// they were searched from: a particle cluster around each, for the filter to decide between them
/// with the next measurements.
class MixturePoseSampler
{
public:
  struct Component
  {
    Pose mean;
    Matrix6d covariance;  // x, y, z, rotation about the fixed X, Y, Z axes
    double weight = 1.0;  // relative
  };

  /// Throws std::invalid_argument without components or with a weight that is negative or not
  /// finite, or all zero.
  explicit MixturePoseSampler(const std::vector<Component> & components);

  Pose sample(RandomGenerator & rng) const;

private:
  std::vector<Pose> means_;
  std::vector<GaussianPoseSampler> gaussians_;
  std::vector<double> cumulative_weights_;  // normalized, the last one is 1
};

}  // namespace amcl_3d

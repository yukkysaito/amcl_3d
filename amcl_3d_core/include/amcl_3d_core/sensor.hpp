#pragma once

#include <cstddef>
#include <string>

namespace amcl_3d
{
/// Handle of a sensor registered with Localizer::addSensor().
using SensorId = size_t;

/// How the localizer treats the measurements of one sensor. Sensors differ in how far their
/// likelihoods can be trusted and compared, so these are per sensor rather than global.
struct SensorParams
{
  std::string name;

  /// Tempering: an update counts as at most this many independent observations. Its
  /// log-likelihood is scaled by min(1, max_effective_observation_num / observation_num). The
  /// points of a scan are strongly correlated; treating hundreds of them as independent makes the
  /// likelihood far sharper than the particle spacing (the cloud collapses on its best particle)
  /// and makes its sharpness depend on how many points are sampled. 0: no limit.
  size_t max_effective_observation_num = 0;

  /// Whether augmented MCL and expansion resetting watch the likelihood of this sensor. Each such
  /// sensor keeps its own statistics: likelihoods of different sensors are not comparable, and
  /// an update that reuses another one (e.g. scan matching feedback) must not count twice.
  bool drives_recovery = false;
  /// Expansion resetting triggers when the best per-observation likelihood of an update is below
  /// this (only for sensors that drive recovery). It depends on the scene (observations off the
  /// map) as much as on a failure: real scans that fit well can stay below 0.05, so the default
  /// only catches a clear failure (docs/evaluation.md).
  double expansion_reset_threshold = 0.001;

  /// Fuses each measurement by adaptive tempered SMC with MCMC moves (TemperedSmcUpdate): the
  /// likelihood enters in as many stages as its sharpness needs (at most max_stages), and the
  /// moves keep the motion prior. Off: one importance update (ImportanceUpdate).
  struct TemperedSmc
  {
    bool enabled = false;
    size_t max_stages = 8;
    size_t mcmc_steps = 1;    // per stage
    double cess_ratio = 0.5;  // conditional ESS / N kept by a stage
    /// MCMC move: random walk Metropolis (no gradients) or Langevin moves preconditioned by the
    /// Gauss-Newton curvature (GaussNewtonMove).
    enum class Kernel
    {
      kRandomWalk,
      kGaussNewton,
    } kernel = Kernel::kRandomWalk;
    size_t thread_num = 4;  // proposals and acceptance (CPU threads, 0: all)
  } tempered_smc;

  /// Whether the corrections of this sensor update the twist calibration estimates
  /// (LocalizerParams::angular_velocity_bias and linear_velocity_scale). Only for sensors whose
  /// corrections reflect the pose error, like scan matching: a sensor that observes the position
  /// only (GNSS) moves the mean orientation of the particles by selecting among them, which the
  /// estimate would take for a bias and feed back into every prediction.
  bool calibrates_twist = false;

  /// Sensor resetting (Lenser and Veloso, 2000): after `update_num` updates in a row in which even
  /// the best particle explains the measurement poorly (per-observation likelihood below
  /// `likelihood_threshold`), the particles are drawn from the measurement itself
  /// (MeasurementModel::samplePose(): the components it determines, the others kept). Recovers
  /// from a failure that weighting cannot correct: a cloud that converged far from a GNSS fix gets
  /// the same small likelihood on every particle. Several updates in a row keep a single outlier
  /// from resetting. Only for models that can sample; independent of drives_recovery.
  struct SensorReset
  {
    size_t update_num = 0;  // 0: disabled
    double likelihood_threshold = 0.0;
  } sensor_reset;
};

}  // namespace amcl_3d

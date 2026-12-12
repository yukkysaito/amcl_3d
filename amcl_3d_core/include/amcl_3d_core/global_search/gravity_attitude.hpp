#pragma once

#include <Eigen/Geometry>
#include <optional>

#include "amcl_3d_core/types.hpp"

namespace amcl_3d
{
/// Roll and pitch of the base from an accelerometer: it measures the specific force, the
/// acceleration of the base minus gravity, so that the acceleration from the twist (its change
/// plus angular velocity x velocity, for a rigid body; e.g. braking and the centripetal one in
/// turns) leaves the reaction to gravity, straight up in the gravity-aligned frame. Without the
/// twist, an acceleration of 0.1 m/s^2 tilts it by 0.6 degrees. The result (base frame) is
/// averaged exponentially over `time_constant`, which smooths the vibrations and the noise of the
/// differentiated velocity.
class GravityAttitude
{
public:
  explicit GravityAttitude(double time_constant = 1.0);

  /// Adds the specific force (m/s^2, base frame) measured at `stamp` while the base moved with
  /// `twist` (base frame); ignored unless newer.
  void add(const Eigen::Vector3d & specific_force, const Twist & twist, const Time & stamp);
  /// add() at rest.
  void add(const Eigen::Vector3d & specific_force, const Time & stamp)
  {
    add(specific_force, Twist{}, stamp);
  }
  /// Rotation from the base frame to the gravity-aligned frame (no yaw); nullopt before the second
  /// measurement (the first starts the differentiation of the velocity).
  std::optional<Eigen::Quaterniond> attitude() const;
  void reset()
  {
    mean_.reset();
    velocity_.reset();
  }

private:
  double time_constant_;
  std::optional<Eigen::Vector3d> mean_;      // of the gravity reaction
  std::optional<Eigen::Vector3d> velocity_;  // previous linear velocity
  Time stamp_;
};

/// Roll and pitch of `orientation`: the rotation without its yaw.
Eigen::Quaterniond attitudeOf(const Eigen::Quaterniond & orientation);

}  // namespace amcl_3d

// The mapping's back end: the submap poses optimized against the odometry and GNSS.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <vector>

#include "amcl_3d_core/types.hpp"
#include "amcl_3d_mapping/loop_closure.hpp"
#include "amcl_3d_mapping/map_matching.hpp"
#include "amcl_3d_mapping/pose_graph.hpp"
#include "amcl_3d_mapping/submap_store.hpp"

namespace amcl_3d
{
namespace mapping
{
/// A GNSS position of the body origin, in the map frame.
struct GnssMeasurement
{
  int64_t stamp = 0;  // [ns]
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();
};

/// An IMU sample in the body frame.
struct ImuSample
{
  int64_t stamp = 0;                                              // [ns]
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();     // [rad/s]
  Eigen::Vector3d linear_acceleration = Eigen::Vector3d::Zero();  // [m/s^2] specific force
};

/// The vehicle's speed along its x axis (wheel speed).
struct SpeedSample
{
  int64_t stamp = 0;   // [ns]
  double speed = 0.0;  // [m/s]
};

/// What the back end optimizes the submaps against, besides the odometry. Each in time order;
/// any may be empty.
struct SubmapMeasurements
{
  std::vector<GnssMeasurement> gnss;
  std::vector<ImuSample> imu;
  std::vector<SpeedSample> speed;
  std::vector<Loop> loops;            // robust relative poses
  std::vector<MapMatch> map_matches;  // robust poses in the frame of an existing map
};

/// The up direction of a submap measured by the accelerometer, per keyframe: the accelerometer's
/// mounting offset (the gravity alignment) acts in the body frame, so the keyframes' ups are not
/// averaged in the submap frame before it is applied (a turn within the submap would mix it).
struct SubmapGravity
{
  struct Observation
  {
    Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();  // the keyframe's, submap frame
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ();  // unit, the keyframe's body frame
    size_t sample_num = 0;
  };
  size_t submap = 0;  // index in the submaps
  std::vector<Observation> observations;
  size_t sampleNum() const;
};

/// The up direction of each submap (with enough samples) from the IMU samples within its time
/// span: the specific force less the vehicle's own acceleration, a ground vehicle's (d(speed)/dt
/// along x, the centripetal speed x yaw rate along y and -speed x pitch rate along z), averaged
/// per keyframe (the samples from it to the next) in the body frame.
std::vector<SubmapGravity> measureGravity(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  const std::vector<ImuSample> & imu, const std::vector<SpeedSample> & speed);

struct SubmapOptimizationParams
{
  /// The odometry between consecutive submaps: a deviation growing with the distance d between
  /// their origins, sigma + drift * d, per axis of the later submap's frame. The defaults are the
  /// drift the odometry showed over 20 m (docs/mapping.md): roll and pitch drift several times
  /// more than yaw (gravity is not observed), and yaw makes the horizontal error.
  double translation_sigma = 0.01;   // [m]
  double translation_drift = 0.006;  // [m/m]
  double rotation_sigma = 1e-4;      // [rad]
  double tilt_drift = 2.5e-4;        // [rad/m] roll and pitch
  double yaw_drift = 8e-5;           // [rad/m]
  /// The first submap held at its pose (the frame of the map), with these deviations, if the
  /// first session has no GNSS measurement: the GNSS positions define the frame otherwise (its
  /// first pose is the localization's at the bag's start, which may not be initialized yet), and
  /// the map matches without the anchor.
  bool anchor = true;
  double anchor_translation_sigma = 0.01;  // [m]
  double anchor_rotation_sigma = 1e-4;     // [rad]
  /// optimizeSessions(): the first submap of each other session without GNSS held loosely at its
  /// pose (where the session's own start put it), so that a session that no loop relates to the
  /// others stays where it was.
  double session_translation_sigma = 10.0;  // [m]
  double session_rotation_sigma = 0.1;      // [rad]
  /// GNSS: one measurement per interval (consecutive errors are correlated, multipath).
  double gnss_interval = 1.0;  // [s]
  /// A constant offset of the GNSS positions from the map frame (e.g. the geoid height between
  /// ellipsoidal and orthometric heights): its prior mean and deviation per axis; an axis of
  /// deviation 0 is fixed at the mean.
  Eigen::Vector3d gnss_bias_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d gnss_bias_sigma = Eigen::Vector3d::Zero();
  /// Gravity: each submap's up direction (measureGravity()) against its attitude, which
  /// observes roll and pitch (GNSS positions do not observe roll). The deviation per submap: what
  /// the compensated accelerometer showed against the reference (0.56 deg in roll, 0.29 in pitch).
  bool gravity = true;
  double gravity_sigma = 0.01;  // [rad]
  /// A constant offset of the accelerometer's up in the body frame (its mounting; 1.6 deg of
  /// pitch on the Odaiba vehicle), estimated with this prior deviation per axis [rad] (roll,
  /// pitch, yaw: yaw does not change the up direction, fixed).
  Eigen::Vector3d gravity_alignment_sigma = Eigen::Vector3d(0.05, 0.05, 0.0);
  Eigen::Quaterniond gravity_alignment_mean = Eigen::Quaterniond::Identity();
  PoseGraph::Params graph;
};

struct SubmapOptimizationResult
{
  std::vector<Pose> poses;  // of the submaps, in their order
  Eigen::Vector3d gnss_bias = Eigen::Vector3d::Zero();
  size_t gnss_num = 0;      // GNSS measurements used
  size_t gnss_inliers = 0;  // of them, within the robust threshold at the optimum
  size_t loop_num = 0;
  size_t loop_inliers = 0;  // within the robust threshold at the optimum
  size_t map_match_num = 0;
  size_t map_match_inliers = 0;  // within the robust threshold at the optimum
  size_t gravity_num = 0;        // submaps with a gravity factor
  size_t gravity_inliers = 0;
  Eigen::Quaterniond gravity_alignment = Eigen::Quaterniond::Identity();
  PoseGraph::Summary summary;
};

/// A drive of a map built from several: its submaps (origins as its odometry estimated them) and
/// keyframes, and what the back end optimizes it against, all in the map's frame.
struct Session
{
  std::vector<SubmapInfo> submaps;
  std::vector<Keyframe> keyframes;
  std::vector<GnssMeasurement> gnss;
  std::vector<SubmapGravity> gravity;  // measureGravity() of the session
};

/// The rigid motion, a rotation about the vertical and a translation, that best moves a session
/// (its submaps at their origins) onto its GNSS positions: the least squares of the keyframes'
/// positions interpolated at the measurements' stamps, then again without those more than three
/// times the median distance off. The odometry's heading at the start of a bag is the
/// localization's then, possibly far off: the pose graph does not turn a whole drive by much.
/// Identity with fewer than three measurements, or their positions within min_extent [m] of
/// their mean (the heading is not observed).
Pose alignToGnss(const Session & session, double min_extent = 50.0);

/// Optimizes the submaps of several sessions, indexed one after another (those of the first
/// session, then of the second, ...): within each session as optimizeSubmaps() does, the loops and
/// the map matches (robust priors in the frame of an existing map) by those indices. The sessions
/// share the GNSS offset and the accelerometer's alignment (one vehicle). The anchor is the first
/// session's; each other session without GNSS measurements is held loosely at its first submap
/// (session_*_sigma); neither for a session with map matches (the map's frame is its). The
/// optimization starts from `initial` (a pose per submap; by default their origins, each session
/// with GNSS moved by alignToGnss()). With `fixed` (a flag per submap), the fixed submaps stay at
/// `initial`: only the factors of the others are optimized (a part of a large map).
SubmapOptimizationResult optimizeSessions(
  const std::vector<Session> & sessions, const std::vector<Loop> & loops,
  const std::vector<MapMatch> & map_matches, const SubmapOptimizationParams & params,
  const std::vector<Pose> * initial = nullptr, const std::vector<bool> * fixed = nullptr);

/// Optimizes the submap origins: consecutive submaps related by the odometry (their poses in
/// `submaps`), each GNSS measurement attached to the submap of the keyframe before it, at the
/// position interpolated between that keyframe and the next one (GNSS measurements outside the
/// keyframes' time span are not used), and each submap's gravity. Throws std::invalid_argument
/// for keyframes of an unknown submap.
SubmapOptimizationResult optimizeSubmaps(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  const SubmapMeasurements & measurements, const SubmapOptimizationParams & params);

/// What optimizeSubmapsWithAlignments() aligns at the optimized poses; either may be null.
struct SubmapAligners
{
  LoopDetector * loops = nullptr;
  MapMatcher * map = nullptr;
};
/// Loop closure and map matching around optimizeSubmaps(): optimizes, finds the loops and the
/// map matches at the optimized poses (added to those of `measurements`), optimizes with them,
/// and repeats while what is found changes, at most `rounds` times. The measurements of the last
/// round in `aligned`.
SubmapOptimizationResult optimizeSubmapsWithAlignments(
  const std::vector<SubmapInfo> & submaps, const std::vector<Keyframe> & keyframes,
  SubmapMeasurements measurements, const SubmapOptimizationParams & params,
  const SubmapAligners & aligners, int rounds = 3, SubmapMeasurements * aligned = nullptr);

/// The keyframes moved with their submaps from the origins of `submaps` to `poses` (in the order
/// of `submaps`).
std::vector<Keyframe> moveKeyframes(
  const std::vector<SubmapInfo> & submaps, const std::vector<Pose> & poses,
  const std::vector<Keyframe> & keyframes);

}  // namespace mapping
}  // namespace amcl_3d

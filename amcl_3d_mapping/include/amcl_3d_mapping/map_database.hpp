// A map built from many drives (sessions) and kept up to date as drives are added: the sessions'
// submaps, the loops among them and the optimized poses on disk, so that adding a drive aligns
// and optimizes it with the others without redoing what was done for them.
#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "amcl_3d_core/types.hpp"
#include "amcl_3d_mapping/loop_closure.hpp"
#include "amcl_3d_mapping/map_change.hpp"
#include "amcl_3d_mapping/map_matching.hpp"
#include "amcl_3d_mapping/submap_optimization.hpp"
#include "amcl_3d_mapping/submap_store.hpp"

namespace amcl_3d
{
namespace mapping
{
/// Layout of a map database directory:
///   map_origin.csv               the map frame's origin (the first session's)
///   sessions.csv                 name, submap directory relative to the database, the GNSS
///                                heights' reference, 1 if frozen (a row per session, in the order
///                                added): the database and the submap directories move together
///                                (an absolute path is read as such; without a reference:
///                                ellipsoidal; without the last column: not frozen)
///   sessions/<name>/gnss.csv     stamp [ns], x, y, z, covariance (9 values); map frame
///   sessions/<name>/gravity.csv  per keyframe with IMU samples: submap (index in the session),
///                                the keyframe's attitude in the submap (qx, qy, qz, qw), the up
///                                in its body frame (x, y, z), samples
///   sessions/<name>/removed.bin  the centres of the voxels the session's scans saw through, each
///                                in the frame of the session's submap nearest to it (x, y, z,
///                                float32), grouped by that submap
///   sessions/<name>/removed_index.csv  a row per group: submap (index over the sessions), first
///                                row, rows, radius [m] (of the farthest from the submap's origin)
///   loops.csv                    from, to (submap indices over the sessions, those of the first
///                                session, then of the second, ...), x, y, z, qx, qy, qz, qw,
///                                information (36 values), score, inlier ratio
///   reference.csv                the reference map's directory, relative to the database
///   matches.csv                  the submaps aligned to the reference map: submap (index over
///                                the sessions), x, y, z, qx, qy, qz, qw (map frame, relative to
///                                map_origin.csv), information (36 values), score, inlier ratio
///   poses.csv                    the optimized origin of each submap: x, y, z, qx, qy, qz, qw
///   state.csv                    the GNSS offset x, y, z and the accelerometer's alignment qx,
///                                qy, qz, qw, as last estimated with all the sessions
///   keyframes.csv                session, stamp [ns], submap id, x, y, z, qx, qy, qz, qw: the
///                                keyframes moved with their submaps
///   map/                         the tile map (writeTileMap) and map/poses.csv, the poses of the
///                                submaps it was written at; map/frozen_tiles.csv, the tiles of
///                                the frozen sessions (x, y: TileIndex), never rewritten;
///                                map/stale_tiles.csv, the tiles of a removed session (x, y), to
///                                rewrite at the next write
/// The submap directories (autoware_mapping's) stay where they are: the database needs them to be
/// optimized or extended.
///
/// A finalized map is frozen (freeze()): its sessions' submaps are held where they are and its
/// tiles never rewritten; the drives added after it are joined to it by their loops to its
/// submaps, and the GNSS offset is estimated against it (the frozen sessions' GNSS left out), so
/// that where they leave it they go on at its heights. A new drive's points in its tiles are kept
/// in the database but not written until the map is updated: freezing with `update` rewrites the
/// frozen tiles that the new drives reach, with their points and less what they saw through.
///
/// A finalized map that this database did not build (e.g. Autoware's tile map: no submaps) is its
/// reference map (setReference()): each added drive's submaps are aligned to it (MapMatcher) and
/// held there by robust priors, the GNSS offset is estimated against it as against a frozen map,
/// and the database writes no tile that the reference map has, only those beyond it.
///
/// The map is the points of all the sessions, less what a session's scans saw through
/// (MapChangeDetector, as for moving objects: hit by few of the scans that saw it): a point of a
/// session is left out where that session or a later one saw through. So what moved through a
/// drive and what went away since are left out, and what a later drive saw there again is kept.
class MapDatabase
{
public:
  struct Params
  {
    SubmapOptimizationParams optimization;
    LoopDetector::Params loops;
    TileMapParams map;
    /// Loop detection (the added session's submaps against all earlier ones) and optimization,
    /// repeated while the loops found change, at most this many times.
    int rounds = 3;
    /// [m] Adding a session optimizes its submaps and those within this distance of them; the
    /// others, the GNSS offset and the accelerometer's alignment are held (optimizeAll() frees
    /// them). 0: all, each time.
    double local_radius = 500.0;
    /// A submap moved this much since the map was written has its tiles rewritten.
    double moved_translation = 0.02;  // [m]
    double moved_rotation = 2e-4;     // [rad]
    /// [m] With frozen sessions: the GNSS offset's prior deviation per axis around its last
    /// estimate, estimated against the frozen map through the loops to it.
    Eigen::Vector3d frozen_bias_sigma = Eigen::Vector3d::Constant(10.0);
    /// The added session's submaps aligned to the reference map, at each round of the loops.
    MapMatcher::Params matching;
    /// What a session's scans see through, region by region (detectByRegion).
    MapChangeDetector::Params changes;
    double region = 500.0;  // [m]
    Params()
    {
      loops.max_candidates = 3;
      changes.voxel_size = 0.25;
      changes.max_removed_occupancy = 0.2;
    }
  };

  /// A drive to add: its submap directory and its measurements, positions in that directory's
  /// frame (relative to its map_origin.csv).
  struct SessionInput
  {
    std::string name;  // unique in the database
    std::string directory;
    std::vector<GnssMeasurement> gnss;
    std::vector<SubmapGravity> gravity;
    /// The scan of each keyframe (keyframes.csv's order), body frame, and the rays' origin in the
    /// body frame (the LiDARs'), for what the session sees through. Without: nothing is left out.
    /// Called from several threads at once (it must be thread-safe).
    std::function<std::vector<Eigen::Vector3d>(size_t keyframe)> scans;
    Eigen::Vector3d sensor = Eigen::Vector3d(0.0, 0.0, 2.0);
    /// What the GNSS heights are above (e.g. "ellipsoidal", "geoid egm2008-1"): the same for all
    /// the sessions of a database, whose GNSS offset is one (std::invalid_argument otherwise).
    std::string gnss_height = "ellipsoidal";
  };

  struct AddStatistics
  {
    size_t submap_num = 0;   // of the session
    size_t loop_num = 0;     // found for the session
    size_t cross_loops = 0;  // of them, to other sessions
    size_t map_matches = 0;  // the session's submaps aligned to the reference map
    size_t free_num = 0;     // submaps optimized (the session's and those within local_radius)
    SubmapOptimizationResult optimization;  // of all the sessions, the last round
    double loop_seconds = 0.0;
    double optimization_seconds = 0.0;
    double matching_seconds = 0.0;
    size_t removed_voxels = 0;  // that the session's scans saw through
    double change_seconds = 0.0;
  };

  struct MapStatistics
  {
    size_t moved_submaps = 0;  // new or moved since the map was written
    size_t updated_tiles = 0;  // frozen tiles rewritten (freeze(true))
    TileMapStatistics tiles;   // rewritten
    double seconds = 0.0;
  };

  /// Opens the database in `directory`, created if absent. Throws std::runtime_error.
  MapDatabase(const std::string & directory, const Params & params);

  /// Adds a session: places it by its GNSS (alignToGnss(), then optimized alone), finds its loops
  /// to the earlier submaps (its own and the other sessions'), optimizes the submaps within
  /// local_radius of it from their last poses and saves the result.
  /// Throws std::invalid_argument for a name already used, std::runtime_error.
  AddStatistics add(const SessionInput & input);
  /// Optimizes all the submaps, the GNSS offset and the accelerometer's alignment with the loops
  /// found so far (e.g. after many sessions were added) and saves the result. The GNSS offset's
  /// prior is centred on `bias_mean`, by default the database's offset (as the sessions were
  /// added with it); against a finalized map, on the database's offset.
  SubmapOptimizationResult optimizeAll(
    const std::optional<Eigen::Vector3d> & bias_mean = std::nullopt);
  /// Removes a session not frozen (e.g. a drive that went wrong): its submaps, its loops and
  /// matches, what it saw through and its measurements (sessions/<name>/; its submap directory is
  /// left). The tiles it was written into are rewritten at the next write. Then, if a session not
  /// frozen is left, optimizes as optimizeAll() (the others joined to it move back); saves.
  /// Throws std::invalid_argument for no such session, std::logic_error for a frozen one.
  SubmapOptimizationResult remove(const std::string & name);
  /// Rewrites the tiles of the submaps added or moved since the last write (all at the first),
  /// but the frozen tiles.
  MapStatistics writeMap() { return write(false); }
  /// Writes the map, then freezes all the sessions and their tiles (see above). Returns the write.
  /// With `update`, the frozen tiles that the sessions not frozen yet reach (their points and
  /// what they saw through) are rewritten too, with them: the finalized map updated with the
  /// drives added since (the latest wins, as everywhere).
  MapStatistics freeze(bool update = false);
  /// Sets the reference map (see above): an Autoware tile map (TileMap) in the map frame of the
  /// database, set before the first session. Throws std::logic_error if the database has a
  /// session or a reference map already, std::runtime_error if the map cannot be read.
  void setReference(const std::string & directory);

  /// Calls visit(session, centre) for each voxel a session saw through (map frame, relative to
  /// origin()), as the map is written now (at the submaps' poses).
  void forEachRemovedVoxel(
    const std::function<void(size_t, const Eigen::Vector3d &)> & visit) const;

  size_t sessionNum() const { return names_.size(); }
  /// The sessions' names, in the order added.
  const std::vector<std::string> & names() const { return names_; }
  /// The reference map, or null.
  const TileMap * referenceMap() const { return reference_map_.get(); }
  size_t frozenNum() const;
  bool hasReference() const { return reference_map_ != nullptr; }
  const Eigen::Vector3d & gnssBias() const { return gnss_bias_; }
  const std::vector<Pose> & poses() const { return poses_; }
  const Eigen::Vector3d & origin() const { return origin_; }
  /// Each session's submap directory and submaps, in the order of poses().
  std::vector<SubmapDirectory> directories() const;

private:
  /// A session's submaps and keyframes from its directory, in the map frame; `shift`: from the
  /// directory's frame to the map's.
  Session load(const std::string & directory, Eigen::Vector3d * shift) const;
  /// The voxels that the scans of the session just added see through, at the optimized poses:
  /// per submap of the session, their centres in its frame.
  std::vector<std::vector<Eigen::Vector3f>> findRemovals(
    const SessionInput & input, AddStatistics & statistics) const;
  /// Whether a finalized map holds the map frame: frozen sessions or a reference map.
  bool anchored() const { return frozenNum() > 0 || hasReference(); }
  /// The optimization parameters with the shared variables held at their last estimate (but the
  /// GNSS offset when anchored(), estimated against the finalized map).
  SubmapOptimizationParams heldParams() const;
  /// Reads the reference map; the database's tiles it has.
  void loadReference(const std::string & directory);
  /// The sessions as optimized: a frozen session's GNSS left out (its submaps are held, its GNSS
  /// would only pull the offset).
  std::vector<Session> optimizedSessions() const;
  /// Whether submap `i` (over the sessions) is of a frozen session.
  std::vector<bool> frozenSubmaps() const;
  /// The tile of a point (map frame).
  TileIndex tileOf(const Eigen::Vector3d & point) const;
  /// writeMap(), and with `update` the frozen tiles that the sessions not frozen reach.
  MapStatistics write(bool update);
  void writeSessions() const;
  void save() const;

  std::string directory_;
  Params params_;
  Eigen::Vector3d origin_ = Eigen::Vector3d::Zero();
  std::vector<std::string> names_;
  std::vector<std::string> submap_directories_;
  std::string gnss_height_;   // of the sessions (empty: none yet)
  std::vector<bool> frozen_;  // per session
  std::set<TileIndex> frozen_tiles_;
  std::unique_ptr<TileMap> reference_map_;
  std::set<TileIndex> reference_tiles_;  // the database's tiles that the reference map has
  std::vector<MapMatch> matches_;        // submap indices over the sessions
  std::vector<Session> sessions_;
  std::vector<Loop> loops_;
  std::vector<Pose> poses_;
  /// The voxels a session saw through anchored to one of its submaps (on disk, removed.bin): read
  /// only for the tiles to write, so that the memory does not grow with the sessions.
  struct RemovalGroup
  {
    size_t submap = 0;  // index over the sessions
    uint64_t first = 0;
    uint64_t num = 0;
    double radius = 0.0;  // [m]
  };
  /// Writes a session's removals (per submap of the session, from submap `first` on).
  static std::vector<RemovalGroup> writeRemovals(
    const std::string & path, size_t first,
    const std::vector<std::vector<Eigen::Vector3f>> & by_submap);
  static void writeRemovalIndex(const std::string & path, const std::vector<RemovalGroup> & groups);
  /// Calls visit(submap, centre in its frame) for the removals of the groups that select()
  /// accepts.
  void forEachRemoval(
    size_t session, const std::function<bool(const RemovalGroup &)> & select,
    const std::function<void(size_t, const Eigen::Vector3d &)> & visit) const;
  std::vector<std::vector<RemovalGroup>> removals_;  // per session
  Eigen::Vector3d gnss_bias_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond gravity_alignment_ = Eigen::Quaterniond::Identity();
};

}  // namespace mapping
}  // namespace amcl_3d

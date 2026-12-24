#include "amcl_3d_mapping/map_database.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace fs = std::filesystem;

namespace
{
std::vector<std::vector<std::string>> readRows(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot read " + path);
  }
  std::vector<std::vector<std::string>> rows;
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    std::vector<std::string> row;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ',')) {
      row.push_back(field);
    }
    rows.push_back(row);
  }
  return rows;
}

/// Writes `content` to a file next to `path`, then renames it over `path`.
void writeFile(const std::string & path, const std::string & content)
{
  const std::string temporary = path + ".tmp";
  {
    std::ofstream file(temporary);
    file << content;
    if (!file) {
      throw std::runtime_error("cannot write " + temporary);
    }
  }
  fs::rename(temporary, path);
}

std::ostringstream rowStream()
{
  std::ostringstream stream;
  stream << std::setprecision(17);
  return stream;
}

void writePose(std::ostream & stream, const Pose & pose)
{
  stream << pose.position.x() << ',' << pose.position.y() << ',' << pose.position.z() << ','
         << pose.orientation.x() << ',' << pose.orientation.y() << ',' << pose.orientation.z()
         << ',' << pose.orientation.w();
}

/// The pose of 7 columns from `first`.
Pose readPose(const std::vector<std::string> & row, size_t first)
{
  if (row.size() < first + 7) {
    throw std::runtime_error("a pose row too short");
  }
  Pose pose;
  pose.position =
    Eigen::Vector3d(std::stod(row[first]), std::stod(row[first + 1]), std::stod(row[first + 2]));
  pose.orientation = Eigen::Quaterniond(
                       std::stod(row[first + 6]), std::stod(row[first + 3]),
                       std::stod(row[first + 4]), std::stod(row[first + 5]))
                       .normalized();
  return pose;
}

std::vector<Pose> readPoses(const std::string & path)
{
  std::vector<Pose> poses;
  for (const auto & row : readRows(path)) {
    poses.push_back(readPose(row, 0));
  }
  return poses;
}

std::string posesContent(const std::vector<Pose> & poses)
{
  auto stream = rowStream();
  for (const auto & pose : poses) {
    writePose(stream, pose);
    stream << '\n';
  }
  return stream.str();
}

/// The tiles listed in `path` (x, y a row); none if it is absent.
std::set<TileIndex> readTiles(const std::string & path)
{
  std::set<TileIndex> tiles;
  if (fs::exists(path)) {
    for (const auto & row : readRows(path)) {
      tiles.insert({std::stoll(row.at(0)), std::stoll(row.at(1))});
    }
  }
  return tiles;
}

void writeTiles(const std::string & path, const std::set<TileIndex> & tiles)
{
  auto rows = rowStream();
  for (const auto & tile : tiles) {
    rows << tile.first << ',' << tile.second << '\n';
  }
  writeFile(path, rows.str());
}

bool moved(const Pose & a, const Pose & b, double translation, double rotation)
{
  return (a.position - b.position).norm() > translation ||
         a.orientation.angularDistance(b.orientation) > rotation;
}
}  // namespace

MapDatabase::MapDatabase(const std::string & directory, const Params & params)
: directory_(directory), params_(params)
{
  fs::create_directories(directory_ + "/sessions");
  if (fs::exists(directory_ + "/reference.csv")) {
    const auto rows = readRows(directory_ + "/reference.csv");
    if (rows.empty() || rows[0].empty()) {
      throw std::runtime_error("invalid " + directory_ + "/reference.csv");
    }
    loadReference((fs::absolute(directory_) / rows[0][0]).lexically_normal().string());
  }
  if (!fs::exists(directory_ + "/map_origin.csv")) {
    return;  // empty: the first session sets the origin
  }
  const auto origin = readRows(directory_ + "/map_origin.csv");
  if (origin.empty() || origin[0].size() < 3) {
    throw std::runtime_error("invalid " + directory_ + "/map_origin.csv");
  }
  origin_ =
    Eigen::Vector3d(std::stod(origin[0][0]), std::stod(origin[0][1]), std::stod(origin[0][2]));
  for (const auto & row : readRows(directory_ + "/sessions.csv")) {
    if (row.size() < 2) {
      throw std::runtime_error("invalid " + directory_ + "/sessions.csv");
    }
    names_.push_back(row[0]);
    const std::string height = row.size() > 2 ? row[2] : "ellipsoidal";
    if (!gnss_height_.empty() && height != gnss_height_) {
      throw std::runtime_error(directory_ + "/sessions.csv: GNSS heights of different references");
    }
    gnss_height_ = height;
    frozen_.push_back(row.size() > 3 && row[3] == "1");
    // relative to the database (absolute in a database written before)
    submap_directories_.push_back((fs::absolute(directory_) / row[1]).lexically_normal().string());
    Session session = load(submap_directories_.back(), nullptr);
    const std::string path = directory_ + "/sessions/" + row[0];
    for (const auto & g : readRows(path + "/gnss.csv")) {
      GnssMeasurement m;
      m.stamp = std::stoll(g.at(0));
      m.position = Eigen::Vector3d(std::stod(g.at(1)), std::stod(g.at(2)), std::stod(g.at(3)));
      for (int i = 0; i < 9; ++i) {
        m.covariance(i / 3, i % 3) = std::stod(g.at(4 + i));
      }
      session.gnss.push_back(m);
    }
    for (const auto & g : readRows(path + "/gravity.csv")) {
      // a keyframe's observation; a row of 5 columns is a database written before the
      // observations per keyframe: the submap's up in its frame (the keyframes' averaged)
      const bool averaged = g.size() == 5;
      SubmapGravity::Observation o;
      if (averaged) {
        o.up = Eigen::Vector3d(std::stod(g.at(1)), std::stod(g.at(2)), std::stod(g.at(3)));
        o.sample_num = std::stoul(g.at(4));
      } else {
        o.attitude = readPose({"0", "0", "0", g.at(1), g.at(2), g.at(3), g.at(4)}, 0).orientation;
        o.up = Eigen::Vector3d(std::stod(g.at(5)), std::stod(g.at(6)), std::stod(g.at(7)));
        o.sample_num = std::stoul(g.at(8));
      }
      const size_t submap = std::stoul(g.at(0));
      if (session.gravity.empty() || session.gravity.back().submap != submap) {
        session.gravity.push_back({submap, {}});
      }
      session.gravity.back().observations.push_back(o);
    }
    sessions_.push_back(std::move(session));
  }
  for (const auto & row : readRows(directory_ + "/loops.csv")) {
    Loop loop;
    loop.from = std::stoul(row.at(0));
    loop.to = std::stoul(row.at(1));
    loop.relative = readPose(row, 2);
    for (int i = 0; i < 36; ++i) {
      loop.information(i / 6, i % 6) = std::stod(row.at(9 + i));
    }
    loop.score = std::stod(row.at(45));
    loop.inlier_ratio = std::stod(row.at(46));
    loops_.push_back(loop);
  }
  if (fs::exists(directory_ + "/matches.csv")) {
    for (const auto & row : readRows(directory_ + "/matches.csv")) {
      MapMatch match;
      match.submap = std::stoul(row.at(0));
      match.pose = readPose(row, 1);
      for (int i = 0; i < 36; ++i) {
        match.information(i / 6, i % 6) = std::stod(row.at(8 + i));
      }
      match.score = std::stod(row.at(44));
      match.inlier_ratio = std::stod(row.at(45));
      matches_.push_back(match);
    }
  }
  poses_ = readPoses(directory_ + "/poses.csv");
  size_t submap_num = 0;
  for (const auto & session : sessions_) {
    submap_num += session.submaps.size();
  }
  if (poses_.size() != submap_num) {
    throw std::runtime_error(directory_ + "/poses.csv: a pose per submap expected");
  }
  // the indices read: submaps of the database (of the session for the gravity and the removals)
  size_t first = 0;
  for (size_t s = 0; s < sessions_.size(); ++s) {
    const size_t num = sessions_[s].submaps.size();
    for (const auto & g : sessions_[s].gravity) {
      if (g.submap >= num) {
        throw std::runtime_error("gravity.csv of " + names_[s] + ": no such submap");
      }
    }
    const std::string path = directory_ + "/sessions/" + names_[s];
    if (fs::exists(path + "/removed.csv")) {
      // a database written before the removals were grouped by submap: rewritten so
      std::vector<std::vector<Eigen::Vector3f>> by_submap(num);
      for (const auto & r : readRows(path + "/removed.csv")) {
        const size_t submap = std::stoul(r.at(0));
        if (submap < first || submap >= first + num) {
          throw std::runtime_error("removed.csv of " + names_[s] + ": no such submap");
        }
        by_submap[submap - first].push_back(
          Eigen::Vector3d(std::stod(r.at(1)), std::stod(r.at(2)), std::stod(r.at(3)))
            .cast<float>());
      }
      writeRemovals(path, first, by_submap);
      fs::remove(path + "/removed.csv");
    }
    removals_.emplace_back();
    if (fs::exists(path + "/removed_index.csv")) {
      for (const auto & r : readRows(path + "/removed_index.csv")) {
        RemovalGroup group{
          std::stoul(r.at(0)), std::stoull(r.at(1)), std::stoull(r.at(2)), std::stod(r.at(3))};
        if (group.submap < first || group.submap >= first + num) {
          throw std::runtime_error("removed_index.csv of " + names_[s] + ": no such submap");
        }
        removals_.back().push_back(group);
      }
    }
    first += num;
  }
  for (const auto & loop : loops_) {
    if (loop.from >= submap_num || loop.to >= submap_num) {
      throw std::runtime_error(directory_ + "/loops.csv: no such submap");
    }
  }
  for (const auto & match : matches_) {
    if (match.submap >= submap_num) {
      throw std::runtime_error(directory_ + "/matches.csv: no such submap");
    }
  }
  frozen_tiles_ = readTiles(directory_ + "/map/frozen_tiles.csv");
  const auto state = readRows(directory_ + "/state.csv");
  if (state.empty() || state[0].size() < 7) {
    throw std::runtime_error("invalid " + directory_ + "/state.csv");
  }
  gnss_bias_ =
    Eigen::Vector3d(std::stod(state[0][0]), std::stod(state[0][1]), std::stod(state[0][2]));
  gravity_alignment_ =
    readPose({"0", "0", "0", state[0][3], state[0][4], state[0][5], state[0][6]}, 0).orientation;
}

void MapDatabase::loadReference(const std::string & directory)
{
  reference_map_ = std::make_unique<TileMap>(directory);
  // the database's tiles that a reference tile overlaps (not only touches)
  const double size = params_.map.tile_size;
  const double margin = 1e-6 * size;
  for (const auto & tile : reference_map_->tiles()) {
    const Eigen::Vector2d low = tile.corner.array() + margin;
    const Eigen::Vector2d high = tile.corner.array() + reference_map_->tileSize() - margin;
    for (auto x = static_cast<int64_t>(std::floor(low.x() / size));
         x <= static_cast<int64_t>(std::floor(high.x() / size)); ++x) {
      for (auto y = static_cast<int64_t>(std::floor(low.y() / size));
           y <= static_cast<int64_t>(std::floor(high.y() / size)); ++y) {
        reference_tiles_.insert({x, y});
      }
    }
  }
}

void MapDatabase::setReference(const std::string & directory)
{
  if (!sessions_.empty() || hasReference()) {
    throw std::logic_error("MapDatabase::setReference: before the first session, once");
  }
  const std::string absolute = fs::absolute(directory).lexically_normal().string();
  loadReference(absolute);
  auto row = rowStream();
  row << fs::path(absolute).lexically_relative(fs::absolute(directory_).lexically_normal()).string()
      << '\n';
  writeFile(directory_ + "/reference.csv", row.str());
}

size_t MapDatabase::frozenNum() const
{
  return static_cast<size_t>(std::count(frozen_.begin(), frozen_.end(), true));
}

std::vector<Session> MapDatabase::optimizedSessions() const
{
  std::vector<Session> sessions = sessions_;
  for (size_t s = 0; s < sessions.size(); ++s) {
    if (frozen_[s]) {
      sessions[s].gnss.clear();
    }
  }
  return sessions;
}

std::vector<bool> MapDatabase::frozenSubmaps() const
{
  std::vector<bool> frozen;
  for (size_t s = 0; s < sessions_.size(); ++s) {
    frozen.insert(frozen.end(), sessions_[s].submaps.size(), frozen_[s]);
  }
  return frozen;
}

SubmapOptimizationParams MapDatabase::heldParams() const
{
  SubmapOptimizationParams params = params_.optimization;
  params.gnss_bias_mean = gnss_bias_;
  params.gnss_bias_sigma = anchored() ? params_.frozen_bias_sigma : Eigen::Vector3d::Zero();
  params.gravity_alignment_mean = gravity_alignment_;
  params.gravity_alignment_sigma.setZero();
  return params;
}

Session MapDatabase::load(const std::string & directory, Eigen::Vector3d * shift_out) const
{
  Eigen::Vector3d origin;
  Session session;
  session.submaps = readSubmaps(directory, &origin);
  session.keyframes = readKeyframes(directory);
  const Eigen::Vector3d shift = origin - origin_;
  for (auto & s : session.submaps) {
    s.origin.position += shift;
  }
  for (auto & k : session.keyframes) {
    k.pose.position += shift;
  }
  if (shift_out != nullptr) {
    *shift_out = shift;
  }
  return session;
}

std::vector<SubmapDirectory> MapDatabase::directories() const
{
  std::vector<SubmapDirectory> directories;
  for (size_t s = 0; s < sessions_.size(); ++s) {
    directories.push_back({submap_directories_[s], sessions_[s].submaps});
  }
  return directories;
}

MapDatabase::AddStatistics MapDatabase::add(const SessionInput & input)
{
  if (
    input.name.empty() || input.name.find_first_of(",/\n") != std::string::npos ||
    std::find(names_.begin(), names_.end(), input.name) != names_.end()) {
    throw std::invalid_argument("MapDatabase::add: an empty, invalid or used name: " + input.name);
  }
  if (input.gnss_height.empty() || input.gnss_height.find_first_of(",\n") != std::string::npos) {
    throw std::invalid_argument("MapDatabase::add: an empty or invalid gnss_height");
  }
  if (!gnss_height_.empty() && input.gnss_height != gnss_height_) {
    throw std::invalid_argument(
      "MapDatabase::add: GNSS heights above " + input.gnss_height + ", the database's above " +
      gnss_height_);
  }
  const std::string directory = fs::absolute(input.directory).lexically_normal().string();
  if (sessions_.empty()) {
    readSubmaps(directory, &origin_);
  }
  Eigen::Vector3d shift;
  Session session = load(directory, &shift);
  for (auto g : input.gnss) {
    g.position += shift;
    session.gnss.push_back(g);
  }
  session.gravity = input.gravity;

  AddStatistics statistics;
  statistics.submap_num = session.submaps.size();
  const size_t first = poses_.size();
  std::vector<Pose> poses = poses_;
  const Pose motion = alignToGnss(session);
  for (const auto & s : session.submaps) {
    poses.push_back(compose(motion, s.origin));
  }
  // restored if the session cannot be added
  const size_t loop_num = loops_.size();
  const size_t match_num = matches_.size();
  const std::vector<Pose> previous_poses = poses_;
  const Eigen::Vector3d previous_bias = gnss_bias_;
  const Eigen::Quaterniond previous_alignment = gravity_alignment_;
  sessions_.push_back(std::move(session));
  names_.push_back(input.name);
  submap_directories_.push_back(directory);
  frozen_.push_back(false);
  std::vector<std::vector<Eigen::Vector3f>> removed;
  try {
    // the session alone (the others held), then the submaps within local_radius of it; never the
    // frozen ones
    const bool local = (first > 0 && params_.local_radius > 0.0) || anchored();
    const SubmapOptimizationParams optimization = local ? heldParams() : params_.optimization;
    const std::vector<Session> sessions = optimizedSessions();
    const std::vector<bool> frozen = frozenSubmaps();
    std::vector<bool> fixed(poses.size(), false);
    std::fill(fixed.begin(), fixed.begin() + static_cast<std::ptrdiff_t>(first), true);
    auto start = std::chrono::steady_clock::now();
    auto result = optimizeSessions(sessions, loops_, matches_, optimization, &poses, &fixed);
    if (local) {
      for (size_t i = 0; i < first; ++i) {
        const bool near = std::any_of(
          result.poses.begin() + static_cast<std::ptrdiff_t>(first), result.poses.end(),
          [&](const Pose & pose) {
            return (pose.position - result.poses[i].position).head<2>().norm() <=
                   params_.local_radius;
          });
        fixed[i] = frozen[i] || (params_.local_radius > 0.0 && !near);
      }
    } else {
      std::fill(fixed.begin(), fixed.end(), false);
    }
    statistics.optimization_seconds +=
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    // find the session's loops and its matches to the reference map at the optimized poses,
    // optimize with them, and repeat while what is found changes (the caches freed before the
    // removals)
    std::vector<Loop> found;
    std::vector<MapMatch> matched;
    {
      LoopDetector detector(directories(), params_.loops);
      std::unique_ptr<MapMatcher> matcher;
      if (hasReference()) {
        matcher = std::make_unique<MapMatcher>(
          directory, sessions_.back().submaps, origin_, *reference_map_, params_.matching);
      }
      std::vector<std::pair<size_t, size_t>> previous;
      for (int round = 0; round < params_.rounds; ++round) {
        start = std::chrono::steady_clock::now();
        found = detector.detect(result.poses, first);
        statistics.loop_seconds +=
          std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        std::vector<std::pair<size_t, size_t>> pairs;
        for (const auto & loop : found) {
          pairs.emplace_back(loop.from, loop.to);
        }
        if (matcher) {
          start = std::chrono::steady_clock::now();
          matched = matcher->match(std::vector<Pose>(
            result.poses.begin() + static_cast<std::ptrdiff_t>(first), result.poses.end()));
          for (auto & match : matched) {
            match.submap += first;
            pairs.emplace_back(match.submap, match.submap);  // distinct from a loop's
          }
          statistics.matching_seconds +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        }
        if (pairs == previous) {
          break;  // the poses are optimized with these already
        }
        previous = pairs;
        std::vector<Loop> loops = loops_;
        loops.insert(loops.end(), found.begin(), found.end());
        std::vector<MapMatch> matches = matches_;
        matches.insert(matches.end(), matched.begin(), matched.end());
        start = std::chrono::steady_clock::now();
        result = optimizeSessions(sessions, loops, matches, optimization, &result.poses, &fixed);
        statistics.optimization_seconds +=
          std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      }
    }
    loops_.insert(loops_.end(), found.begin(), found.end());
    matches_.insert(matches_.end(), matched.begin(), matched.end());
    statistics.map_matches = matched.size();
    poses_ = result.poses;
    statistics.loop_num = found.size();
    for (const auto & loop : found) {
      statistics.cross_loops += loop.from < first ? 1 : 0;
    }
    statistics.optimization = result;
    statistics.free_num = static_cast<size_t>(std::count(fixed.begin(), fixed.end(), false));
    if (!local || anchored()) {
      gnss_bias_ = result.gnss_bias;  // estimated against the finalized map
    }
    if (!local) {
      gravity_alignment_ = result.gravity_alignment;
    }
    if (input.scans) {
      removed = findRemovals(input, statistics);
    }
  } catch (...) {
    sessions_.resize(names_.size() - 1);
    frozen_.pop_back();
    names_.pop_back();
    submap_directories_.pop_back();
    loops_.resize(loop_num);
    matches_.resize(match_num);
    poses_ = previous_poses;
    gnss_bias_ = previous_bias;
    gravity_alignment_ = previous_alignment;
    throw;
  }

  gnss_height_ = input.gnss_height;
  // the session's measurements, then what changed for all
  const std::string path = directory_ + "/sessions/" + input.name;
  fs::create_directories(path);
  const Session & added = sessions_.back();
  auto gnss = rowStream();
  for (const auto & g : added.gnss) {
    gnss << g.stamp << ',' << g.position.x() << ',' << g.position.y() << ',' << g.position.z();
    for (int i = 0; i < 9; ++i) {
      gnss << ',' << g.covariance(i / 3, i % 3);
    }
    gnss << '\n';
  }
  writeFile(path + "/gnss.csv", gnss.str());
  auto gravity = rowStream();
  for (const auto & g : added.gravity) {
    for (const auto & o : g.observations) {
      gravity << g.submap << ',' << o.attitude.x() << ',' << o.attitude.y() << ',' << o.attitude.z()
              << ',' << o.attitude.w() << ',' << o.up.x() << ',' << o.up.y() << ',' << o.up.z()
              << ',' << o.sample_num << '\n';
    }
  }
  writeFile(path + "/gravity.csv", gravity.str());
  removals_.push_back(writeRemovals(path, first, removed));
  save();
  return statistics;
}

std::vector<std::vector<Eigen::Vector3f>> MapDatabase::findRemovals(
  const SessionInput & input, AddStatistics & statistics) const
{
  const auto start = std::chrono::steady_clock::now();
  const Session & session = sessions_.back();
  const size_t first = poses_.size() - session.submaps.size();
  const std::vector<Pose> poses(poses_.begin() + static_cast<std::ptrdiff_t>(first), poses_.end());
  const auto keyframes = moveKeyframes(session.submaps, poses, session.keyframes);
  std::vector<Eigen::Vector3d> origins;
  for (const auto & k : keyframes) {
    origins.push_back(k.pose.position + k.pose.orientation * input.sensor);
  }
  auto scan = [&](size_t i) {
    ScanRays rays;
    rays.origin = origins[i];
    const Pose & pose = keyframes[i].pose;
    for (const auto & p : input.scans(i)) {
      rays.points.push_back(pose.position + pose.orientation * p);
    }
    return rays;
  };
  // the points of every session's submaps within the box
  const auto directories = this->directories();
  auto points = [&](
                  const Eigen::AlignedBox2d & box,
                  const std::function<void(const std::vector<Eigen::Vector3d> &)> & add) {
    size_t index = 0;
    std::vector<Eigen::Vector3d> points;
    for (const auto & directory : directories) {
      for (const auto & submap : directory.submaps) {
        const Pose & pose = poses_[index++];
        if (box.exteriorDistance(pose.position.head<2>()) > params_.map.submap_reach) {
          continue;
        }
        points.clear();
        for (const auto & p : readSubmapPoints(directory.path, submap.id)) {
          points.push_back(pose.position + pose.orientation * p.cast<double>());
        }
        add(points);
      }
    }
  };
  const auto changes =
    detectByRegion(params_.changes, params_.region, origins, points, scan, false);
  // each voxel in the frame of the session's nearest submap
  std::vector<std::vector<Eigen::Vector3f>> by_submap(session.submaps.size());
  const double size = params_.changes.voxel_size;
  for (const auto & voxel : changes.removed) {
    const Eigen::Vector3d centre = (voxel.cast<double>() + Eigen::Vector3d::Constant(0.5)) * size;
    size_t nearest = first;
    for (size_t i = first; i < poses_.size(); ++i) {
      if (
        (poses_[i].position - centre).squaredNorm() <
        (poses_[nearest].position - centre).squaredNorm()) {
        nearest = i;
      }
    }
    const Pose & pose = poses_[nearest];
    by_submap[nearest - first].push_back(
      (pose.orientation.conjugate() * (centre - pose.position)).cast<float>());
  }
  statistics.removed_voxels = changes.removed.size();
  statistics.change_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  return by_submap;
}

std::vector<MapDatabase::RemovalGroup> MapDatabase::writeRemovals(
  const std::string & path, size_t first,
  const std::vector<std::vector<Eigen::Vector3f>> & by_submap)
{
  std::vector<RemovalGroup> groups;
  std::ofstream points(path + "/removed.bin", std::ios::binary | std::ios::trunc);
  uint64_t row = 0;
  for (size_t i = 0; i < by_submap.size(); ++i) {
    const auto & centres = by_submap[i];
    if (centres.empty()) {
      continue;
    }
    RemovalGroup group{first + i, row, centres.size(), 0.0};
    for (const auto & c : centres) {
      group.radius = std::max(group.radius, static_cast<double>(c.norm()));
      points.write(reinterpret_cast<const char *>(c.data()), 3 * sizeof(float));
    }
    row += centres.size();
    groups.push_back(group);
  }
  points.close();
  if (!points) {
    throw std::runtime_error("cannot write " + path + "/removed.bin");
  }
  writeRemovalIndex(path, groups);
  return groups;
}

void MapDatabase::writeRemovalIndex(
  const std::string & path, const std::vector<RemovalGroup> & groups)
{
  auto index = rowStream();
  for (const auto & group : groups) {
    index << group.submap << ',' << group.first << ',' << group.num << ',' << group.radius << '\n';
  }
  writeFile(path + "/removed_index.csv", index.str());
}

void MapDatabase::forEachRemoval(
  size_t session, const std::function<bool(const RemovalGroup &)> & select,
  const std::function<void(size_t, const Eigen::Vector3d &)> & visit) const
{
  const std::string path = directory_ + "/sessions/" + names_[session] + "/removed.bin";
  std::ifstream file;
  std::vector<float> values;
  for (const auto & group : removals_[session]) {
    if (!select(group)) {
      continue;
    }
    if (!file.is_open()) {
      file.open(path, std::ios::binary);
    }
    values.resize(3 * group.num);
    file.seekg(static_cast<std::streamoff>(3 * sizeof(float) * group.first));
    file.read(
      reinterpret_cast<char *>(values.data()),
      static_cast<std::streamsize>(values.size() * sizeof(float)));
    if (!file) {
      throw std::runtime_error("cannot read " + path);
    }
    for (size_t i = 0; i < group.num; ++i) {
      visit(group.submap, Eigen::Vector3d(values[3 * i], values[3 * i + 1], values[3 * i + 2]));
    }
  }
}

void MapDatabase::forEachRemovedVoxel(
  const std::function<void(size_t, const Eigen::Vector3d &)> & visit) const
{
  for (size_t s = 0; s < removals_.size(); ++s) {
    forEachRemoval(
      s, [](const RemovalGroup &) { return true; },
      [&](size_t submap, const Eigen::Vector3d & point) {
        const Pose & pose = poses_[submap];
        visit(s, pose.position + pose.orientation * point);
      });
  }
}

void MapDatabase::writeSessions() const
{
  auto sessions = rowStream();
  for (size_t s = 0; s < names_.size(); ++s) {
    sessions << names_[s] << ','
             << fs::path(submap_directories_[s])
                  .lexically_relative(fs::absolute(directory_).lexically_normal())
                  .string()
             << ',' << gnss_height_ << ',' << (frozen_[s] ? 1 : 0) << '\n';
  }
  writeFile(directory_ + "/sessions.csv", sessions.str());
}

SubmapOptimizationResult MapDatabase::optimizeAll(const std::optional<Eigen::Vector3d> & bias_mean)
{
  SubmapOptimizationParams params = params_.optimization;
  std::vector<bool> fixed = frozenSubmaps();
  if (anchored()) {
    params.gnss_bias_mean = gnss_bias_;
    params.gnss_bias_sigma = params_.frozen_bias_sigma;
  } else {
    params.gnss_bias_mean = bias_mean.value_or(gnss_bias_);
  }
  const auto result =
    optimizeSessions(optimizedSessions(), loops_, matches_, params, &poses_, &fixed);
  poses_ = result.poses;
  gnss_bias_ = result.gnss_bias;
  gravity_alignment_ = result.gravity_alignment;
  save();
  return result;
}

SubmapOptimizationResult MapDatabase::remove(const std::string & name)
{
  const auto found = std::find(names_.begin(), names_.end(), name);
  if (found == names_.end()) {
    throw std::invalid_argument("MapDatabase::remove: no session " + name);
  }
  const auto s = static_cast<size_t>(found - names_.begin());
  if (frozen_[s]) {
    throw std::logic_error("MapDatabase::remove: " + name + " is frozen (finalized)");
  }
  size_t first = 0;
  for (size_t i = 0; i < s; ++i) {
    first += sessions_[i].submaps.size();
  }
  const size_t num = sessions_[s].submaps.size();
  const size_t end = first + num;

  // the tiles it was written into, where it was written: its points' and what it saw through
  // (the points of the others it left out); listed first, so that a write after a failure here
  // still rewrites them
  const std::string map = directory_ + "/map";
  std::vector<Pose> written;
  if (fs::exists(map + "/poses.csv")) {
    written = readPoses(map + "/poses.csv");
    std::set<TileIndex> stale = readTiles(map + "/stale_tiles.csv");
    for (size_t i = first; i < end && i < written.size(); ++i) {
      const auto tiles = submapTiles(
        submap_directories_[s], sessions_[s].submaps[i - first].id, written[i], origin_,
        params_.map.tile_size);
      stale.insert(tiles.begin(), tiles.end());
    }
    forEachRemoval(
      s, [](const RemovalGroup &) { return true; },
      [&](size_t submap, const Eigen::Vector3d & point) {
        if (submap < written.size()) {
          const Pose & pose = written[submap];
          stale.insert(tileOf(pose.position + pose.orientation * point));
        }
      });
    writeTiles(map + "/stale_tiles.csv", stale);
  }

  // the indices over the sessions of those after it move down by its submaps
  auto inside = [&](size_t i) { return i >= first && i < end; };
  auto shifted = [&](size_t i) { return i < first ? i : i - num; };
  loops_.erase(
    std::remove_if(
      loops_.begin(), loops_.end(),
      [&](const Loop & loop) { return inside(loop.from) || inside(loop.to); }),
    loops_.end());
  for (auto & loop : loops_) {
    loop.from = shifted(loop.from);
    loop.to = shifted(loop.to);
  }
  matches_.erase(
    std::remove_if(
      matches_.begin(), matches_.end(),
      [&](const MapMatch & match) { return inside(match.submap); }),
    matches_.end());
  for (auto & match : matches_) {
    match.submap = shifted(match.submap);
  }
  const auto at = [](size_t i) { return static_cast<std::ptrdiff_t>(i); };
  poses_.erase(poses_.begin() + at(first), poses_.begin() + at(end));
  sessions_.erase(sessions_.begin() + at(s));
  names_.erase(names_.begin() + at(s));
  submap_directories_.erase(submap_directories_.begin() + at(s));
  frozen_.erase(frozen_.begin() + at(s));
  removals_.erase(removals_.begin() + at(s));
  for (size_t t = s; t < removals_.size(); ++t) {
    for (auto & group : removals_[t]) {
      group.submap -= num;
    }
    writeRemovalIndex(directory_ + "/sessions/" + names_[t], removals_[t]);
  }
  if (sessions_.empty()) {
    gnss_height_.clear();  // the next session's
  }
  save();
  if (written.size() > first) {
    written.erase(written.begin() + at(first), written.begin() + at(std::min(end, written.size())));
    writeFile(map + "/poses.csv", posesContent(written));
  }
  fs::remove_all(directory_ + "/sessions/" + name);
  if (frozenNum() == sessionNum()) {
    return {};  // nothing to move
  }
  return optimizeAll();
}

void MapDatabase::save() const
{
  auto origin = rowStream();
  origin << origin_.x() << ',' << origin_.y() << ',' << origin_.z() << '\n';
  writeFile(directory_ + "/map_origin.csv", origin.str());
  auto loops = rowStream();
  for (const auto & loop : loops_) {
    loops << loop.from << ',' << loop.to << ',';
    writePose(loops, loop.relative);
    for (int i = 0; i < 36; ++i) {
      loops << ',' << loop.information(i / 6, i % 6);
    }
    loops << ',' << loop.score << ',' << loop.inlier_ratio << '\n';
  }
  writeFile(directory_ + "/loops.csv", loops.str());
  if (hasReference()) {
    auto matches = rowStream();
    for (const auto & match : matches_) {
      matches << match.submap << ',';
      writePose(matches, match.pose);
      for (int i = 0; i < 36; ++i) {
        matches << ',' << match.information(i / 6, i % 6);
      }
      matches << ',' << match.score << ',' << match.inlier_ratio << '\n';
    }
    writeFile(directory_ + "/matches.csv", matches.str());
  }
  writeFile(directory_ + "/poses.csv", posesContent(poses_));
  auto state = rowStream();
  state << gnss_bias_.x() << ',' << gnss_bias_.y() << ',' << gnss_bias_.z() << ','
        << gravity_alignment_.x() << ',' << gravity_alignment_.y() << ',' << gravity_alignment_.z()
        << ',' << gravity_alignment_.w() << '\n';
  writeFile(directory_ + "/state.csv", state.str());
  auto keyframes = rowStream();
  size_t first = 0;
  for (size_t s = 0; s < sessions_.size(); ++s) {
    const auto & session = sessions_[s];
    const std::vector<Pose> poses(
      poses_.begin() + static_cast<std::ptrdiff_t>(first),
      poses_.begin() + static_cast<std::ptrdiff_t>(first + session.submaps.size()));
    for (const auto & k : moveKeyframes(session.submaps, poses, session.keyframes)) {
      keyframes << s << ',' << k.stamp << ',' << k.submap << ',';
      writePose(keyframes, k.pose);
      keyframes << '\n';
    }
    first += session.submaps.size();
  }
  writeFile(directory_ + "/keyframes.csv", keyframes.str());
  // last: the sessions it lists are complete
  writeSessions();
}

TileIndex MapDatabase::tileOf(const Eigen::Vector3d & point) const
{
  const Eigen::Vector3d absolute = point + origin_;
  return TileIndex{
    static_cast<int64_t>(std::floor(absolute.x() / params_.map.tile_size)),
    static_cast<int64_t>(std::floor(absolute.y() / params_.map.tile_size))};
}

MapDatabase::MapStatistics MapDatabase::write(bool update)
{
  const auto start = std::chrono::steady_clock::now();
  const std::string map = directory_ + "/map";
  fs::create_directories(map);
  const std::vector<Pose> written =
    fs::exists(map + "/poses.csv") ? readPoses(map + "/poses.csv") : std::vector<Pose>{};
  // the tiles of a session removed, of the submaps added or moved, and of the removals anchored
  // to them, where they were and where they are
  const bool stale = fs::exists(map + "/stale_tiles.csv");  // removed after the write
  std::set<TileIndex> tiles = readTiles(map + "/stale_tiles.csv");
  MapStatistics statistics;
  std::vector<bool> changed(poses_.size(), false);
  size_t index = 0;
  for (size_t s = 0; s < sessions_.size(); ++s) {
    for (const auto & submap : sessions_[s].submaps) {
      const Pose & pose = poses_[index];
      const bool added = index >= written.size();
      if (added || moved(written[index], pose, params_.moved_translation, params_.moved_rotation)) {
        changed[index] = true;
        ++statistics.moved_submaps;
        for (const Pose * at : {added ? nullptr : &written[index], &pose}) {
          if (at != nullptr) {
            const auto touched =
              submapTiles(submap_directories_[s], submap.id, *at, origin_, params_.map.tile_size);
            tiles.insert(touched.begin(), touched.end());
          }
        }
      }
      ++index;
    }
  }
  for (size_t s = 0; s < removals_.size(); ++s) {
    forEachRemoval(
      s, [&](const RemovalGroup & group) { return changed[group.submap]; },
      [&](size_t submap, const Eigen::Vector3d & point) {
        const Pose & pose = poses_[submap];
        tiles.insert(tileOf(pose.position + pose.orientation * point));
        if (submap < written.size()) {
          const Pose & before = written[submap];
          tiles.insert(tileOf(before.position + before.orientation * point));
        }
      });
  }
  // with `update`, the frozen tiles that the sessions not frozen reach: their points' and what
  // they saw through
  std::set<TileIndex> updated;
  if (update) {
    auto frozenTile = [&](const TileIndex & tile) {
      if (frozen_tiles_.count(tile) > 0) {
        updated.insert(tile);
      }
    };
    size_t first = 0;
    for (size_t s = 0; s < sessions_.size(); ++s) {
      if (!frozen_[s]) {
        for (size_t i = 0; i < sessions_[s].submaps.size(); ++i) {
          for (const auto & tile : submapTiles(
                 submap_directories_[s], sessions_[s].submaps[i].id, poses_[first + i], origin_,
                 params_.map.tile_size)) {
            frozenTile(tile);
          }
        }
        forEachRemoval(
          s, [](const RemovalGroup &) { return true; },
          [&](size_t submap, const Eigen::Vector3d & point) {
            const Pose & pose = poses_[submap];
            frozenTile(tileOf(pose.position + pose.orientation * point));
          });
      }
      first += sessions_[s].submaps.size();
    }
  }
  for (const auto * kept : {&frozen_tiles_, &reference_tiles_}) {
    for (const auto & tile : *kept) {
      tiles.erase(tile);
    }
  }
  tiles.insert(updated.begin(), updated.end());
  statistics.updated_tiles = updated.size();
  if (!tiles.empty()) {
    // the latest session that saw through each voxel of the tiles
    const MapChangeDetector voxels(params_.changes);
    std::unordered_map<Eigen::Vector3i, size_t, VoxelKeyHash> latest;
    // the groups whose removals can fall in a tile to write (within their radius of it)
    auto reaches = [&](const RemovalGroup & group) {
      const Eigen::Vector2d centre = poses_[group.submap].position.head<2>() + origin_.head<2>();
      return std::any_of(tiles.begin(), tiles.end(), [&](const TileIndex & tile) {
        const Eigen::AlignedBox2d box(
          Eigen::Vector2d(tile.first, tile.second) * params_.map.tile_size,
          Eigen::Vector2d(tile.first + 1, tile.second + 1) * params_.map.tile_size);
        return box.exteriorDistance(centre) <= group.radius;
      });
    };
    for (size_t s = 0; s < removals_.size(); ++s) {
      forEachRemoval(s, reaches, [&](size_t submap, const Eigen::Vector3d & point) {
        const Pose & pose = poses_[submap];
        const Eigen::Vector3d p = pose.position + pose.orientation * point;
        if (tiles.count(tileOf(p)) > 0) {
          auto & session = latest[voxels.voxelOf(p)];
          session = std::max(session, s);
        }
      });
    }
    auto keep = [&](size_t session, const Eigen::Vector3d & p) {
      const auto found = latest.find(voxels.voxelOf(p));
      return found == latest.end() || found->second < session;
    };
    statistics.tiles = writeTileMap(
      directories(), poses_, origin_, map, params_.map, &tiles,
      latest.empty() ? std::function<bool(size_t, const Eigen::Vector3d &)>() : keep);
  }
  // the pose each submap was last written at: a submap that moved less than the thresholds keeps
  // its, so that small moves add up until it is rewritten
  std::vector<Pose> recorded = poses_;
  for (size_t i = 0; i < written.size() && i < recorded.size(); ++i) {
    if (!changed[i]) {
      recorded[i] = written[i];
    }
  }
  writeFile(map + "/poses.csv", posesContent(recorded));
  if (stale) {
    fs::remove(map + "/stale_tiles.csv");
  }
  statistics.seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  return statistics;
}

MapDatabase::MapStatistics MapDatabase::freeze(bool update)
{
  const MapStatistics statistics = write(update);
  size_t index = 0;
  for (size_t s = 0; s < sessions_.size(); ++s) {
    for (const auto & submap : sessions_[s].submaps) {
      const auto tiles = submapTiles(
        submap_directories_[s], submap.id, poses_[index++], origin_, params_.map.tile_size);
      frozen_tiles_.insert(tiles.begin(), tiles.end());
    }
  }
  std::fill(frozen_.begin(), frozen_.end(), true);
  writeTiles(directory_ + "/map/frozen_tiles.csv", frozen_tiles_);
  writeSessions();
  return statistics;
}

}  // namespace mapping
}  // namespace amcl_3d

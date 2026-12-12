#include "amcl_3d_core/global_search/branch_and_bound_search.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "../parallel_for.hpp"
#include "amcl_3d_core/scan_filter.hpp"

namespace amcl_3d
{
namespace
{
/// The rotated scan of one yaw on every level: the distinct voxel indices floor(p / w_k) of its
/// points and how many points each holds.
struct RotatedScan
{
  double yaw;
  int point_num;
  std::vector<std::vector<std::pair<Eigen::Vector3i, int>>> levels;
};

struct Node
{
  int bound;  // points in occupied voxels: exact at level 0, an upper bound above
  int level;
  int yaw;                      // index into the rotated scans
  Eigen::Vector3i translation;  // in voxels of the level

  bool operator<(const Node & other) const
  {
    // best bound first; on a tie the finer node, to reach the leaves first
    if (bound != other.bound) {
      return bound < other.bound;
    }
    return level > other.level;
  }
};

/// The scan voxels lie within the scan's range of the origin: 21 bits per axis suffice.
uint64_t packIndex(const Eigen::Vector3i & v)
{
  constexpr uint64_t kMask = (uint64_t{1} << 21) - 1;
  constexpr int kOffset = 1 << 20;
  return (static_cast<uint64_t>(v.x() + kOffset) & kMask) << 42 |
         (static_cast<uint64_t>(v.y() + kOffset) & kMask) << 21 |
         (static_cast<uint64_t>(v.z() + kOffset) & kMask);
}

/// The best `capacity` leaves found so far that are distinct from each other (by distance or
/// yaw), shared by the search threads; its bar prunes the nodes that cannot enter it.
class CandidateList
{
public:
  struct Entry
  {
    Eigen::Vector3d position;
    double yaw;
    int count;
  };

  CandidateList(size_t capacity, int min_count, double min_distance, double min_yaw)
  : capacity_(capacity), min_distance_(min_distance), min_yaw_(min_yaw), bar_(min_count)
  {
  }

  /// Nodes bounded below this cannot add a candidate.
  int bar() const { return bar_.load(std::memory_order_relaxed); }

  /// Keeps a leaf if it beats the candidates it is not distinct from (replacing them) and the
  /// list is not full of better ones.
  void offer(const Eigen::Vector3d & position, double yaw, int count)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (count < bar_) {
      return;
    }
    const auto similar = [&](const Entry & e) {
      return (e.position - position).head<2>().norm() < min_distance_ &&
             std::abs(std::remainder(e.yaw - yaw, 2.0 * M_PI)) < min_yaw_;
    };
    for (const Entry & e : entries_) {
      if (similar(e) && e.count >= count) {
        return;
      }
    }
    entries_.erase(std::remove_if(entries_.begin(), entries_.end(), similar), entries_.end());
    entries_.push_back(Entry{position, yaw, count});
    std::sort(entries_.begin(), entries_.end(), [](const Entry & a, const Entry & b) {
      return a.count > b.count;
    });
    if (entries_.size() > capacity_) {
      entries_.resize(capacity_);
    }
    if (entries_.size() == capacity_) {
      bar_ = std::max(bar_.load(), entries_.back().count + 1);
    }
  }

  std::vector<Entry> sorted() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return entries_;
  }

private:
  size_t capacity_;
  double min_distance_;
  double min_yaw_;
  std::atomic<int> bar_;
  mutable std::mutex mutex_;
  std::vector<Entry> entries_;
};

/// Points of `scan` in occupied voxels at `translation`, or any count below `bar` once the
/// remaining points cannot lift it to `bar` (the node is pruned either way).
int countInOccupied(
  const MultiResolutionVoxelMap & map, const RotatedScan & scan, int level,
  const Eigen::Vector3i & translation, int bar = 0)
{
  const auto & voxels = scan.levels[static_cast<size_t>(level)];
  int count = 0;
  int remaining = scan.point_num;
  for (const auto & [voxel, points] : voxels) {
    if (map.occupied(static_cast<size_t>(level), voxel + translation)) {
      count += points;
    } else if (count + (remaining - points) < bar) {
      return count;
    }
    remaining -= points;
  }
  return count;
}

/// Whether the translations below `node` (a box of 2^level voxels of level 0) meet the region.
bool intersects(const Node & node, double voxel_size, const Eigen::AlignedBox3d & region)
{
  const Eigen::Vector3d min = node.translation.cast<double>() * voxel_size;
  const Eigen::AlignedBox3d box(min, min + Eigen::Vector3d::Constant(voxel_size));
  return box.intersects(region);
}
}  // namespace

SearchRegion SearchRegion::around(const Eigen::Vector3d & center, double radius, double half_height)
{
  SearchRegion region;
  const Eigen::Vector3d half(radius, radius, half_height);
  region.positions = Eigen::AlignedBox3d(center - half, center + half);
  return region;
}

BranchAndBoundSearch::BranchAndBoundSearch(
  std::shared_ptr<const MultiResolutionVoxelMap> map, const Params & params)
: map_(std::move(map)), params_(params)
{
  if (!map_) {
    throw std::invalid_argument("BranchAndBoundSearch: no map");
  }
  if (!(params_.yaw_step >= 0.0) || params_.max_point_num == 0 || params_.max_candidate_num == 0) {
    throw std::invalid_argument(
      "BranchAndBoundSearch: yaw_step must not be negative, max_point_num and "
      "max_candidate_num must be positive");
  }
}

std::vector<Eigen::Vector3d> BranchAndBoundSearch::searchedPoints(const PointCloud & scan) const
{
  // one point per map voxel, thinned evenly
  ScanFilter::Params filter_params;
  filter_params.voxel_size = map_->resolution();
  if (params_.max_range > 0.0) {
    filter_params.max_range = params_.max_range;
  }
  std::vector<Eigen::Vector3d> points = ScanFilter(filter_params).apply(scan);
  if (points.size() > params_.max_point_num) {
    std::vector<Eigen::Vector3d> thinned;
    thinned.reserve(params_.max_point_num);
    for (size_t i = 0; i < params_.max_point_num; ++i) {
      thinned.push_back(points[i * points.size() / params_.max_point_num]);
    }
    points.swap(thinned);
  }
  return points;
}

double BranchAndBoundSearch::score(const PointCloud & scan, const Pose & pose) const
{
  const std::vector<Eigen::Vector3d> points = searchedPoints(scan);
  if (points.empty()) {
    return 0.0;
  }
  // on the grid of the candidates: the best of the 8 grid translations around the position
  const Eigen::Matrix3d rotation = pose.orientation.toRotationMatrix();
  const double resolution = map_->resolution();
  const Eigen::Vector3i corner = (pose.position / resolution).array().floor().cast<int>();
  size_t best = 0;
  for (int i = 0; i < 8; ++i) {
    const Eigen::Vector3i translation = corner + Eigen::Vector3i(i & 1, (i >> 1) & 1, (i >> 2) & 1);
    size_t count = 0;
    for (const Eigen::Vector3d & p : points) {
      const Eigen::Vector3i voxel = (rotation * p / resolution).array().floor().cast<int>();
      if (map_->occupied(0, voxel + translation)) {
        ++count;
      }
    }
    best = std::max(best, count);
  }
  return static_cast<double>(best) / static_cast<double>(points.size());
}

BranchAndBoundSearch::Result BranchAndBoundSearch::search(
  const PointCloud & scan, const Eigen::Quaterniond & attitude, const SearchRegion & region,
  std::optional<double> min_score_override) const
{
  const auto start = std::chrono::steady_clock::now();
  const auto elapsed = [&start]() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  };
  Result result;
  const MultiResolutionVoxelMap & map = *map_;
  const int top = static_cast<int>(map.levelNum()) - 1;

  // the scan in the gravity-aligned base frame
  std::vector<Eigen::Vector3d> points = searchedPoints(scan);
  for (Eigen::Vector3d & p : points) {
    p = attitude * p;
  }
  result.point_num = points.size();
  if (points.empty() || region.positions.isEmpty()) {
    return result;
  }
  const int min_score = std::max(
    1, static_cast<int>(std::ceil(
         std::max(params_.min_score, min_score_override.value_or(0.0)) *
         static_cast<double>(points.size()))));

  // yaws: the farthest point moves by about one voxel per step
  double max_range = 0.0;
  for (const Eigen::Vector3d & p : points) {
    max_range = std::max(max_range, p.head<2>().norm());
  }
  const double yaw_step = params_.yaw_step > 0.0
                            ? params_.yaw_step
                            : std::clamp(map.resolution() / std::max(max_range, 1.0), 1e-3, 0.1);
  const double yaw_span = std::max(0.0, region.max_yaw - region.min_yaw);
  const int yaw_num = std::max(
    1, static_cast<int>(std::ceil(yaw_span / yaw_step - 1e-9)) +
         (yaw_span < 2.0 * M_PI - 1e-9 ? 1 : 0));
  result.yaw_num = static_cast<size_t>(yaw_num);
  std::vector<RotatedScan> rotated(static_cast<size_t>(yaw_num));
  parallelFor(yaw_num, params_.thread_num, [&](int64_t i) {
    RotatedScan & r = rotated[static_cast<size_t>(i)];
    r.yaw = region.min_yaw + static_cast<double>(i) * yaw_step;
    r.point_num = static_cast<int>(points.size());
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(r.yaw, Eigen::Vector3d::UnitZ()).matrix();
    r.levels.resize(map.levelNum());
    for (size_t level = 0; level < map.levelNum(); ++level) {
      const double size = map.voxelSize(level);
      std::unordered_map<uint64_t, std::pair<Eigen::Vector3i, int>> voxels;
      for (const Eigen::Vector3d & p : points) {
        const Eigen::Vector3i v = (rotation * p / size).array().floor().cast<int>();
        const uint64_t key = packIndex(v);
        auto & entry = voxels.try_emplace(key, v, 0).first->second;
        ++entry.second;
      }
      r.levels[level].reserve(voxels.size());
      for (const auto & entry : voxels) {
        r.levels[level].push_back(entry.second);
      }
    }
  });

  // roots: the top level voxels of translations that meet the region, for every yaw
  const double top_size = map.voxelSize(static_cast<size_t>(top));
  const Eigen::Vector3i first = (region.positions.min() / top_size).array().floor().cast<int>();
  const Eigen::Vector3i last = (region.positions.max() / top_size).array().floor().cast<int>();
  std::vector<Node> roots;
  for (int yaw = 0; yaw < yaw_num; ++yaw) {
    for (int x = first.x(); x <= last.x(); ++x) {
      for (int y = first.y(); y <= last.y(); ++y) {
        for (int z = first.z(); z <= last.z(); ++z) {
          roots.push_back(Node{0, top, yaw, Eigen::Vector3i(x, y, z)});
        }
      }
    }
  }
  parallelFor(static_cast<int64_t>(roots.size()), params_.thread_num, [&](int64_t i) {
    Node & node = roots[static_cast<size_t>(i)];
    node.bound =
      countInOccupied(map, rotated[static_cast<size_t>(node.yaw)], top, node.translation);
  });
  std::sort(roots.begin(), roots.end(), [](const Node & a, const Node & b) { return b < a; });

  // depth first from the most promising root, the most promising child first (as Cartographer):
  // good leaves come early and raise the bar that prunes the rest; the roots run in parallel
  CandidateList candidates(
    params_.max_candidate_num, min_score, params_.min_candidate_distance,
    params_.min_candidate_yaw);
  std::atomic<size_t> node_num{roots.size()};
  std::atomic<bool> timed_out{false};
  parallelForDynamic(static_cast<int64_t>(roots.size()), params_.thread_num, [&](int64_t r) {
    std::vector<Node> stack{roots[static_cast<size_t>(r)]};
    size_t expanded = 0;
    while (!stack.empty()) {
      if ((++expanded & 255) == 0 && params_.timeout > 0.0 && elapsed() > params_.timeout) {
        timed_out = true;
      }
      if (timed_out) {
        return;
      }
      const Node node = stack.back();
      stack.pop_back();
      if (node.bound < candidates.bar()) {
        continue;
      }
      const RotatedScan & scan = rotated[static_cast<size_t>(node.yaw)];
      if (node.level == 0) {
        const Eigen::Vector3d position = node.translation.cast<double>() * map.resolution();
        if (region.positions.contains(position)) {
          candidates.offer(position, scan.yaw, node.bound);
        }
        continue;
      }
      const int level = node.level - 1;
      const double size = map.voxelSize(static_cast<size_t>(level));
      std::array<Node, 8> children;
      size_t child_num = 0;
      for (int i = 0; i < 8; ++i) {
        Node child{
          0, level, node.yaw,
          2 * node.translation + Eigen::Vector3i(i & 1, (i >> 1) & 1, (i >> 2) & 1)};
        if (!intersects(child, size, region.positions)) {
          continue;
        }
        child.bound = countInOccupied(map, scan, level, child.translation, candidates.bar());
        if (child.bound >= candidates.bar()) {
          children[child_num++] = child;
        }
      }
      node_num += 8;
      // the best child on top of the stack
      std::sort(children.begin(), children.begin() + static_cast<long>(child_num));
      stack.insert(stack.end(), children.begin(), children.begin() + static_cast<long>(child_num));
    }
  });
  result.node_num = node_num;
  result.timed_out = timed_out;
  for (const auto & found : candidates.sorted()) {
    PoseCandidate candidate;
    candidate.pose.position = found.position;
    candidate.pose.orientation =
      Eigen::Quaterniond(Eigen::AngleAxisd(found.yaw, Eigen::Vector3d::UnitZ())) * attitude;
    candidate.score = static_cast<double>(found.count) / static_cast<double>(points.size());
    result.candidates.push_back(candidate);
  }
  result.seconds = elapsed();
  return result;
}

}  // namespace amcl_3d

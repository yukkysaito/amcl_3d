#include "amcl_3d_mapping/pose_graph.hpp"

#include <Eigen/Geometry>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>

#include "amcl_3d_core/math.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace
{
constexpr double kRotationLength = 10.0;  // [m] per rad, to compare steps

using Clock = std::chrono::steady_clock;
double seconds(Clock::time_point since)
{
  return std::chrono::duration<double>(Clock::now() - since).count();
}

Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

/// The inverse of the right Jacobian of SO(3) at `phi`.
Eigen::Matrix3d inverseRightJacobian(const Eigen::Vector3d & phi)
{
  const double theta = phi.norm();
  const Eigen::Matrix3d k = skew(phi);
  if (theta < 1e-6) {
    return Eigen::Matrix3d::Identity() + 0.5 * k;
  }
  const double c =
    1.0 / (theta * theta) - (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta));
  return Eigen::Matrix3d::Identity() + 0.5 * k + c * k * k;
}

struct Prior
{
  size_t node;
  Pose mean;
  Matrix6d information;
  bool robust;
  double weight = 1.0;
};

struct Between
{
  size_t from;
  size_t to;
  Pose measured;
  Matrix6d information;
  bool robust;
  double weight = 1.0;
};

struct Gravity
{
  size_t node;
  std::vector<PoseGraph::GravityObservation> observations;  // unit ups, weights summing to 1
  Eigen::Matrix3d information;
  bool robust;
  double weight = 1.0;
};

struct Position
{
  size_t node;
  Eigen::Vector3d offset;
  Eigen::Vector3d measured;
  Eigen::Matrix3d information;
  bool robust;
  double weight = 1.0;
};

/// Residual and Jacobians of a between factor: localDifference(relative pose, measured).
void betweenTerms(
  const Pose & from, const Pose & to, const Pose & measured, Vector6d & residual, Matrix6d & j_from,
  Matrix6d & j_to)
{
  const Eigen::Matrix3d ri = from.orientation.toRotationMatrix();
  const Eigen::Matrix3d rz_t = measured.orientation.toRotationMatrix().transpose();
  const Eigen::Vector3d p = ri.transpose() * (to.position - from.position);
  const Eigen::Matrix3d r = ri.transpose() * to.orientation.toRotationMatrix();
  residual.head<3>() = rz_t * (p - measured.position);
  residual.tail<3>() = logMap(Eigen::Quaterniond(rz_t * r));
  const Eigen::Matrix3d jr = inverseRightJacobian(residual.tail<3>());
  j_from.setZero();
  j_from.block<3, 3>(0, 0) = -rz_t;
  j_from.block<3, 3>(0, 3) = rz_t * skew(p);
  j_from.block<3, 3>(3, 3) = -jr * r.transpose();
  j_to.setZero();
  j_to.block<3, 3>(0, 0) = rz_t * r;
  j_to.block<3, 3>(3, 3) = jr;
}

/// Geman-McClure weight under graduated non-convexity: (mu c^2 / (e + mu c^2))^2 for the squared
/// Mahalanobis distance e.
double gncWeight(double e, double threshold_squared, double mu)
{
  const double s = mu * threshold_squared;
  const double w = s / (e + s);
  return w * w;
}
}  // namespace

struct PoseGraph::Impl
{
  std::vector<Pose> poses;
  Eigen::Vector3d bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias_sigma = Eigen::Vector3d::Zero();  // 0: fixed
  Eigen::Quaterniond alignment = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond alignment_mean = Eigen::Quaterniond::Identity();
  Eigen::Vector3d alignment_sigma = Eigen::Vector3d::Zero();  // 0: fixed
  std::vector<Prior> priors;
  std::vector<Between> betweens;
  std::vector<Position> positions;
  std::vector<Gravity> gravities;

  // The normal equations: variables are the nodes (6 each), then the position bias (3) and the
  // gravity alignment (3). Dense blocks of the lower triangle, written into a sparse matrix of
  // fixed pattern.
  struct Block
  {
    size_t row;  // variable
    size_t column;
    Matrix6d value;
    std::vector<Eigen::Index> value_index;  // per column of the block: its first value
  };
  std::vector<Block> blocks;
  std::map<std::pair<size_t, size_t>, size_t> block_of;
  Eigen::SparseMatrix<double> hessian;
  Eigen::VectorXd gradient;

  size_t variableNum() const { return poses.size() + 2; }
  size_t biasVariable() const { return poses.size(); }
  size_t alignmentVariable() const { return poses.size() + 1; }
  size_t dimension(size_t variable) const { return variable < poses.size() ? 6 : 3; }
  Eigen::Index offset(size_t variable) const
  {
    const size_t n = poses.size();
    return static_cast<Eigen::Index>(variable <= n ? variable * 6 : n * 6 + (variable - n) * 3);
  }

  Block & block(size_t a, size_t b)
  {
    return blocks[block_of.at({std::max(a, b), std::min(a, b)})];
  }

  void buildPattern()
  {
    blocks.clear();
    block_of.clear();
    auto use = [&](size_t a, size_t b) {
      const auto key = std::make_pair(std::max(a, b), std::min(a, b));
      if (block_of.emplace(key, blocks.size()).second) {
        blocks.push_back({key.first, key.second, Matrix6d::Zero(), {}});
      }
    };
    for (size_t v = 0; v < variableNum(); ++v) {
      use(v, v);
    }
    for (const auto & f : betweens) {
      use(f.from, f.to);
    }
    for (const auto & f : positions) {
      use(f.node, biasVariable());
    }
    for (const auto & f : gravities) {
      use(f.node, alignmentVariable());
    }
    std::vector<Eigen::Triplet<double>> triplets;
    for (const auto & b : blocks) {
      for (size_t c = 0; c < dimension(b.column); ++c) {
        for (size_t r = 0; r < dimension(b.row); ++r) {
          const Eigen::Index row = offset(b.row) + static_cast<Eigen::Index>(r);
          const Eigen::Index column = offset(b.column) + static_cast<Eigen::Index>(c);
          if (row >= column) {
            triplets.emplace_back(row, column, 0.0);
          }
        }
      }
    }
    const Eigen::Index n = offset(alignmentVariable()) + 3;
    hessian.resize(n, n);
    hessian.setFromTriplets(triplets.begin(), triplets.end());
    hessian.makeCompressed();
    for (auto & b : blocks) {
      b.value_index.clear();
      for (size_t c = 0; c < dimension(b.column); ++c) {
        const Eigen::Index column = offset(b.column) + static_cast<Eigen::Index>(c);
        // the first row of the block stored in this column (the diagonal for a diagonal block)
        const Eigen::Index first =
          offset(b.row) + (b.row == b.column ? static_cast<Eigen::Index>(c) : 0);
        const int * begin = hessian.innerIndexPtr() + hessian.outerIndexPtr()[column];
        const int * end = hessian.innerIndexPtr() + hessian.outerIndexPtr()[column + 1];
        b.value_index.push_back(
          hessian.outerIndexPtr()[column] + (std::lower_bound(begin, end, first) - begin));
      }
    }
    gradient.resize(n);
  }

  /// Adds w J_a^T Omega J_b to the block (a, b) (and its transpose for b < a).
  template <int R, int A, int B>
  void addTerm(
    size_t a, const Eigen::Matrix<double, R, A> & ja, size_t b,
    const Eigen::Matrix<double, R, B> & jb, const Eigen::Matrix<double, R, R> & omega_w)
  {
    Block & block_ab = block(a, b);
    if (a >= b) {
      block_ab.value.topLeftCorner<A, B>() += ja.transpose() * omega_w * jb;
    } else {
      block_ab.value.topLeftCorner<B, A>() += jb.transpose() * omega_w * ja;
    }
  }

  /// The prior of a shared variable (deviation `residual` from its mean, Jacobian the identity):
  /// adds its terms and returns its cost; an axis of sigma 0 is held (its row and column those of
  /// the identity, no gradient).
  double sharedPrior(
    size_t variable, const Eigen::Vector3d & residual, const Eigen::Vector3d & sigma)
  {
    double cost = 0.0;
    Block & diagonal = block(variable, variable);
    for (int axis = 0; axis < 3; ++axis) {
      const Eigen::Index index = offset(variable) + axis;
      if (sigma[axis] > 0.0) {
        const double information = 1.0 / (sigma[axis] * sigma[axis]);
        diagonal.value(axis, axis) += information;
        gradient[index] += information * residual[axis];
        cost += 0.5 * information * residual[axis] * residual[axis];
      } else {
        for (auto & b : blocks) {
          if (b.row == variable) {
            b.value.row(axis).setZero();
          }
        }
        diagonal.value.col(axis).setZero();
        diagonal.value(axis, axis) = 1.0;
        gradient[index] = 0.0;
      }
    }
    return cost;
  }

  /// Linearizes every factor at the current estimate: fills `hessian` and `gradient`; returns the
  /// cost.
  double linearize()
  {
    for (auto & b : blocks) {
      b.value.setZero();
    }
    gradient.setZero();
    double cost = 0.0;
    for (const auto & f : priors) {
      const Pose & x = poses[f.node];
      Vector6d r;
      r.head<3>() = f.mean.orientation.conjugate() * (x.position - f.mean.position);
      r.tail<3>() = logMap(f.mean.orientation.conjugate() * x.orientation);
      Matrix6d j = Matrix6d::Zero();
      j.block<3, 3>(0, 0) = (f.mean.orientation.conjugate() * x.orientation).toRotationMatrix();
      j.block<3, 3>(3, 3) = inverseRightJacobian(r.tail<3>());
      const Matrix6d omega = f.weight * f.information;
      addTerm<6, 6, 6>(f.node, j, f.node, j, omega);
      gradient.segment<6>(offset(f.node)) += j.transpose() * omega * r;
      cost += 0.5 * r.dot(omega * r);
    }
    for (const auto & f : betweens) {
      Vector6d r;
      Matrix6d j_from, j_to;
      betweenTerms(poses[f.from], poses[f.to], f.measured, r, j_from, j_to);
      const Matrix6d omega = f.weight * f.information;
      addTerm<6, 6, 6>(f.from, j_from, f.from, j_from, omega);
      addTerm<6, 6, 6>(f.to, j_to, f.to, j_to, omega);
      addTerm<6, 6, 6>(f.to, j_to, f.from, j_from, omega);
      gradient.segment<6>(offset(f.from)) += j_from.transpose() * omega * r;
      gradient.segment<6>(offset(f.to)) += j_to.transpose() * omega * r;
      cost += 0.5 * r.dot(omega * r);
    }
    for (const auto & f : positions) {
      const Pose & x = poses[f.node];
      const Eigen::Matrix3d rotation = x.orientation.toRotationMatrix();
      const Eigen::Vector3d r = x.position + rotation * f.offset + bias - f.measured;
      Eigen::Matrix<double, 3, 6> j;
      j.block<3, 3>(0, 0) = rotation;
      j.block<3, 3>(0, 3) = -rotation * skew(f.offset);
      const Eigen::Matrix3d omega = f.weight * f.information;
      const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
      addTerm<3, 6, 6>(f.node, j, f.node, j, omega);
      addTerm<3, 3, 6>(biasVariable(), identity, f.node, j, omega);
      addTerm<3, 3, 3>(biasVariable(), identity, biasVariable(), identity, omega);
      gradient.segment<6>(offset(f.node)) += j.transpose() * omega * r;
      gradient.segment<3>(offset(biasVariable())) += omega * r;
      cost += 0.5 * r.dot(omega * r);
    }
    for (const auto & f : gravities) {
      Eigen::Vector3d h;
      Eigen::Matrix3d j_alignment;
      const Eigen::Vector3d r = gravityResidual(f, h, &j_alignment);
      Eigen::Matrix<double, 3, 6> j = Eigen::Matrix<double, 3, 6>::Zero();
      j.block<3, 3>(0, 3) = skew(h);  // h = R^T e_z, R <- R Exp(w): dh = h x w
      const Eigen::Matrix3d omega = f.weight * f.information;
      addTerm<3, 6, 6>(f.node, j, f.node, j, omega);
      addTerm<3, 3, 6>(alignmentVariable(), j_alignment, f.node, j, omega);
      addTerm<3, 3, 3>(alignmentVariable(), j_alignment, alignmentVariable(), j_alignment, omega);
      gradient.segment<6>(offset(f.node)) += j.transpose() * omega * r;
      gradient.segment<3>(offset(alignmentVariable())) += j_alignment.transpose() * omega * r;
      cost += 0.5 * r.dot(omega * r);
    }
    cost += sharedPrior(biasVariable(), bias - bias_mean, bias_sigma);
    cost += sharedPrior(
      alignmentVariable(), logMap(alignment * alignment_mean.conjugate()), alignment_sigma);
    double * values = hessian.valuePtr();
    for (const auto & b : blocks) {
      for (size_t c = 0; c < dimension(b.column); ++c) {
        const size_t first = b.row == b.column ? c : 0;
        for (size_t r = first; r < dimension(b.row); ++r) {
          values[b.value_index[c] + static_cast<Eigen::Index>(r - first)] = b.value(r, c);
        }
      }
    }
    return cost;
  }

  /// The cost at the current estimate (the weights as they are).
  double cost() const
  {
    double sum = 0.0;
    for (const auto & f : priors) {
      Vector6d r = localDifference(poses[f.node], f.mean);
      sum += 0.5 * f.weight * r.dot(f.information * r);
    }
    for (const auto & f : betweens) {
      Vector6d r;
      Matrix6d j_from, j_to;
      betweenTerms(poses[f.from], poses[f.to], f.measured, r, j_from, j_to);
      sum += 0.5 * f.weight * r.dot(f.information * r);
    }
    for (const auto & f : positions) {
      const Eigen::Vector3d r = positionResidual(f);
      sum += 0.5 * f.weight * r.dot(f.information * r);
    }
    for (const auto & f : gravities) {
      Eigen::Vector3d h;
      const Eigen::Vector3d r = gravityResidual(f, h);
      sum += 0.5 * f.weight * r.dot(f.information * r);
    }
    const Eigen::Vector3d bias_residual = bias - bias_mean;
    const Eigen::Vector3d alignment_residual = logMap(alignment * alignment_mean.conjugate());
    for (int axis = 0; axis < 3; ++axis) {
      if (bias_sigma[axis] > 0.0) {
        sum += 0.5 * std::pow(bias_residual[axis] / bias_sigma[axis], 2);
      }
      if (alignment_sigma[axis] > 0.0) {
        sum += 0.5 * std::pow(alignment_residual[axis] / alignment_sigma[axis], 2);
      }
    }
    return sum;
  }

  /// The world's up seen from the node (h = R^T e_z) against the measured ups aligned
  /// (m = sum of w_k K_k A u_k), and the residual's derivative in the alignment: A <- Exp(d) A
  /// gives dm = -sum of w_k K_k (A u_k) x d.
  Eigen::Vector3d gravityResidual(
    const Gravity & f, Eigen::Vector3d & h, Eigen::Matrix3d * j_alignment = nullptr) const
  {
    h = poses[f.node].orientation.conjugate() * Eigen::Vector3d::UnitZ();
    Eigen::Vector3d m = Eigen::Vector3d::Zero();
    if (j_alignment != nullptr) {
      j_alignment->setZero();
    }
    for (const auto & o : f.observations) {
      const Eigen::Vector3d aligned = alignment * o.up;
      m += o.weight * (o.rotation * aligned);
      if (j_alignment != nullptr) {
        *j_alignment += o.weight * (o.rotation.toRotationMatrix() * skew(aligned));
      }
    }
    return h - m;
  }

  Eigen::Vector3d positionResidual(const Position & f) const
  {
    const Pose & x = poses[f.node];
    return x.position + x.orientation * f.offset + bias - f.measured;
  }

  /// Squared Mahalanobis distances of the robust factors, by kind.
  double robustDistance(const Prior & f) const
  {
    const Vector6d r = localDifference(poses[f.node], f.mean);
    return r.dot(f.information * r);
  }
  double robustDistance(const Between & f) const
  {
    Vector6d r;
    Matrix6d j_from, j_to;
    betweenTerms(poses[f.from], poses[f.to], f.measured, r, j_from, j_to);
    return r.dot(f.information * r);
  }
  double robustDistance(const Gravity & f) const
  {
    Eigen::Vector3d h;
    const Eigen::Vector3d r = gravityResidual(f, h);
    return r.dot(f.information * r);
  }
  double robustDistance(const Position & f) const
  {
    const Eigen::Vector3d r = positionResidual(f);
    return r.dot(f.information * r);
  }
};

PoseGraph::PoseGraph(const Params & params) : params_(params), impl_(std::make_unique<Impl>())
{
  if (
    params.max_iterations < 1 || !(params.convergence > 0.0) || !(params.cost_tolerance >= 0.0) ||
    !(params.robust_threshold > 0.0) || !(params.gnc_factor > 1.0)) {
    throw std::invalid_argument("PoseGraph: invalid parameters");
  }
}

PoseGraph::~PoseGraph() = default;

const char * PoseGraph::toString(Summary::Termination termination)
{
  switch (termination) {
    case Summary::Termination::kConverged:
      return "converged";
    case Summary::Termination::kIterationLimit:
      return "iteration limit";
    case Summary::Termination::kStalled:
      return "stalled";
    case Summary::Termination::kSolverFailure:
      return "solver failure";
  }
  return "";
}

size_t PoseGraph::addNode(const Pose & initial)
{
  impl_->poses.push_back(initial);
  return impl_->poses.size() - 1;
}

void PoseGraph::addPrior(size_t node, const Pose & mean, const Matrix6d & information, bool robust)
{
  impl_->priors.push_back({node, mean, information, robust});
}

void PoseGraph::addBetween(
  size_t from, size_t to, const Pose & measured, const Matrix6d & information, bool robust)
{
  impl_->betweens.push_back({from, to, measured, information, robust});
}

void PoseGraph::addPosition(
  size_t node, const Eigen::Vector3d & offset, const Eigen::Vector3d & position,
  const Eigen::Matrix3d & information, bool robust)
{
  impl_->positions.push_back({node, offset, position, information, robust});
}

void PoseGraph::setPositionBias(const Eigen::Vector3d & mean, const Eigen::Vector3d & sigma)
{
  if (!(sigma.array() >= 0.0).all()) {
    throw std::invalid_argument("PoseGraph::setPositionBias: negative deviation");
  }
  impl_->bias_mean = mean;
  impl_->bias_sigma = sigma;
  impl_->bias = mean;
}

void PoseGraph::addGravity(
  size_t node, const std::vector<GravityObservation> & observations,
  const Eigen::Matrix3d & information, bool robust)
{
  double total = 0.0;
  for (const auto & o : observations) {
    if (!o.up.allFinite() || !(o.up.norm() > 0.0) || !(o.weight >= 0.0)) {
      throw std::invalid_argument("PoseGraph::addGravity: an up direction or weight not valid");
    }
    total += o.weight;
  }
  if (!(total > 0.0)) {
    throw std::invalid_argument("PoseGraph::addGravity: no observation");
  }
  std::vector<GravityObservation> normalized = observations;
  for (auto & o : normalized) {
    o.rotation.normalize();
    o.up.normalize();
    o.weight /= total;
  }
  impl_->gravities.push_back({node, std::move(normalized), information, robust});
}

void PoseGraph::addGravity(
  size_t node, const Eigen::Vector3d & up, const Eigen::Matrix3d & information, bool robust)
{
  const std::vector<GravityObservation> observations{
    GravityObservation{Eigen::Quaterniond::Identity(), up, 1.0}};
  addGravity(node, observations, information, robust);
}

void PoseGraph::setGravityAlignment(const Eigen::Vector3d & sigma, const Eigen::Quaterniond & mean)
{
  if (!(sigma.array() >= 0.0).all()) {
    throw std::invalid_argument("PoseGraph::setGravityAlignment: negative deviation");
  }
  impl_->alignment_sigma = sigma;
  impl_->alignment_mean = mean.normalized();
  impl_->alignment = impl_->alignment_mean;
}

size_t PoseGraph::nodeNum() const { return impl_->poses.size(); }
const Pose & PoseGraph::pose(size_t node) const { return impl_->poses.at(node); }
const Eigen::Vector3d & PoseGraph::positionBias() const { return impl_->bias; }
const Eigen::Quaterniond & PoseGraph::gravityAlignment() const { return impl_->alignment; }

std::vector<bool> PoseGraph::priorInliers() const { return inliers(impl_->priors); }
std::vector<bool> PoseGraph::positionInliers() const { return inliers(impl_->positions); }
std::vector<bool> PoseGraph::betweenInliers() const { return inliers(impl_->betweens); }
std::vector<bool> PoseGraph::gravityInliers() const { return inliers(impl_->gravities); }

template <typename Factors>
std::vector<bool> PoseGraph::inliers(const Factors & factors) const
{
  const double threshold_squared = params_.robust_threshold * params_.robust_threshold;
  std::vector<bool> result;
  for (const auto & f : factors) {
    result.push_back(!f.robust || impl_->robustDistance(f) < threshold_squared);
  }
  return result;
}

PoseGraph::Summary PoseGraph::optimize()
{
  const auto start = Clock::now();
  Impl & d = *impl_;
  const size_t n = d.poses.size();
  auto check = [n](size_t node) {
    if (node >= n) {
      throw std::invalid_argument("PoseGraph: a factor's node out of range");
    }
  };
  for (const auto & f : d.priors) {
    check(f.node);
  }
  for (const auto & f : d.betweens) {
    check(f.from);
    check(f.to);
    if (f.from == f.to) {
      throw std::invalid_argument("PoseGraph: a between factor of a node with itself");
    }
  }
  for (const auto & f : d.positions) {
    check(f.node);
  }
  for (const auto & f : d.gravities) {
    check(f.node);
  }
  Summary summary;
  if (n == 0) {
    return summary;
  }
  d.buildPattern();
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower> solver;
  solver.analyzePattern(d.hessian);

  // the robust factors of every kind
  auto forEachRobust = [&](auto && function) {
    for (auto & f : d.priors) {
      if (f.robust) {
        function(f);
      }
    }
    for (auto & f : d.betweens) {
      if (f.robust) {
        function(f);
      }
    }
    for (auto & f : d.positions) {
      if (f.robust) {
        function(f);
      }
    }
    for (auto & f : d.gravities) {
      if (f.robust) {
        function(f);
      }
    }
  };
  // GNC: the control parameter from the largest robust residual down to 1 (the plain kernel)
  const double threshold_squared = params_.robust_threshold * params_.robust_threshold;
  double largest = 0.0;
  forEachRobust([&](auto & f) { largest = std::max(largest, d.robustDistance(f)); });
  double mu = std::max(1.0, 2.0 * largest / threshold_squared);
  auto updateWeights = [&]() {
    forEachRobust(
      [&](auto & f) { f.weight = gncWeight(d.robustDistance(f), threshold_squared, mu); });
  };
  updateWeights();
  summary.initial_cost = d.cost();
  if (!std::isfinite(summary.initial_cost)) {
    throw std::invalid_argument("PoseGraph::optimize: a factor or a pose is not finite");
  }

  const Eigen::Index size = d.hessian.rows();
  while (true) {
    ++summary.rounds;
    double lambda = 1e-4;
    double cost = d.linearize();
    summary.termination = Summary::Termination::kIterationLimit;
    for (int iteration = 0; iteration < params_.max_iterations; ++iteration) {
      ++summary.iterations;
      Eigen::SparseMatrix<double> damped = d.hessian;
      for (Eigen::Index i = 0; i < size; ++i) {
        damped.coeffRef(i, i) += lambda * std::max(d.hessian.coeff(i, i), 1e-6);
      }
      const auto solve_start = Clock::now();
      solver.factorize(damped);
      const Eigen::VectorXd step = solver.solve(-d.gradient);
      summary.solve_time += seconds(solve_start);
      if (solver.info() != Eigen::Success || !step.allFinite()) {
        summary.termination = Summary::Termination::kSolverFailure;
        break;
      }
      const std::vector<Pose> poses = d.poses;
      const Eigen::Vector3d bias = d.bias;
      const Eigen::Quaterniond alignment = d.alignment;
      double length = 0.0;
      for (size_t i = 0; i < n; ++i) {
        const Vector6d s = step.segment<6>(d.offset(i));
        d.poses[i] = retract(poses[i], s);
        length =
          std::max(length, std::max(s.head<3>().norm(), kRotationLength * s.tail<3>().norm()));
      }
      const Eigen::Vector3d bias_step = step.segment<3>(d.offset(d.biasVariable()));
      const Eigen::Vector3d alignment_step = step.segment<3>(d.offset(d.alignmentVariable()));
      d.bias += bias_step;
      d.alignment = (expMap(alignment_step) * d.alignment).normalized();
      length = std::max({length, bias_step.norm(), kRotationLength * alignment_step.norm()});
      const double candidate = d.cost();
      if (candidate <= cost) {
        lambda = std::max(lambda / 10.0, 1e-9);
        if (length < params_.convergence || cost - candidate <= params_.cost_tolerance * cost) {
          summary.termination = Summary::Termination::kConverged;
          break;
        }
        cost = d.linearize();
      } else {
        d.poses = poses;
        d.bias = bias;
        d.alignment = alignment;
        lambda *= 10.0;
        if (length < params_.convergence) {
          summary.termination = Summary::Termination::kConverged;
          break;
        }
        if (lambda > 1e8) {
          summary.termination = Summary::Termination::kStalled;
          break;
        }
      }
    }
    if (mu <= 1.0) {
      break;
    }
    mu = std::max(1.0, mu / params_.gnc_factor);
    updateWeights();
  }
  summary.final_cost = d.cost();
  forEachRobust([&](auto & f) {
    ++summary.robust_num;
    summary.robust_inliers += d.robustDistance(f) < threshold_squared ? 1 : 0;
  });
  summary.total_time = seconds(start);
  return summary;
}

}  // namespace mapping
}  // namespace amcl_3d

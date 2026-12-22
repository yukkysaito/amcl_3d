// The per point terms of ScanRegistration, shared by the CPU and the CUDA code (POD types and
// inline functions only, compiled by both the C++ compiler and nvcc).
#pragma once

#include <cmath>
#include <cstdint>

#include "distribution_table.hpp"

namespace amcl_3d
{
namespace mapping
{
namespace registration
{
/// Number of values a point contributes: the upper triangle of the 6x6 Hessian (21, row by row),
/// the gradient (6), the robust cost and whether it is an inlier.
constexpr int kTermNum = 29;
constexpr int kCost = 27;
constexpr int kInlier = 28;

/// The pose of the scan relative to the target's origin: row-major rotation, then translation.
struct Transform
{
  float rotation[9];
  float translation[3];
};

struct Settings
{
  float inverse_resolution;    // 1 / voxel size
  float clip;                  // squared Mahalanobis distance beyond which a point is an outlier
  float robust_scale_squared;  // Cauchy: rho(e) = c^2 log(1 + e / c^2)
};

/// The 7 cells searched for the nearest distribution: the cell of the point and its faces.
AMCL3D_MAPPING_HOST_DEVICE inline void neighborOffset(int index, int & dx, int & dy, int & dz)
{
  dx = index == 1 ? 1 : index == 2 ? -1 : 0;
  dy = index == 3 ? 1 : index == 4 ? -1 : 0;
  dz = index == 5 ? 1 : index == 6 ? -1 : 0;
}

/// Adds the terms of the body point (px, py, pz) to `terms`: e the squared Mahalanobis distance of
/// the transformed point to the nearest distribution of the 7 cells, the cost rho(min(e, clip)) / 2
/// (-log likelihood for a Gaussian), and, for an inlier (e < clip), the Gauss-Newton terms
/// J^T W J and J^T W res weighted by the Cauchy weight rho'(e) = 1 / (1 + e / c^2). The Jacobian is that of the perturbation of retract():
/// d(q)/d(eps) = R [I, -[p]x].
AMCL3D_MAPPING_HOST_DEVICE inline void accumulatePoint(
  const table::Table & table, const Settings & settings, const Transform & transform, float px,
  float py, float pz, float * terms)
{
  const float * r = transform.rotation;
  const float qx = r[0] * px + r[1] * py + r[2] * pz + transform.translation[0];
  const float qy = r[3] * px + r[4] * py + r[5] * pz + transform.translation[1];
  const float qz = r[6] * px + r[7] * py + r[8] * pz + transform.translation[2];
  const int64_t cx = static_cast<int64_t>(floorf(qx * settings.inverse_resolution));
  const int64_t cy = static_cast<int64_t>(floorf(qy * settings.inverse_resolution));
  const int64_t cz = static_cast<int64_t>(floorf(qz * settings.inverse_resolution));
  float e = settings.clip;
  uint32_t best = table::kNone;
  for (int k = 0; k < 7; ++k) {
    int dx, dy, dz;
    neighborOffset(k, dx, dy, dz);
    const int64_t x = cx + dx, y = cy + dy, z = cz + dz;
    if (
      x <= -table::kCellLimit || x >= table::kCellLimit || y <= -table::kCellLimit ||
      y >= table::kCellLimit || z <= -table::kCellLimit || z >= table::kCellLimit) {
      continue;
    }
    float m;
    const uint32_t index = table::nearest(table, table::packCell(x, y, z), qx, qy, qz, e, m);
    if (index != table::kNone) {
      e = m;
      best = index;
    }
  }
  const float c2 = settings.robust_scale_squared;
  terms[kCost] += 0.5f * c2 * logf(1.0f + e / c2);
  if (best == table::kNone) {
    return;
  }
  terms[kInlier] += 1.0f;
  const table::Distribution & d = table.distributions[best];
  const float * wi = d.information;
  const float w[9] = {wi[0], wi[1], wi[2], wi[1], wi[3], wi[4], wi[2], wi[4], wi[5]};
  const float res[3] = {qx - d.mean[0], qy - d.mean[1], qz - d.mean[2]};
  const float weight = 1.0f / (1.0f + e / c2);
  // J = R K, K = [I, -[p]x]: column j of J
  const float kp[3][3] = {{0.0f, pz, -py}, {-pz, 0.0f, px}, {py, -px, 0.0f}};  // -[p]x
  float j[3][6];
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      j[row][col] = r[row * 3 + col];
      j[row][3 + col] =
        r[row * 3 + 0] * kp[0][col] + r[row * 3 + 1] * kp[1][col] + r[row * 3 + 2] * kp[2][col];
    }
  }
  // W J and W res
  float wj[3][6];
  float wr[3];
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 6; ++col) {
      wj[row][col] =
        w[row * 3] * j[0][col] + w[row * 3 + 1] * j[1][col] + w[row * 3 + 2] * j[2][col];
    }
    wr[row] = w[row * 3] * res[0] + w[row * 3 + 1] * res[1] + w[row * 3 + 2] * res[2];
  }
  int index = 0;
  for (int a = 0; a < 6; ++a) {
    for (int b = a; b < 6; ++b) {
      terms[index++] += weight * (j[0][a] * wj[0][b] + j[1][a] * wj[1][b] + j[2][a] * wj[2][b]);
    }
  }
  for (int a = 0; a < 6; ++a) {
    terms[21 + a] += weight * (j[0][a] * wr[0] + j[1][a] * wr[1] + j[2][a] * wr[2]);
  }
}

}  // namespace registration
}  // namespace mapping
}  // namespace amcl_3d

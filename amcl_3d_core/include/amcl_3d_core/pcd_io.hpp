// PCD files of x, y, z points (map tiles), without PCL's io module, whose dependencies (VTK, MPI)
// do not configure everywhere.
#pragma once

#include <Eigen/Core>
#include <string>
#include <vector>

namespace amcl_3d
{
/// x, y, z of a PCD file (DATA ascii or binary, x / y / z of TYPE F), without PCL's io module,
/// whose dependencies (VTK, MPI) do not configure everywhere. Throws std::runtime_error.
std::vector<Eigen::Vector3d> readPcd(const std::string & path);
/// Writes x, y, z as a binary PCD of float32 (Autoware's map tiles). Throws std::runtime_error.
void writePcd(const std::string & path, const std::vector<Eigen::Vector3d> & points);

}  // namespace amcl_3d

#include "scan_reader.hpp"

#include <Eigen/Core>
#include <filesystem>
#include <stdexcept>

#include "amcl_3d_core/scan_deskew.hpp"

namespace autoware_dataset
{
ScanReader::ScanReader(const Dataset & dataset, bool raw) : dataset_(dataset), raw_(raw)
{
  if (raw && dataset.raw_sweeps.empty()) {
    throw std::runtime_error("no decoded LiDAR sweeps (raw_lidar/) in " + dataset.directory);
  }
  for (const auto & [stamp, twist] : dataset.twists) {
    twists_.insert(amcl_3d::Time{stamp}, twist);
  }
}

amcl_3d::PointCloud ScanReader::operator()(int64_t stamp) const
{
  if (!raw_) {
    return loadScan(dataset_, stamp);
  }
  const auto scan = loadRawScan(dataset_, stamp);
  return amcl_3d::deskewScan(
    scan.points, scan.times, amcl_3d::Time{stamp}, twists_, Eigen::Vector3d::Zero());
}

std::string scanDirectory(const std::string & dataset_directory, const std::string & scans)
{
  if (scans == "autoware") {
    return "scans";
  }
  if (scans == "dense" || std::filesystem::is_directory(dataset_directory + "/scans_dense")) {
    return "scans_dense";
  }
  return "scans";
}

}  // namespace autoware_dataset

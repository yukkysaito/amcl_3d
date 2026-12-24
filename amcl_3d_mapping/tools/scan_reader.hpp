// The scans of an Autoware dataset for the mapping tools.
#pragma once

#include <cstdint>
#include <string>

#include "amcl_3d_core/twist_history.hpp"
#include "amcl_3d_core/types.hpp"
#include "autoware_dataset.hpp"

namespace autoware_dataset
{
/// The scans of a dataset by stamp, in the base frame: those of its scan directory, or with
/// `raw` its decoded LiDAR sweeps deskewed with its twists.
class ScanReader
{
public:
  /// Throws std::runtime_error for `raw` without decoded sweeps.
  ScanReader(const Dataset & dataset, bool raw);
  amcl_3d::PointCloud operator()(int64_t stamp) const;

private:
  const Dataset & dataset_;
  bool raw_;
  amcl_3d::TwistHistory twists_;
};

/// The scan directory to load `dataset_directory` with for the tools' `scans` option (none,
/// autoware, dense, raw): scans/ (Autoware's localization input) for autoware, else scans_dense/
/// (the concatenated clouds) when the dataset has them, as bags may lack the former; raw merges the
/// sweeps at these stamps.
std::string scanDirectory(const std::string & dataset_directory, const std::string & scans);

}  // namespace autoware_dataset

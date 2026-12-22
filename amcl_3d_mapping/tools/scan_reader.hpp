// The scans of an Autoware dataset for the mapping tools.
#pragma once

#include <cstdint>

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

}  // namespace autoware_dataset

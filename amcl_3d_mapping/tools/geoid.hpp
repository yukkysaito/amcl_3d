// GNSS heights made orthometric: a GNSS receiver measures heights above the ellipsoid, a map's are
// above the geoid, which is tens of metres from it and varies with the place (0.5 m across 10 km
// of Tokyo in EGM2008), so that one offset cannot convert them over a large map.
#pragma once

#include <string>
#include <utility>
#include <vector>

#include "amcl_3d_mapping/submap_optimization.hpp"

namespace amcl_3d
{
namespace mapping
{
/// Subtracts from each GNSS height the geoid height of `model` (GeographicLib's, e.g. egm2008-1,
/// from its data directory) where it was measured: at the latitude and longitude of the dataset's
/// receiver fix (navsat_*.csv, extract_autoware_dataset.py) nearest in time. Returns the lowest and
/// highest geoid height. Throws std::runtime_error without fixes, GeographicLib or the model.
std::pair<double, double> subtractGeoid(
  const std::string & dataset, const std::string & model, std::vector<GnssMeasurement> & gnss);
}  // namespace mapping
}  // namespace amcl_3d

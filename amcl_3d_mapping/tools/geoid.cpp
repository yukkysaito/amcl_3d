#include "geoid.hpp"

#include <algorithm>
#include <iterator>
#include <limits>
#include <stdexcept>

#include "autoware_dataset.hpp"

#ifdef AMCL3D_HAS_GEOGRAPHICLIB
#include <GeographicLib/Geoid.hpp>
#endif

namespace amcl_3d
{
namespace mapping
{
std::pair<double, double> subtractGeoid(
  const std::string & dataset, const std::string & model, std::vector<GnssMeasurement> & gnss)
{
  const auto fixes = autoware_dataset::loadRows(dataset, "navsat");  // sorted by stamp
  if (fixes.empty()) {
    throw std::runtime_error(
      "no receiver fix in " + dataset + " (extract_autoware_dataset.py --tables navsat)");
  }
#ifdef AMCL3D_HAS_GEOGRAPHICLIB
  const GeographicLib::Geoid geoid(model);
  std::pair<double, double> range(
    std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity());
  for (auto & m : gnss) {
    auto fix = std::lower_bound(
      fixes.begin(), fixes.end(), m.stamp,
      [](const autoware_dataset::Row & row, int64_t t) { return row.stamp < t; });
    if (
      fix == fixes.end() ||
      (fix != fixes.begin() && m.stamp - std::prev(fix)->stamp < fix->stamp - m.stamp)) {
      --fix;
    }
    const double height = geoid(fix->values.at(0), fix->values.at(1));
    m.position.z() -= height;
    range = {std::min(range.first, height), std::max(range.second, height)};
  }
  return range;
#else
  static_cast<void>(model);
  static_cast<void>(gnss);
  throw std::runtime_error("the tools were built without GeographicLib (no geoid model)");
#endif
}
}  // namespace mapping
}  // namespace amcl_3d

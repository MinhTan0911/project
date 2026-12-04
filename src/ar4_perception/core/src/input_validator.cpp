#include "ar4_core/input_validator.hpp"
#include <cmath>
#include <cstdint>
#include <limits>

namespace ar4_perception {
std::string validate(const pcl::PointCloud<pcl::PointXYZ> & c, int64_t now_ns,
  double max_age_s, double future_tolerance_s, const std::string & required_frame)
{
  if (c.header.frame_id.empty() || (!required_frame.empty() && c.header.frame_id != required_frame))
    return "Missing or unexpected source frame";
  if (c.header.stamp == 0 || now_ns <= 0)
    return "Clock or acquisition timestamp is zero";
  const double age = (static_cast<double>(now_ns) - static_cast<double>(c.header.stamp) * 1e3) / 1e9;
  if (age > max_age_s || age < -future_tolerance_s)
    return "Stale or future acquisition timestamp";
  if (!c.width || !c.height || c.points.empty())
    return "Empty cloud";
  if (static_cast<size_t>(c.width) * c.height != c.points.size())
    return "Malformed cloud layout";
  size_t finite_count = 0;
  for (const auto & pt : c.points) {
    const bool finite = std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z);
    if (!finite && c.is_dense)
      return "Dense cloud contains nonfinite XYZ";
    finite_count += finite;
  }
  return finite_count ? "" : "No finite XYZ samples";
}
}  // namespace ar4_perception

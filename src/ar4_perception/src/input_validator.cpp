#include "ar4_perception/input_validator.hpp"
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
namespace ar4_perception {
std::string validate(const sensor_msgs::msg::PointCloud2 & c, int64_t now,
  double max_age, double future_tolerance, const std::string & frame)
{
  if (c.header.frame_id.empty() || (!frame.empty() && c.header.frame_id != frame))
    return "Missing or unexpected source frame";
  if (c.header.stamp.sec < 0 || c.header.stamp.nanosec >= 1000000000u)
    return "Invalid acquisition timestamp";
  const int64_t stamp = int64_t(c.header.stamp.sec) * 1000000000LL + c.header.stamp.nanosec;
  if (stamp == 0 || now <= 0) return "Clock or acquisition timestamp is zero";
  const double age = (double(now) - double(stamp)) / 1e9;
  if (age > max_age || age < -future_tolerance) return "Stale or future acquisition timestamp";
  if (!c.width || !c.height) return "Empty cloud";
  const uint16_t endian_probe = 1;
  const bool host_big = *reinterpret_cast<const uint8_t *>(&endian_probe) == 0;
  if (c.is_bigendian != host_big) return "Unsupported endianness";
  if (!c.point_step || uint64_t(c.width) * c.point_step > c.row_step ||
      uint64_t(c.row_step) * c.height != c.data.size()) return "Malformed cloud layout";
  std::array<uint32_t, 3> offsets{};
  const std::array<std::string, 3> names{"x", "y", "z"};
  for (size_t axis = 0; axis < 3; ++axis) {
    size_t count = 0;
    for (const auto & f : c.fields) {
      if (f.name != names[axis]) continue;
      ++count;
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32 || f.count != 1 ||
          uint64_t(f.offset) + sizeof(float) > c.point_step) return "Invalid XYZ field";
      offsets[axis] = f.offset;
    }
    if (count != 1) return "Missing or duplicate XYZ field";
  }
  for (size_t a = 0; a < 3; ++a)
    for (size_t b = a + 1; b < 3; ++b)
      if (uint64_t(offsets[a]) < uint64_t(offsets[b]) + 4 &&
          uint64_t(offsets[b]) < uint64_t(offsets[a]) + 4) return "Overlapping XYZ fields";
  size_t finite_count = 0;
  for (uint32_t row = 0; row < c.height; ++row) {
    for (uint32_t col = 0; col < c.width; ++col) {
      bool finite = true;
      for (const auto offset : offsets) {
        float value;
        std::memcpy(&value, c.data.data() + size_t(row) * c.row_step +
          size_t(col) * c.point_step + offset, sizeof(value));
        finite = finite && std::isfinite(value);
      }
      // Organized depth clouds normally contain invalid samples at depth holes.
      // Preserve them for stage 1, but reject an incorrect dense flag.
      if (!finite && c.is_dense) return "Dense cloud contains nonfinite XYZ";
      finite_count += finite;
    }
  }
  return finite_count ? "" : "No finite XYZ samples";
}
}

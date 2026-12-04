#include "ar4_perception/ros_cloud.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <array>
#include <cstdint>
#include <cstring>

namespace ar4_perception {

std::string validate_layout(const sensor_msgs::msg::PointCloud2 & c) {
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
  return "";
}

std::string from_msg(const sensor_msgs::msg::PointCloud2 & msg, pcl::PointCloud<pcl::PointXYZ> & out) {
  const std::string err = validate_layout(msg);
  if (!err.empty()) return err;
  pcl::fromROSMsg(msg, out);
  return "";
}

sensor_msgs::msg::PointCloud2 to_msg(const pcl::PointCloud<pcl::PointXYZ> & c, const std_msgs::msg::Header & h) {
  sensor_msgs::msg::PointCloud2 out;
  pcl::toROSMsg(c, out);
  out.header = h;  // keep toROSMsg's width/height/row_step/is_dense: forcing height = 1 broke organized clouds
  return out;
}

}  // namespace ar4_perception

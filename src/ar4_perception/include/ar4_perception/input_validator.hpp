#pragma once
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cstdint>
#include <string>
namespace ar4_perception {
// Empty string means valid. Validation never rewrites observed data.
std::string validate(const sensor_msgs::msg::PointCloud2 & cloud,
  int64_t now_ns, double max_age_s, double future_tolerance_s,
  const std::string & required_frame);
}

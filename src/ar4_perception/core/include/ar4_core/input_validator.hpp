#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cstdint>
#include <string>

namespace ar4_perception {
// Empty string means valid. Validation never rewrites observed data.
std::string validate(const pcl::PointCloud<pcl::PointXYZ> & c,
  int64_t now_ns, double max_age_s, double future_tolerance_s,
  const std::string & required_frame);
}

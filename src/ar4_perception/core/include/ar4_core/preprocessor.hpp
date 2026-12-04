#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <array>
#include <limits>
#include <string>

namespace ar4_perception {

struct FilterConfig {
  int mean_k{20};
  double stddev{1.0}, leaf{0.003};
  // ROI box in the input (camera) frame; infinite bounds disable cropping.
  std::array<double, 3> roi_min{{-std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}};
  std::array<double, 3> roi_max{{std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()}};
  void check() const;
};

struct FilterResult {
  pcl::PointCloud<pcl::PointXYZ> cloud;
  size_t input{0}, finite{0}, roi{0}, voxel{0}, sor{0};
  double elapsed_ms{0};
  std::string error;
};

FilterResult preprocess(const pcl::PointCloud<pcl::PointXYZ> & cloud,
  const FilterConfig & config, int64_t now_ns, double max_age = .25,
  double future = .02, const std::string & frame = "");

}  // namespace ar4_perception

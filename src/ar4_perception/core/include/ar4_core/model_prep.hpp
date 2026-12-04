#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <filesystem>

namespace ar4_perception {

struct ModelConfig {
  double scale{0.001};
  double leaf{0.003};
  double normal_radius{0.006};
};

pcl::PointCloud<pcl::PointNormal> prepareModel(
  const std::filesystem::path & ply,
  const ModelConfig & cfg = {});

}  // namespace ar4_perception

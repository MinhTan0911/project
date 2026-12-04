#pragma once

#include <array>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace ar4_perception {

struct SceneConfig {
  int margin_px = 10;
  double leaf = 0.003;
  int sor_k = 50;
  double sor_std = 2.0;
  double plane_dist = 0.005;
  double plane_min_frac = 0.15;
  double floor_margin = 0.008;
  double normal_radius = 0.009;

  void check() const;
};

// Colour pixel -> depth pixel of the same ray (registered cameras that differ only in K).
cv::Point2f mapPixel(const cv::Point2f & p, const cv::Matx33d & K_color, const cv::Matx33d & K_depth);

std::array<cv::Point2f, 4> mapQuad(
    const std::array<cv::Point2f, 4> & q,
    const cv::Matx33d & K_color,
    const cv::Matx33d & K_depth);

pcl::PointCloud<pcl::PointNormal> cropScene(
    const std::array<cv::Point2f, 4> & corners,
    const cv::Mat & depth,
    const cv::Matx33d & K_depth,
    const cv::Matx33d & K_color,
    double depth_scale,
    const std::array<double, 2> & z_range,
    const SceneConfig & cfg = {});

}  // namespace ar4_perception

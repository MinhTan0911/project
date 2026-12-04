#pragma once

#include <opencv2/core.hpp>
#include <array>
#include <filesystem>
#include <string>

namespace ar4_perception {

struct Sample {
  cv::Mat color;
  cv::Mat depth;
  cv::Matx33d K{cv::Matx33d::eye()};
  double depth_scale{0.001};
  cv::Rect roi;
  std::array<double, 2> z_range{0.0, 0.0};
  std::string frame_id;
};

Sample loadSample(const std::filesystem::path & dir);

}  // namespace ar4_perception

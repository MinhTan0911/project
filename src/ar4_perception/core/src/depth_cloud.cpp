#include "ar4_core/depth_cloud.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdlib>
#include <stdexcept>

namespace ar4_perception {

void alignFrames(cv::Mat & color, cv::Mat & depth, const cv::Matx33d & K, const std::vector<double> & D, int shift_px) {
  if (color.size() != depth.size()) throw std::invalid_argument("alignFrames: colour and depth differ in size");
  if (shift_px != 0) {
    cv::Mat out = cv::Mat::zeros(depth.size(), depth.type());
    const int n = depth.cols - std::abs(shift_px);
    if (n > 0) {
      const int src = std::max(shift_px, 0), dst = std::max(-shift_px, 0);
      depth.colRange(src, src + n).copyTo(out.colRange(dst, dst + n));
    }
    depth = out;
  }
  if (std::none_of(D.begin(), D.end(), [](double d) { return d != 0; })) return;
  cv::Mat map1, map2;  // ~ms at 640x480, so rebuilt per call instead of cached
  cv::initUndistortRectifyMap(K, D, cv::noArray(), K, color.size(), CV_32FC1, map1, map2);
  cv::Mat c, d;
  cv::remap(color, c, map1, map2, cv::INTER_LINEAR);
  cv::remap(depth, d, map1, map2, cv::INTER_NEAREST);
  color = c;
  depth = d;
}

void correctDepth(cv::Mat & depth, const cv::Matx33d & K, const std::array<double, 3> & abc) {
  if (abc[0] == 0 && abc[1] == 0 && abc[2] == 0) return;
  if (depth.type() != CV_16UC1) throw std::invalid_argument("correctDepth: depth must be CV_16UC1");
  for (int v = 0; v < depth.rows; ++v) {
    auto * row = depth.ptr<uint16_t>(v);
    const double y = (v - K(1, 2)) / K(1, 1);
    for (int u = 0; u < depth.cols; ++u) {
      if (row[u] == 0) continue;
      // shortcut: linear model leaves +-3 mm by image region (quadratic: rms 2.4 mm), add terms if picks need it.
      const double g = 1 + abc[0] + abc[1] * (u - K(0, 2)) / K(0, 0) + abc[2] * y;
      if (!(g > 0.5 && g < 1.5)) throw std::invalid_argument("correctDepth: gain outside 0.5-1.5, coefficients wrong");
      row[u] = cv::saturate_cast<uint16_t>(row[u] / g);
    }
  }
}

pcl::PointCloud<pcl::PointXYZRGB> depthToCloud(
    const cv::Mat & depth,
    const cv::Matx33d & K,
    double depth_scale,
    const std::array<double, 2> & z_range,
    const cv::Mat & color,
    cv::Rect bbox) {
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  if (depth.empty()) {
    cloud.width = 0;
    cloud.height = 1;
    cloud.is_dense = true;
    return cloud;
  }

  if (depth.type() != CV_16UC1) {
    throw std::invalid_argument("depth image must be CV_16UC1");
  }

  const bool has_color = !color.empty();
  if (has_color) {
    if (color.size() != depth.size() || color.type() != CV_8UC3) {
      throw std::invalid_argument("color image must be CV_8UC3 matching depth dimensions");
    }
  }

  const double fx = K(0, 0);
  const double fy = K(1, 1);
  const double cx = K(0, 2);
  const double cy = K(1, 2);

  if (fx == 0.0 || fy == 0.0) {
    throw std::invalid_argument("K focal lengths fx and fy must be non-zero");
  }

  const cv::Rect img_rect(0, 0, depth.cols, depth.rows);
  cv::Rect roi = img_rect;
  if (bbox.width > 0 && bbox.height > 0) {
    roi = bbox & img_rect;
  }

  if (roi.empty()) {
    cloud.width = 0;
    cloud.height = 1;
    cloud.is_dense = true;
    return cloud;
  }

  cloud.points.reserve(roi.area());

  const double z_min = z_range[0];
  const double z_max = z_range[1];

  for (int v = roi.y; v < roi.y + roi.height; ++v) {
    const uint16_t * depth_row = depth.ptr<uint16_t>(v);
    const cv::Vec3b * color_row = has_color ? color.ptr<cv::Vec3b>(v) : nullptr;
    for (int u = roi.x; u < roi.x + roi.width; ++u) {
      const uint16_t d = depth_row[u];
      if (d == 0) continue;

      const double z = static_cast<double>(d) * depth_scale;
      if (z < z_min || z > z_max) continue;

      const double x = (static_cast<double>(u) - cx) * z / fx;
      const double y = (static_cast<double>(v) - cy) * z / fy;

      pcl::PointXYZRGB pt;
      pt.x = static_cast<float>(x);
      pt.y = static_cast<float>(y);
      pt.z = static_cast<float>(z);

      if (has_color) {
        const cv::Vec3b & bgr = color_row[u];
        pt.r = bgr[2];
        pt.g = bgr[1];
        pt.b = bgr[0];
      } else {
        pt.r = 255;
        pt.g = 255;
        pt.b = 255;
      }
      cloud.points.push_back(pt);
    }
  }

  cloud.width = static_cast<uint32_t>(cloud.points.size());
  cloud.height = 1;
  cloud.is_dense = true;
  return cloud;
}

}  // namespace ar4_perception

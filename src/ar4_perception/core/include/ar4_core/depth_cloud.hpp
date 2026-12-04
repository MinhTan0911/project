#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <array>
#include <vector>

namespace ar4_perception {

// Camera point (z > 0, metres) -> pixel; no distortion term: frames are undistorted by alignFrames.
inline cv::Point2f project(const cv::Matx33d & K, const Eigen::Vector3f & p) {
  return {static_cast<float>(K(0, 0) * p.x() / p.z() + K(0, 2)), static_cast<float>(K(1, 1) * p.y() / p.z() + K(1, 2))};
}

// Raw colour + registered depth (same size) -> both undistorted on one pixel grid, camera matrix K unchanged.
// shift_px moves the depth content that many columns left first: a constant depth->colour registration error in raw
// colour pixels (Astra Pro: depth lands ~6.5 px right of colour at 0.81-0.93 m, ChArUco 2026-11-23).
// D empty or all zero: no undistortion. Depth is remapped nearest-neighbour so no depth is blended across an edge.
void alignFrames(cv::Mat & color, cv::Mat & depth, const cv::Matx33d & K, const std::vector<double> & D, int shift_px);

// Systematic depth error measured against a colour reference plane (ChArUco): z_depth = z_true * (1 + a + b x + c y),
// x = (u - cx) / fx, y = (v - cy) / fy on the undistorted grid (after alignFrames). Divides it back out along each
// pixel's ray: the pixel stays, only z changes (registration already puts depth on the right pixel). {0,0,0} = off.
void correctDepth(cv::Mat & depth, const cv::Matx33d & K, const std::array<double, 3> & abc);

pcl::PointCloud<pcl::PointXYZRGB> depthToCloud(
    const cv::Mat & depth,
    const cv::Matx33d & K,
    double depth_scale,
    const std::array<double, 2> & z_range,
    const cv::Mat & color = cv::Mat(),
    cv::Rect bbox = cv::Rect());

}  // namespace ar4_perception

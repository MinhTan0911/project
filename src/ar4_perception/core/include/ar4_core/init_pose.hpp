#pragma once

#include "ar4_core/sift_detector.hpp"

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <map>
#include <optional>
#include <string>

namespace ar4_perception {

struct FaceAxes {
  Eigen::Vector3f normal;  // outward face normal, model frame
  Eigen::Vector3f right;   // model direction of the template's +x (TL->TR), model frame
};

// Face table of milk_box_180_color for the landscape templates in models/milk (TL->TR = the 120 mm axis, striped
// end_a on the left, as in models/milk/box_model.yaml). Checked 2026-11-23 by rendering each PLY face with this table
// and SIFT-matching it to the template: front/back/long_b >= 120 matches, long_a 20, mirror/180 <= 4.
// end_a/end_b: user on the real box 2026-12-01: upright with the front text reading up (+Z), end_a (expiry date, straw
// hole) is the top = +Z, end_b (QR) the bottom = -Z. In-plane sign unverified (face is 180 deg symmetric).
// The old portrait table (models/milk_synth) is the same faces turned 90 deg.
inline std::map<std::string, FaceAxes> defaultFaces() {
  return {
    {"front",  {{0, 1, 0},  {0, 0, 1}}},
    {"back",   {{0, -1, 0}, {0, 0, 1}}},
    {"long_a", {{1, 0, 0},  {0, 0, 1}}},
    {"long_b", {{-1, 0, 0}, {0, 0, 1}}},
    {"end_a",  {{0, 0, 1},  {-1, 0, 0}}},
    {"end_b",  {{0, 0, -1}, {1, 0, 0}}},
  };
}

struct InitPoseConfig {
  Eigen::Vector3f box_dims{0.045f, 0.030f, 0.120f};  // box extent along model X, Y, Z (m)
  double quad_shrink = 0.9;       // scene points are kept inside the SIFT quad shrunk to this fraction
  double plane_dist = 0.004;      // RANSAC inlier distance (m)
  int plane_max_iter = 200;
  int min_plane_points = 30;
  double min_inlier_frac = 0.5;   // plane inliers / points in quad
  double size_tol = 0.010;        // max |3D corner edge - face size| (m)
  double min_ray_cos = 0.2;       // min |n . ray|, rejects rays grazing the plane
  std::map<std::string, FaceAxes> faces = defaultFaces();

  void check() const;  // throws std::invalid_argument
};

struct InitPose {
  Eigen::Matrix4f pose;  // model -> camera_color_optical_frame, metres
  std::string face;
  int plane_inliers;
  double size_err_m;
  double pnp_rot_diff_deg;  // IPPE vs this pose, log only; -1 if IPPE failed
};

// Hybrid SIFT + depth: plane from scene points inside the SIFT quad, corners = rays hitting that plane.
// nullopt when the result is not trustworthy. Throws on an unknown det.face.
std::optional<InitPose> estimateInitPose(
  const Detection & det, const cv::Matx33d & K_color,
  const pcl::PointCloud<pcl::PointNormal> & scene, const InitPoseConfig & cfg = {});

}  // namespace ar4_perception

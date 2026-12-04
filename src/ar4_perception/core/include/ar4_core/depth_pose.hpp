#pragma once

#include "ar4_core/icp_refine.hpp"
#include "ar4_core/ppf_pose.hpp"

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace ar4_perception {

struct DepthPoseConfig {
  // Floor / walls
  double floor_dist = 0.006;       // m, RANSAC threshold of the floor plane
  double floor_min_frac = 0.2;     // floor inliers / points
  double floor_margin = 0.006;     // m, drop points closer than this to the floor
  // Known floor (n.p + d = height above it, e.g. the bin floor from TF). Set: the largest plane is the floor only within
  // floor_check_deg / floor_check_m of it (centroid height). Unset: only if it lies behind the median depth, which
  // fails on a near-empty bin seen at a tilt (the floor's own centroid sits in front of the median). estimateDepthPoses
  // throws std::runtime_error when that plane holds >= half the points and is > floor_check_deg off (camera moved / stale TF).
  std::optional<Eigen::Vector4f> expected_floor;
  double floor_check_deg = 5.0;
  double floor_check_m = 0.012;    // depth bias vs TF floor measured -1.5..-2.2 mm (2026-11-26); box tops are >= 30 mm
  int edge_px = 8;                 // drop points this close to the ROI border (bin walls)
  double explain_dist = 0.004;     // m, drop scene points explained by a known pose (8 mm cut the top of a touching twin: lost 4/6, 2026-12-04)
  // Clusters / planes
  double normal_radius = 0.009;    // m
  double cluster_tol = 0.006;      // m
  int cluster_min = 150;
  double plane_dist = 0.004;       // m
  int plane_max_iter = 200;
  int max_planes = 3;              // per cluster
  int min_plane_points = 60;
  double plane_normal_cos = 0.5;   // inlier normal must agree with the plane normal
  // Box faces
  std::array<double, 3> box_dims{0.045, 0.030, 0.120};  // model X, Y, Z extents (m)
  double size_tol = 0.008;         // m
  double max_floor_sink = 0.006;   // m, a face type whose box would reach this far under the found floor is not tried
  double min_visible_frac = 0.5;   // of the long side
  double dedup_dist = 0.02;        // m
  double min_view_cos = 0.2;       // model points seen at a flatter angle than this are left out of the ICP
  double weak_prior = 0.25;        // ICP motion along weakly constrained directions is pulled to the face-fit (also SIFT) pose
  double max_pull_fit_drop = 0.2;  // fitness the pull may cost (synthetic wrong inits lost 0.33-0.39, real boxes <= 0.14)
  IcpConfig icp = [] {
    IcpConfig c;
    c.max_trans_jump = 0.03;
    c.min_fitness = 0.5;  // neighbours hide parts of the model
    return c;
  }();

  void check() const;  // throws std::invalid_argument
};

struct DepthPose {
  Eigen::Matrix4f pose;  // model -> camera frame, metres
  double fitness;
  double rmse_m;
  int faces;             // candidates (matched box faces) that converged to this pose
  std::string source = "depth";
};

// Point-to-plane ICP drifts along motions the visible normals do not constrain (sliding along a lone face, yaw
// about its normal); depth edges then pull it off (live 2026-12-04: flat box turned 6-13 deg). There `init` (face
// rectangle or SIFT quad) is the better estimate: keeps the ICP motion only where the visible scene-supported normals
// constrain it, pulled to `init` with weight prior (per point) elsewhere.
Eigen::Matrix4f pullWeakDirections(const Eigen::Matrix4f & init, const Eigen::Matrix4f & icp,
                                   const pcl::PointCloud<pcl::PointNormal> & model,
                                   const pcl::PointCloud<pcl::PointNormal> & scene, const IcpConfig & icfg, double prior);

// pullWeakDirections on `icp` (run with withoutJump), then rescorePose with icfg's gates. nullopt also when the pull cost
// more than cfg.max_pull_fit_drop fitness: it fought the data (wrong init that ICP had rightly left).
std::optional<IcpResult> pullAndRescore(const Eigen::Matrix4f & init, const IcpResult & icp,
                                        const pcl::PointCloud<pcl::PointNormal> & model,
                                        const pcl::PointCloud<pcl::PointNormal> & scene, const IcpConfig & icfg,
                                        const DepthPoseConfig & cfg);

// Box poses from depth only. `bin` is the preprocessed cloud (metres, camera frame) of the bin ROI `roi`
// (pixels, intrinsics K); `model` is prepareModel(); `known` poses (e.g. from SIFT) are masked out first.
// `floor`, if given, is set to the floor plane n.p + d = 0 (n unit, towards the camera: n.p + d = height above the
// floor) when a floor is found, else left unchanged. `outline` (convex, pixels, empty = none): the bin walls, edge_px
// is kept from it as well as from `roi`.
std::vector<DepthPose> estimateDepthPoses(
  const pcl::PointCloud<pcl::PointXYZ> & bin, const cv::Matx33d & K, const cv::Rect & roi,
  const pcl::PointCloud<pcl::PointNormal> & model, const std::vector<Eigen::Matrix4f> & known = {},
  const DepthPoseConfig & cfg = {}, const PpfMatcher * ppf = nullptr,  // ppf: extra hypotheses, nullptr = off
  Eigen::Vector4f * floor = nullptr, const std::vector<cv::Point> & outline = {});

}  // namespace ar4_perception

#pragma once

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <optional>
#include <vector>

namespace ar4_perception {

struct IcpConfig {
  std::vector<double> max_corr{0.010, 0.005};  // max correspondence distance per stage (m), strictly decreasing
  int max_iter = 30;                           // per stage
  double trans_eps = 1e-6;
  double inlier_dist = 0.005;                  // fitness/RMSE: model point counts if a scene point is this close (m)
  double min_fitness = 0.6;
  double max_rmse = 0.003;                     // m
  double max_rot_jump_deg = 15;                // max |final - init| rotation
  double max_trans_jump = 0.025;               // max |final - init| translation (m)
  int min_points = 50;                         // min visible model points
  double min_view_cos = 0.2;                   // model points seen flatter than this (|cos| normal vs view ray) are
                                               // left out: the sensor misses them and a crop around one face has none

  void check() const;  // throws std::invalid_argument
};

struct IcpResult {
  Eigen::Matrix4f pose;  // model -> camera_color_optical_frame, metres
  double fitness;        // visible model points with a scene point within inlier_dist / visible model points
  double rmse_m;         // RMS distance of those inliers
  int iterations;        // all stages
  bool converged;
};

// |pose - init| within cfg.max_rot_jump_deg / max_trans_jump. refinePose checks it on the raw ICP pose; a caller that
// corrects that pose first (pullWeakDirections) passes a copy with the jumps off and checks the corrected pose.
bool withinJump(const Eigen::Matrix4f & init, const Eigen::Matrix4f & pose, const IcpConfig & cfg);
IcpConfig withoutJump(IcpConfig cfg);

// Re-scores a pose changed after ICP (pullWeakDirections) the way refinePose scores its result: model points visible at
// `pose` (min_view_cos), fitness / RMSE against `scene`, then the min_fitness / max_rmse / jump-from-`init` gates.
// nullopt when a gate fails; iterations = 0.
std::optional<IcpResult> rescorePose(
  const Eigen::Matrix4f & init, const Eigen::Matrix4f & pose, const pcl::PointCloud<pcl::PointNormal> & model,
  const pcl::PointCloud<pcl::PointNormal> & scene, const IcpConfig & cfg = {});

// Point-to-plane ICP of the visible part of `model` (under `init`) onto `scene` (normals toward camera).
// nullopt when not converged, fitness/RMSE bad, or the pose jumps too far from `init`. Throws on a bad cfg.
std::optional<IcpResult> refinePose(
  const Eigen::Matrix4f & init, const pcl::PointCloud<pcl::PointNormal> & model,
  const pcl::PointCloud<pcl::PointNormal> & scene, const IcpConfig & cfg = {});

}  // namespace ar4_perception

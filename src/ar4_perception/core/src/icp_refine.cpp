#include "ar4_core/icp_refine.hpp"

#include <cstdio>
#include <cstdlib>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>

#include <cmath>
#include <functional>
#include <tuple>
#include <stdexcept>

namespace ar4_perception {

using Cloud = pcl::PointCloud<pcl::PointNormal>;

void IcpConfig::check() const {
  if (max_corr.empty() || !(max_corr[0] > 0) || max_iter < 1 || !(trans_eps > 0) || !(inlier_dist > 0) ||
      !(min_fitness > 0) || min_fitness > 1 || !(max_rmse > 0) || !(max_rot_jump_deg > 0) ||
      !(max_trans_jump > 0) || min_points < 3 || !(min_view_cos >= 0) || !(min_view_cos < 1)) {
    throw std::invalid_argument("Invalid IcpConfig: parameter out of range");
  }
  for (size_t i = 1; i < max_corr.size(); ++i) {
    if (!(max_corr[i] > 0) || !(max_corr[i] < max_corr[i - 1])) {
      throw std::invalid_argument("Invalid IcpConfig: max_corr must be positive and strictly decreasing");
    }
  }
}

bool withinJump(const Eigen::Matrix4f & init, const Eigen::Matrix4f & pose, const IcpConfig & cfg) {
  const double rot = Eigen::AngleAxisf(pose.topLeftCorner<3, 3>() * init.topLeftCorner<3, 3>().transpose()).angle() * 180.0 / M_PI;
  const double trans = (pose.block<3, 1>(0, 3) - init.block<3, 1>(0, 3)).norm();
  const bool ok = rot <= cfg.max_rot_jump_deg && trans <= cfg.max_trans_jump;
  if (!ok && std::getenv("AR4_ICP_DEBUG")) {
    std::fprintf(stderr, "[icp reject] init t(mm) %.0f %.0f %.0f jump rot %.1f trans %.1f mm\n", init(0, 3) * 1000, init(1, 3) * 1000,
                 init(2, 3) * 1000, rot, trans * 1000);
  }
  return ok;
}

IcpConfig withoutJump(IcpConfig cfg) {
  cfg.max_rot_jump_deg = 180;
  cfg.max_trans_jump = 1e3;
  return cfg;
}

namespace {
// Model points (already at their pose) with a scene point within inlier_dist: share of them, RMS distance of those.
// Model side, so clutter in the scene does not count against it.
std::pair<double, double> fitRmse(const Cloud & aligned, const Cloud & scene, double inlier_dist) {
  pcl::KdTreeFLANN<pcl::PointNormal> tree;
  tree.setInputCloud(scene.makeShared());
  std::vector<int> idx(1);
  std::vector<float> d2(1);
  const float lim = static_cast<float>(inlier_dist * inlier_dist);
  size_t n = 0;
  double sum = 0;
  for (const auto & p : aligned) {
    if (tree.nearestKSearch(p, 1, idx, d2) > 0 && d2[0] <= lim) {
      ++n;
      sum += d2[0];
    }
  }
  return {aligned.empty() ? 0.0 : static_cast<double>(n) / static_cast<double>(aligned.size()), n ? std::sqrt(sum / static_cast<double>(n)) : 1e9};
}

// Model points facing the camera (at the origin) under `pose`, moved to it.
Cloud visibleAt(const Eigen::Matrix4f & pose, const Cloud & model, double min_view_cos) {
  Cloud moved, out;
  pcl::transformPointCloudWithNormals(model, moved, pose);
  for (const auto & p : moved) {
    if (p.getNormalVector3fMap().dot(p.getVector3fMap()) < -min_view_cos * p.getVector3fMap().norm()) out.push_back(p);
  }
  return out;
}
}  // namespace

std::optional<IcpResult> rescorePose(
  const Eigen::Matrix4f & init, const Eigen::Matrix4f & pose, const Cloud & model, const Cloud & scene, const IcpConfig & cfg) {
  cfg.check();
  const Cloud vis = visibleAt(pose, model, cfg.min_view_cos);
  if (static_cast<int>(vis.size()) < cfg.min_points || scene.empty()) return std::nullopt;
  IcpResult r;
  r.pose = pose;
  std::tie(r.fitness, r.rmse_m) = fitRmse(vis, scene, cfg.inlier_dist);
  r.iterations = 0;
  r.converged = true;
  if (r.fitness < cfg.min_fitness || r.rmse_m > cfg.max_rmse) {
    if (std::getenv("AR4_ICP_DEBUG")) {
      std::fprintf(stderr, "[icp reject] rescored t(mm) %.0f %.0f %.0f fit %.2f rmse %.2f mm\n", pose(0, 3) * 1000, pose(1, 3) * 1000,
                   pose(2, 3) * 1000, r.fitness, r.rmse_m * 1000);
    }
    return std::nullopt;
  }
  if (!withinJump(init, pose, cfg)) return std::nullopt;
  return r;
}

std::optional<IcpResult> refinePose(
  const Eigen::Matrix4f & init, const Cloud & model, const Cloud & scene, const IcpConfig & cfg) {
  cfg.check();
  if (scene.empty()) return std::nullopt;

  const Cloud src = visibleAt(init, model, cfg.min_view_cos);  // visible part only: the camera is at the origin
  if (static_cast<int>(src.size()) < cfg.min_points) return std::nullopt;

  pcl::IterativeClosestPointWithNormals<pcl::PointNormal, pcl::PointNormal> icp;
  icp.setInputTarget(scene.makeShared());
  icp.setMaximumIterations(cfg.max_iter);
  icp.setTransformationEpsilon(cfg.trans_eps);
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  int iterations = 0;
  bool converged = false;
  Cloud aligned;
  std::function<void(const Cloud &, const pcl::Indices &, const Cloud &, const pcl::Indices &)> count =
    [&iterations](const Cloud &, const pcl::Indices &, const Cloud &, const pcl::Indices &) { ++iterations; };
  icp.registerVisualizationCallback(count);  // called once per iteration
  for (size_t s = 0; s < cfg.max_corr.size(); ++s) {
    icp.getConvergeCriteria()->setFailureAfterMaximumIterations(s + 1 == cfg.max_corr.size());
    icp.setMaxCorrespondenceDistance(cfg.max_corr[s]);
    icp.setInputSource(src.makeShared());
    icp.align(aligned, T);
    T = icp.getFinalTransformation();
    converged = icp.hasConverged();
  }
  if (!converged) {
    if (std::getenv("AR4_ICP_DEBUG")) std::fprintf(stderr, "[icp reject] init t(mm) %.0f %.0f %.0f not converged\n", init(0, 3) * 1000, init(1, 3) * 1000, init(2, 3) * 1000);
    return std::nullopt;
  }

  pcl::transformPointCloudWithNormals(src, aligned, T);
  IcpResult r;
  r.pose = T * init;
  std::tie(r.fitness, r.rmse_m) = fitRmse(aligned, scene, cfg.inlier_dist);
  r.iterations = iterations;
  r.converged = converged;

  if (r.fitness < cfg.min_fitness || r.rmse_m > cfg.max_rmse) {
    if (std::getenv("AR4_ICP_DEBUG")) {  // AR4_ICP_DEBUG=1: why a candidate was dropped
      std::fprintf(stderr, "[icp reject] init t(mm) %.0f %.0f %.0f fit %.2f rmse %.2f mm pts %zu\n",
                   init(0, 3) * 1000, init(1, 3) * 1000, init(2, 3) * 1000, r.fitness, r.rmse_m * 1000, src.size());
    }
    return std::nullopt;
  }
  if (!withinJump(init, r.pose, cfg)) return std::nullopt;
  return r;
}

}  // namespace ar4_perception

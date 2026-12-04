#pragma once

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ppf_registration.h>

#include <filesystem>
#include <vector>

namespace ar4_perception {

struct PpfConfig {
  double scale = 0.001;           // PLY mm -> m
  double model_leaf = 0.010;      // m (5 mm: train 17 s, match minutes -- measured 2026-11-20)
  double scene_leaf = 0.008;      // m, scene voxel before matching (bounds the vote count)
  double dist_step = 0.010;       // m, >= model_leaf
  double angle_step_deg = 12;
  int scene_ref_rate = 10;        // mỗi n điểm scene lấy 1 điểm tham chiếu
  double pos_cluster = 0.010;     // m
  double rot_cluster_deg = 20;
  int max_per_cluster = 3;        // số hộp tìm trong 1 cluster
  double explain_dist = 0.008;    // m, xóa điểm scene gần hộp vừa tìm trước lần tìm tiếp
  int min_scene_points = 150;

  void check() const;  // throws std::invalid_argument
};

// Train một lần (hash map PPF của model), match nhiều lần.
class PpfMatcher {
public:
  explicit PpfMatcher(const std::filesystem::path & ply, const PpfConfig & cfg = {});
  // Tối đa max_per_cluster giả thuyết model->camera cho 1 cluster (m, normal hướng về camera). Chưa refine.
  std::vector<Eigen::Matrix4f> match(const pcl::PointCloud<pcl::PointNormal> & scene) const;

private:
  PpfConfig cfg_;
  pcl::PointCloud<pcl::PointNormal>::Ptr model_;
  pcl::PPFHashMapSearch::Ptr map_;
};

}  // namespace ar4_perception

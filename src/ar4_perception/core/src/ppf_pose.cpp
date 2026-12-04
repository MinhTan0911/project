#include "ar4_core/ppf_pose.hpp"

#include <pcl/features/ppf.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/ply_io.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <cmath>
#include <stdexcept>

namespace ar4_perception {

using Cloud = pcl::PointCloud<pcl::PointNormal>;

void PpfConfig::check() const {
  if (!(scale > 0) || !(model_leaf > 0) || !(scene_leaf > 0) || !(dist_step > 0) || !(angle_step_deg > 0) || scene_ref_rate < 1 ||
      !(pos_cluster > 0) || !(rot_cluster_deg > 0) || max_per_cluster < 1 || !(explain_dist > 0) ||
      min_scene_points < 3) {
    throw std::invalid_argument("Invalid PpfConfig: parameter out of range");
  }
}

PpfMatcher::PpfMatcher(const std::filesystem::path & ply, const PpfConfig & cfg) : cfg_(cfg), model_(new Cloud) {
  cfg_.check();
  Cloud::Ptr raw(new Cloud);  // PLY có nx/ny/nz -> normal_x/y/z
  if (pcl::io::loadPLYFile(ply.string(), *raw) < 0 || raw->empty()) {
    throw std::runtime_error("Failed to load PLY: " + ply.string());
  }
  for (auto & p : *raw) p.getVector3fMap() *= static_cast<float>(cfg_.scale);
  pcl::VoxelGrid<pcl::PointNormal> vg;
  vg.setInputCloud(raw);
  const float l = static_cast<float>(cfg_.model_leaf);
  vg.setLeafSize(l, l, l);
  Cloud vox;
  vg.filter(vox);
  for (auto p : vox) {
    // PLY normals averaged by the voxel grid: renormalize. Not snapped to box axes: measured 2026-11-20,
    // snapping made match ~8x slower (exact model features vs estimated scene normals -> few votes -> flood, see match()).
    Eigen::Vector3f n = p.getNormalVector3fMap();
    if (!n.allFinite() || n.norm() < 1e-6f) continue;
    p.getNormalVector3fMap() = n.normalized();
    model_->push_back(p);
  }
  if (model_->size() < 10) throw std::runtime_error("PPF model too sparse: " + ply.string());

  pcl::PointCloud<pcl::PPFSignature>::Ptr sig(new pcl::PointCloud<pcl::PPFSignature>);
  pcl::PPFEstimation<pcl::PointNormal, pcl::PointNormal, pcl::PPFSignature> est;
  est.setInputCloud(model_);
  est.setInputNormals(model_);
  est.compute(*sig);
  map_.reset(new pcl::PPFHashMapSearch(static_cast<float>(cfg_.angle_step_deg * M_PI / 180.0),
                                       static_cast<float>(cfg_.dist_step)));
  map_->setInputFeatureCloud(sig);
}

std::vector<Eigen::Matrix4f> PpfMatcher::match(const Cloud & scene) const {
  std::vector<Eigen::Matrix4f> out;
  // shortcut: PCL PPFRegistration floods voted_poses when a ref point gets <=1 vote (unsigned max_votes*0.9
  // truncates to 0 -> every accumulator cell is a pose -> quadratic clusterPoses) -> worst case seconds per call.
  // Bounded here by a coarse scene voxel; upgrade = own voting loop with a min-vote guard.
  Cloud::Ptr rest(new Cloud);
  {
    pcl::VoxelGrid<pcl::PointNormal> vg;
    vg.setInputCloud(scene.makeShared());
    const float l = static_cast<float>(cfg_.scene_leaf);
    vg.setLeafSize(l, l, l);
    vg.filter(*rest);
    Cloud ok;
    for (auto p : *rest) {
      Eigen::Vector3f n = p.getNormalVector3fMap();
      if (!n.allFinite() || n.norm() < 1e-6f) continue;
      p.getNormalVector3fMap() = n.normalized();
      ok.push_back(p);
    }
    rest->swap(ok);
  }
  for (int k = 0; k < cfg_.max_per_cluster && static_cast<int>(rest->size()) >= cfg_.min_scene_points; ++k) {
    pcl::PPFRegistration<pcl::PointNormal, pcl::PointNormal> reg;
    reg.setSceneReferencePointSamplingRate(static_cast<unsigned>(cfg_.scene_ref_rate));
    reg.setPositionClusteringThreshold(static_cast<float>(cfg_.pos_cluster));
    reg.setRotationClusteringThreshold(static_cast<float>(cfg_.rot_cluster_deg * M_PI / 180.0));
    reg.setSearchMethod(map_);
    reg.setInputSource(model_);
    reg.setInputTarget(rest);
    Cloud aligned;
    reg.align(aligned);
    const Eigen::Matrix4f T = reg.getFinalTransformation();
    if (!T.allFinite() || T(2, 3) <= 0) break;  // không có vote -> identity ở gốc camera
    out.push_back(T);

    // PCL chỉ trả pose tốt nhất: xóa điểm đã giải thích rồi tìm hộp kế tiếp trong cluster.
    pcl::KdTreeFLANN<pcl::PointNormal> tree;
    tree.setInputCloud(aligned.makeShared());
    std::vector<int> idx(1);
    std::vector<float> d2(1);
    Cloud::Ptr keep(new Cloud);
    const float lim = static_cast<float>(cfg_.explain_dist * cfg_.explain_dist);
    for (const auto & p : *rest) {
      if (tree.nearestKSearch(p, 1, idx, d2) > 0 && d2[0] < lim) continue;
      keep->push_back(p);
    }
    rest = keep;
  }
  return out;
}

}  // namespace ar4_perception

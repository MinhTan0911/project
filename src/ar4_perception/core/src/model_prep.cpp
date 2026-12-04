#include "ar4_core/model_prep.hpp"

#include <pcl/common/centroid.h>
#include <pcl/common/io.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/ply_io.h>
#include <pcl/search/kdtree.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace ar4_perception {

pcl::PointCloud<pcl::PointNormal> prepareModel(
  const std::filesystem::path & ply,
  const ModelConfig & cfg) {
  if (cfg.scale <= 0.0 || !std::isfinite(cfg.scale) ||
      cfg.leaf <= 0.0 || !std::isfinite(cfg.leaf) ||
      cfg.normal_radius <= 0.0 || !std::isfinite(cfg.normal_radius)) {
    throw std::runtime_error("Invalid ModelConfig: parameters must be positive and finite");
  }

  if (!std::filesystem::exists(ply)) {
    throw std::runtime_error("Model file does not exist: " + ply.string());
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>);
  if (pcl::io::loadPLYFile(ply.string(), *raw) < 0 || raw->empty()) {
    throw std::runtime_error("Failed to load PLY or cloud is empty: " + ply.string());
  }

  for (auto & pt : raw->points) {
    pt.x = static_cast<float>(pt.x * cfg.scale);
    pt.y = static_cast<float>(pt.y * cfg.scale);
    pt.z = static_cast<float>(pt.z * cfg.scale);
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setInputCloud(raw);
  const float leaf = static_cast<float>(cfg.leaf);
  vg.setLeafSize(leaf, leaf, leaf);
  vg.filter(*downsampled);
  if (downsampled->empty()) {
    throw std::runtime_error("Downsampled cloud is empty: " + ply.string());
  }

  pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal> ne;
  ne.setInputCloud(downsampled);
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
  ne.setSearchMethod(tree);
  ne.setRadiusSearch(cfg.normal_radius);

  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
  ne.compute(*normals);

  pcl::PointCloud<pcl::PointNormal> combined;
  pcl::concatenateFields(*downsampled, *normals, combined);

  Eigen::Vector4f centroid;
  pcl::compute3DCentroid(combined, centroid);

  pcl::PointCloud<pcl::PointNormal> result;
  result.reserve(combined.size());

  for (const auto & pt : combined.points) {
    if (!std::isfinite(pt.normal_x) || !std::isfinite(pt.normal_y) || !std::isfinite(pt.normal_z)) {
      continue;
    }
    const float len = std::sqrt(pt.normal_x * pt.normal_x +
                                pt.normal_y * pt.normal_y +
                                pt.normal_z * pt.normal_z);
    if (len < 1e-6f) {
      continue;
    }

    pcl::PointNormal pn = pt;
    pn.normal_x /= len;
    pn.normal_y /= len;
    pn.normal_z /= len;

    const float dx = pn.x - centroid[0];
    const float dy = pn.y - centroid[1];
    const float dz = pn.z - centroid[2];
    const float dot = pn.normal_x * dx + pn.normal_y * dy + pn.normal_z * dz;
    if (dot < 0.0f) {
      pn.normal_x = -pn.normal_x;
      pn.normal_y = -pn.normal_y;
      pn.normal_z = -pn.normal_z;
    }
    result.push_back(pn);
  }

  if (result.empty()) {
    throw std::runtime_error("All points had invalid normals in model: " + ply.string());
  }

  result.width = static_cast<uint32_t>(result.size());
  result.height = 1;
  result.is_dense = true;

  return result;
}

}  // namespace ar4_perception

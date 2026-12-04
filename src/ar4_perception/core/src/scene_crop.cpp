#include "ar4_core/scene_crop.hpp"
#include "ar4_core/depth_cloud.hpp"

#include <pcl/features/normal_3d_omp.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace ar4_perception {

void SceneConfig::check() const {
  if (margin_px <= 0 ||
      leaf <= 0.0 || !std::isfinite(leaf) ||
      sor_k <= 0 ||
      sor_std <= 0.0 || !std::isfinite(sor_std) ||
      plane_dist <= 0.0 || !std::isfinite(plane_dist) ||
      plane_min_frac <= 0.0 || plane_min_frac > 1.0 || !std::isfinite(plane_min_frac) ||
      floor_margin <= 0.0 || !std::isfinite(floor_margin) ||
      normal_radius <= 0.0 || !std::isfinite(normal_radius)) {
    throw std::invalid_argument("SceneConfig parameters must be positive and finite");
  }
}

cv::Point2f mapPixel(const cv::Point2f & p, const cv::Matx33d & K_color, const cv::Matx33d & K_depth) {
  if (K_color == K_depth) return p;
  if (K_color(0, 0) == 0.0 || K_color(1, 1) == 0.0) throw std::invalid_argument("K_color focal lengths must be non-zero");
  return {static_cast<float>(K_depth(0, 0) * (p.x - K_color(0, 2)) / K_color(0, 0) + K_depth(0, 2)),
          static_cast<float>(K_depth(1, 1) * (p.y - K_color(1, 2)) / K_color(1, 1) + K_depth(1, 2))};
}

std::array<cv::Point2f, 4> mapQuad(
    const std::array<cv::Point2f, 4> & q,
    const cv::Matx33d & K_color,
    const cv::Matx33d & K_depth) {
  std::array<cv::Point2f, 4> out;
  for (size_t i = 0; i < 4; ++i) out[i] = mapPixel(q[i], K_color, K_depth);
  return out;
}

pcl::PointCloud<pcl::PointNormal> cropScene(
    const std::array<cv::Point2f, 4> & corners,
    const cv::Mat & depth,
    const cv::Matx33d & K_depth,
    const cv::Matx33d & K_color,
    double depth_scale,
    const std::array<double, 2> & z_range,
    const SceneConfig & cfg) {
  cfg.check();

  if (depth.empty()) {
    return pcl::PointCloud<pcl::PointNormal>();
  }

  if (depth.type() != CV_16UC1) {
    throw std::invalid_argument("depth image must be CV_16UC1");
  }

  const auto quad_depth = mapQuad(corners, K_color, K_depth);

  const cv::Rect img_rect(0, 0, depth.cols, depth.rows);
  std::vector<cv::Point2f> pts_vec(quad_depth.begin(), quad_depth.end());
  const cv::Rect quad_rect = cv::boundingRect(pts_vec);
  if ((quad_rect & img_rect).empty()) {
    throw std::invalid_argument("quad is outside image bounds");
  }

  // Nới margin_px quanh tâm
  cv::Point2f center(0.0f, 0.0f);
  for (const auto & pt : quad_depth) {
    center += pt;
  }
  center *= 0.25f;

  std::vector<cv::Point> expanded_pts(4);
  for (size_t i = 0; i < 4; ++i) {
    const cv::Point2f vec = quad_depth[i] - center;
    const float len = std::hypot(vec.x, vec.y);
    cv::Point2f exp_pt = quad_depth[i];
    if (len > 1e-4f) {
      exp_pt += (vec / len) * static_cast<float>(cfg.margin_px);
    }
    expanded_pts[i] = cv::Point(static_cast<int>(std::round(exp_pt.x)),
                                static_cast<int>(std::round(exp_pt.y)));
  }

  cv::Mat mask = cv::Mat::zeros(depth.size(), CV_8UC1);
  cv::fillConvexPoly(mask, expanded_pts.data(), 4, cv::Scalar(255));

  cv::Mat masked_depth = depth.clone();
  masked_depth.setTo(0, mask == 0);

  const cv::Rect bbox = cv::boundingRect(expanded_pts);
  const auto cloud_rgb = depthToCloud(masked_depth, K_depth, depth_scale, z_range, cv::Mat(), bbox);
  if (cloud_rgb.empty()) {
    return pcl::PointCloud<pcl::PointNormal>();
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<pcl::PointXYZ>());
  cloud_xyz->points.reserve(cloud_rgb.points.size());
  for (const auto & pt : cloud_rgb.points) {
    cloud_xyz->points.emplace_back(pt.x, pt.y, pt.z);
  }
  cloud_xyz->width = static_cast<uint32_t>(cloud_xyz->points.size());
  cloud_xyz->height = 1;
  cloud_xyz->is_dense = true;

  // VoxelGrid filter
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setInputCloud(cloud_xyz);
  const float leaf = static_cast<float>(cfg.leaf);
  vg.setLeafSize(leaf, leaf, leaf);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_voxel(new pcl::PointCloud<pcl::PointXYZ>());
  vg.filter(*cloud_voxel);
  if (cloud_voxel->empty()) {
    return pcl::PointCloud<pcl::PointNormal>();
  }

  // StatisticalOutlierRemoval
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_sor(new pcl::PointCloud<pcl::PointXYZ>());
  if (cloud_voxel->points.size() > static_cast<size_t>(cfg.sor_k)) {  // SOR needs sor_k neighbours + the point
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud_voxel);
    sor.setMeanK(cfg.sor_k);
    sor.setStddevMulThresh(cfg.sor_std);
    sor.filter(*cloud_sor);
  } else {
    *cloud_sor = *cloud_voxel;
  }
  if (cloud_sor->empty()) {
    return pcl::PointCloud<pcl::PointNormal>();
  }

  // Bỏ sàn: SACSegmentation
  struct PlaneCandidate {
    Eigen::Vector4f coeffs;
    float centroid_z;
  };

  std::vector<PlaneCandidate> planes;
  pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZ>(*cloud_sor));
  const size_t total_points = cloud_sor->points.size();
  const size_t min_inliers = static_cast<size_t>(std::ceil(cfg.plane_min_frac * static_cast<double>(total_points)));

  for (int iter = 0; iter < 2; ++iter) {
    if (current_cloud->points.size() < min_inliers) break;

    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(cfg.plane_dist);
    seg.setMaxIterations(1000);
    seg.setInputCloud(current_cloud);

    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.size() < min_inliers) {
      break;
    }

    float sum_z = 0.0f;
    for (int idx : inliers->indices) {
      sum_z += current_cloud->points[idx].z;
    }
    const float mean_z = sum_z / static_cast<float>(inliers->indices.size());

    Eigen::Vector4f p_coeffs(coefficients->values[0],
                             coefficients->values[1],
                             coefficients->values[2],
                             coefficients->values[3]);
    planes.push_back({p_coeffs, mean_z});

    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(current_cloud);
    extract.setIndices(inliers);
    extract.setNegative(true);
    pcl::PointCloud<pcl::PointXYZ>::Ptr remaining(new pcl::PointCloud<pcl::PointXYZ>());
    extract.filter(*remaining);
    current_cloud = remaining;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_no_floor(new pcl::PointCloud<pcl::PointXYZ>());
  if (planes.empty()) {
    cloud_no_floor = cloud_sor;
  } else {
    auto floor_it = std::max_element(planes.begin(), planes.end(),
        [](const PlaneCandidate & a, const PlaneCandidate & b) {
          return a.centroid_z < b.centroid_z;
        });

    Eigen::Vector4f f_coeffs = floor_it->coeffs;
    const float norm = f_coeffs.head<3>().norm();
    if (norm > 1e-6f) {
      f_coeffs /= norm;
    }
    if (f_coeffs[3] < 0.0f) {
      f_coeffs = -f_coeffs;
    }
    auto dist = [&](const pcl::PointXYZ & pt) {
      return f_coeffs[0] * pt.x + f_coeffs[1] * pt.y + f_coeffs[2] * pt.z + f_coeffs[3];
    };

    // The farthest plane is the floor only if the SIFT quad's own points sit above it; otherwise (no floor in the
    // margin, or a lower box) it is the target face itself and must be kept.
    std::vector<float> in_quad;
    for (const auto & pt : cloud_sor->points) {
      if (cv::pointPolygonTest(pts_vec, project(K_depth, pt.getVector3fMap()), false) >= 0) in_quad.push_back(dist(pt));
    }
    bool is_floor = false;
    if (!in_quad.empty()) {
      auto mid = in_quad.begin() + static_cast<std::ptrdiff_t>(in_quad.size() / 2);
      std::nth_element(in_quad.begin(), mid, in_quad.end());
      is_floor = *mid >= static_cast<float>(cfg.floor_margin);
    }

    if (!is_floor) {
      cloud_no_floor = cloud_sor;
    } else {
      cloud_no_floor->points.reserve(cloud_sor->points.size());
      for (const auto & pt : cloud_sor->points) {
        if (dist(pt) >= static_cast<float>(cfg.floor_margin)) {
          cloud_no_floor->points.push_back(pt);
        }
      }
      cloud_no_floor->width = static_cast<uint32_t>(cloud_no_floor->points.size());
      cloud_no_floor->height = 1;
      cloud_no_floor->is_dense = true;
    }
  }

  if (cloud_no_floor->empty()) {
    return pcl::PointCloud<pcl::PointNormal>();
  }

  // Normal Estimation
  pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal> ne;
  ne.setInputCloud(cloud_no_floor);
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
  ne.setSearchMethod(tree);
  ne.setRadiusSearch(cfg.normal_radius);
  ne.setViewPoint(0.0f, 0.0f, 0.0f);

  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());
  ne.compute(*normals);

  pcl::PointCloud<pcl::PointNormal> result;
  result.points.reserve(cloud_no_floor->points.size());

  for (size_t i = 0; i < cloud_no_floor->points.size(); ++i) {
    const auto & pt = cloud_no_floor->points[i];
    const auto & n = normals->points[i];
    if (std::isfinite(n.normal_x) && std::isfinite(n.normal_y) && std::isfinite(n.normal_z)) {
      const float len = std::sqrt(n.normal_x * n.normal_x +
                                  n.normal_y * n.normal_y +
                                  n.normal_z * n.normal_z);
      if (len < 1e-6f) continue;

      pcl::PointNormal pn;
      pn.x = pt.x;
      pn.y = pt.y;
      pn.z = pt.z;
      pn.normal_x = n.normal_x / len;
      pn.normal_y = n.normal_y / len;
      pn.normal_z = n.normal_z / len;
      pn.curvature = n.curvature;

      const float dot = pn.normal_x * (-pn.x) + pn.normal_y * (-pn.y) + pn.normal_z * (-pn.z);
      if (dot < 0.0f) {
        pn.normal_x = -pn.normal_x;
        pn.normal_y = -pn.normal_y;
        pn.normal_z = -pn.normal_z;
      }

      result.points.push_back(pn);
    }
  }

  result.width = static_cast<uint32_t>(result.points.size());
  result.height = 1;
  result.is_dense = true;

  return result;
}

}  // namespace ar4_perception

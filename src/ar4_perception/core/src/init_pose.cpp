#include "ar4_core/init_pose.hpp"

#include "ar4_core/depth_cloud.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <cmath>
#include <stdexcept>

namespace ar4_perception {

namespace {
bool unit(const Eigen::Vector3f & v) { return std::abs(v.norm() - 1.0f) < 1e-3f; }
}  // namespace

void InitPoseConfig::check() const {
  if (!(box_dims.minCoeff() > 0) || !(quad_shrink > 0) || quad_shrink > 1 || !(plane_dist > 0) ||
      plane_max_iter < 1 || min_plane_points < 3 || !(min_inlier_frac > 0) || min_inlier_frac > 1 ||
      !(size_tol > 0) || !(min_ray_cos > 0) || min_ray_cos >= 1) {
    throw std::invalid_argument("Invalid InitPoseConfig: parameter out of range");
  }
  if (faces.empty()) throw std::invalid_argument("Invalid InitPoseConfig: faces is empty");
  for (const auto & [name, f] : faces) {
    if (!unit(f.normal) || !unit(f.right) || std::abs(f.normal.dot(f.right)) > 1e-3f) {
      throw std::invalid_argument("Invalid InitPoseConfig: face '" + name + "' needs unit, orthogonal normal/right");
    }
  }
}

std::optional<InitPose> estimateInitPose(
  const Detection & det, const cv::Matx33d & K_color,
  const pcl::PointCloud<pcl::PointNormal> & scene, const InitPoseConfig & cfg) {
  cfg.check();
  const auto it = cfg.faces.find(det.face);
  if (it == cfg.faces.end()) throw std::invalid_argument("estimateInitPose: unknown face '" + det.face + "'");
  const FaceAxes & fa = it->second;
  const Eigen::Vector3f up = fa.normal.cross(fa.right);  // template "up" in the model
  const float W = fa.right.cwiseAbs().dot(cfg.box_dims), H = up.cwiseAbs().dot(cfg.box_dims),
              thick = fa.normal.cwiseAbs().dot(cfg.box_dims);

  // 1. scene points inside the shrunk quad
  cv::Point2f ctr(0, 0);
  for (const auto & c : det.corners) ctr += c * 0.25f;
  std::vector<cv::Point2f> quad;
  for (const auto & c : det.corners) quad.push_back(ctr + (c - ctr) * static_cast<float>(cfg.quad_shrink));
  pcl::PointCloud<pcl::PointXYZ>::Ptr pts(new pcl::PointCloud<pcl::PointXYZ>);
  for (const auto & p : scene) {
    if (!(p.z > 0)) continue;
    if (cv::pointPolygonTest(quad, project(K_color, p.getVector3fMap()), false) >= 0) pts->push_back(pcl::PointXYZ(p.x, p.y, p.z));
  }
  if (static_cast<int>(pts->size()) < cfg.min_plane_points) return std::nullopt;

  // 2. plane, normal toward the camera (n . p < 0)
  pcl::SACSegmentation<pcl::PointXYZ> seg;
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(cfg.plane_dist);
  seg.setMaxIterations(cfg.plane_max_iter);
  seg.setOptimizeCoefficients(true);
  seg.setInputCloud(pts);
  pcl::PointIndices inl;
  pcl::ModelCoefficients coef;
  seg.segment(inl, coef);
  if (coef.values.size() < 4 || static_cast<int>(inl.indices.size()) < cfg.min_plane_points ||
      inl.indices.size() < cfg.min_inlier_frac * pts->size()) {
    return std::nullopt;
  }
  Eigen::Vector3f n(coef.values[0], coef.values[1], coef.values[2]);
  float d = coef.values[3];
  const float len = n.norm();
  n /= len;
  d /= len;
  // RANSAC on a thin strip can lock onto a tilted plane; re-fit (PCA) on the points near the current plane.
  int n_in = static_cast<int>(inl.indices.size());
  for (int k = 0; k < 3; ++k) {
    Eigen::Vector3d m = Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector3d> v;
    for (const auto & p : *pts) {
      if (std::abs(n.dot(p.getVector3fMap()) + d) <= cfg.plane_dist) { v.push_back(p.getVector3fMap().cast<double>()); m += v.back(); }
    }
    if (static_cast<int>(v.size()) < cfg.min_plane_points) return std::nullopt;
    m /= static_cast<double>(v.size());
    Eigen::Matrix3d S = Eigen::Matrix3d::Zero();
    for (const auto & q : v) S += (q - m) * (q - m).transpose();
    const Eigen::Vector3f nn = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(S).eigenvectors().col(0).cast<float>();
    n = nn.dot(n) < 0 ? -nn : nn;
    d = -n.dot(m.cast<float>());
    n_in = static_cast<int>(v.size());
  }
  if (n_in < cfg.min_inlier_frac * pts->size()) return std::nullopt;
  if (d < 0) { n = -n; d = -d; }  // n.p + d = 0 with d > 0  <=>  n.p < 0

  // 3. corners = rays hitting the plane
  Eigen::Vector3f P[4];
  const Eigen::Matrix3d Ki = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(K_color.val).inverse();
  for (int i = 0; i < 4; ++i) {
    const Eigen::Vector3f r = (Ki * Eigen::Vector3d(det.corners[i].x, det.corners[i].y, 1.0)).cast<float>();
    const float nr = n.dot(r);
    if (std::abs(nr) < cfg.min_ray_cos * r.norm()) return std::nullopt;
    P[i] = r * (-d / nr);
  }
  // size check: TL TR BR BL; width edges TL-TR, BL-BR, height edges TL-BL, TR-BR
  const double w = 0.5 * ((P[1] - P[0]).norm() + (P[2] - P[3]).norm());
  const double h = 0.5 * ((P[3] - P[0]).norm() + (P[2] - P[1]).norm());
  const double size_err = std::max(std::abs(w - W), std::abs(h - H));
  if (size_err > cfg.size_tol) return std::nullopt;

  const Eigen::Vector3f c = 0.25f * (P[0] + P[1] + P[2] + P[3]);
  // In-plane axis from both edge pairs (vector sum = weighted by edge length): the long edges dominate, so a
  // 1 px corner error costs far less than with the short edges alone.
  Eigen::Vector3f x = (P[1] - P[0]) + (P[2] - P[3]) + ((P[0] - P[3]) + (P[1] - P[2])).cross(n);
  x -= x.dot(n) * n;
  if (x.norm() < 1e-6f) return std::nullopt;
  x.normalize();
  Eigen::Matrix3f C, M;
  C << x, n.cross(x), n;
  M << fa.right, up, fa.normal;
  const Eigen::Matrix3f R = C * M.transpose();

  InitPose out;
  out.pose = Eigen::Matrix4f::Identity();
  out.pose.block<3, 3>(0, 0) = R;
  out.pose.block<3, 1>(0, 3) = c - 0.5f * thick * n;
  out.face = det.face;
  out.plane_inliers = n_in;
  out.size_err_m = size_err;

  // 4. IPPE, log only: pick the solution whose normal is closest to the depth normal
  out.pnp_rot_diff_deg = -1;
  const Eigen::Vector3f cm = fa.normal * (thick / 2);
  const Eigen::Vector3f mc[4] = {cm - fa.right * (W / 2) + up * (H / 2), cm + fa.right * (W / 2) + up * (H / 2),
                                 cm + fa.right * (W / 2) - up * (H / 2), cm - fa.right * (W / 2) - up * (H / 2)};
  std::vector<cv::Point3f> obj;
  for (const auto & v : mc) obj.emplace_back(v.x(), v.y(), v.z());
  const std::vector<cv::Point2f> img(det.corners.begin(), det.corners.end());
  std::vector<cv::Mat> rv, tv;
  try {
    if (cv::solvePnPGeneric(obj, img, K_color, cv::noArray(), rv, tv, false, cv::SOLVEPNP_IPPE) > 0) {
      double best = -2;
      for (const auto & r : rv) {
        cv::Matx33d Rc;
        cv::Rodrigues(r, Rc);
        Eigen::Matrix3f Rp;
        for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) Rp(a, b) = static_cast<float>(Rc(a, b));
        const double dot = (Rp * fa.normal).dot(n);
        if (dot > best) {
          best = dot;
          out.pnp_rot_diff_deg = Eigen::AngleAxisf(Rp.transpose() * R).angle() * 180.0 / M_PI;
        }
      }
    }
  } catch (const cv::Exception &) {
  }
  return out;
}

}  // namespace ar4_perception

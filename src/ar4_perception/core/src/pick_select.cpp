#include "ar4_core/pick_select.hpp"

#include "ar4_core/depth_cloud.hpp"
#include "ar4_core/init_pose.hpp"

#include <Eigen/Eigenvalues>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace ar4_perception {

void PickConfig::check() const {
  if (suction_diameter_m <= 0 || dedup_dist <= 0 || occl_dist <= 0 || flat_tol <= 0 || wall_margin_m < 0 ||
      !(overhang_frac >= 0 && overhang_frac <= 1) || !(cover_frac >= 0 && cover_frac <= 1) || !(max_below_floor >= 0) ||
      wall_norm_m <= 0 || min_flat_points < 3 || !(max_tilt_deg > 0 && max_tilt_deg <= 90) ||
      !(height_tol >= 0) || !(score_tol >= 0) || w_tilt < 0 || w_fitness < 0 || w_wall < 0 || (box_dims.array() <= 0).any()) {
    throw std::invalid_argument("PickConfig: invalid value");
  }
}

TopFace topFace(const Eigen::Matrix4f & pose, const Eigen::Vector3f & box_dims) {
  TopFace f{};
  float sgn = 1, best = 1e9f;
  for (int a = 0; a < 3; ++a) {
    for (float s : {-1.f, 1.f}) {
      const float z = s * pose(2, a);
      if (z < best) { best = z; f.axis = a; sgn = s; }
    }
  }
  f.normal = sgn * pose.block<3, 1>(0, f.axis);
  f.centre = pose.block<3, 1>(0, 3) + 0.5f * box_dims[f.axis] * f.normal;
  return f;
}

std::vector<PickResult> selectPicks(
  const std::vector<PickCandidate> & cands, const pcl::PointCloud<pcl::PointXYZ> & bin, const cv::Matx33d & K,
  const cv::Rect & roi, const PickConfig & cfg, const Eigen::Vector4f & floor, const std::vector<cv::Point> & outline) {
  cfg.check();
  const bool have_floor = floor.head<3>().norm() > 0.5f;
  const Eigen::Vector3f up = have_floor ? Eigen::Vector3f(floor.head<3>()) : Eigen::Vector3f(0, 0, -1);
  const int n = static_cast<int>(cands.size());
  std::vector<PickResult> res(n);
  std::vector<int> order(n);
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return cands[a].fitness > cands[b].fitness; });

  const float r = static_cast<float>(cfg.suction_diameter_m / 2), occl = static_cast<float>(cfg.occl_dist);
  const auto faces = defaultFaces();
  std::vector<int> kept;
  for (int i : order) {
    PickResult & o = res[i];
    o.candidate = i;
    o.point.setZero();
    o.normal.setZero();
    const Eigen::Matrix3f R = cands[i].pose.topLeftCorner(3, 3);
    const Eigen::Vector3f t = cands[i].pose.topRightCorner(3, 1);
    bool dup = false;
    for (int k : kept) dup |= (cands[k].pose.topRightCorner(3, 1) - t).norm() < cfg.dedup_dist;
    if (dup) {
      o.reject = "duplicate";
      continue;
    }
    kept.push_back(i);
    o.top = -1e9f;
    float bottom = 1e9f;
    for (int k = 0; k < 8; ++k) {
      const Eigen::Vector3f m((k & 1 ? 0.5f : -0.5f) * cfg.box_dims.x(), (k & 2 ? 0.5f : -0.5f) * cfg.box_dims.y(),
                              (k & 4 ? 0.5f : -0.5f) * cfg.box_dims.z());
      const float h = up.dot(R * m + t);
      o.top = std::max(o.top, h);
      bottom = std::min(bottom, h);
    }

    const TopFace tf = topFace(cands[i].pose, cfg.box_dims);
    const int ax = tf.axis;
    const Eigen::Vector3f nrm = tf.normal, c = tf.centre;
    o.point = c;
    o.normal = nrm;
    o.tilt_deg = std::acos(std::clamp(nrm.dot(up), -1.f, 1.f)) * 180.0 / M_PI;  // vs the floor normal (tilted camera)
    Eigen::Vector3f mn = R.transpose() * nrm;
    float bd = -2;
    for (const auto & [name, f] : faces) {
      if (f.normal.dot(mn) > bd) { bd = f.normal.dot(mn); o.face = name; }
    }
    if (c.z() > 1e-3f) {
      const cv::Point2f uv = project(K, c);
      double px = std::min({uv.x - roi.x, roi.x + roi.width - uv.x, uv.y - roi.y, roi.y + roi.height - uv.y});
      if (!outline.empty()) px = std::min(px, cv::pointPolygonTest(outline, uv, true));
      o.wall_dist_m = px * c.z() / K(0, 0);
    }

    const int a1 = (ax + 1) % 3, a2 = (ax + 2) % 3;
    const float shortest = std::min(cfg.box_dims[a1], cfg.box_dims[a2]);
    bool occluded = false;
    std::vector<Eigen::Vector3f> under;
    // Seen through the face, 6 mm in from its edges (pose error): points far behind it = the pose hangs over an edge
    // or a gap. By camera ray, not along the normal: a tilted face's normal prism also takes in the floor seen past
    // its raised end (live 2026-11-26: 20 deg box rejected in 2 of 3 calls).
    // Whole face, no inset: points far above it = another box lies across part of it.
    const float f1 = 0.5f * cfg.box_dims[a1], f2 = 0.5f * cfg.box_dims[a2], e1 = f1 - 0.006f, e2 = f2 - 0.006f;
    int on_face = 0, below = 0, on_full = 0, above = 0;
    for (const auto & p : bin) {
      const Eigen::Vector3f d = p.getVector3fMap() - c;
      const float h = d.dot(nrm), s1 = std::abs(d.dot(R.col(a1))), s2 = std::abs(d.dot(R.col(a2)));
      if (s1 < f1 && s2 < f2) {
        ++on_full;
        above += h > occl;
      }
      const float vn = p.getVector3fMap().dot(nrm);
      if (vn < -1e-6f) {  // the ray hits the face from the camera side
        const Eigen::Vector3f q = p.getVector3fMap() * (c.dot(nrm) / vn) - c;
        if (std::abs(q.dot(R.col(a1))) < e1 && std::abs(q.dot(R.col(a2))) < e2) {
          ++on_face;
          below += h < -0.006f;
        }
      }
      if ((d - h * nrm).norm() >= r) continue;
      if (h > occl) occluded = true;
      else if (std::abs(h) < occl) under.push_back(p.getVector3fMap());
    }
    if (have_floor && bottom + floor[3] < -cfg.max_below_floor) o.reject = "below_floor";
    else if (o.tilt_deg > cfg.max_tilt_deg) o.reject = "tilt";
    else if (shortest < cfg.suction_diameter_m) o.reject = "small_face";
    else if (occluded) o.reject = "occluded";
    else if (above > cfg.cover_frac * on_full) o.reject = "covered";
    else if (below > cfg.overhang_frac * on_face) o.reject = "overhang";
    else if (static_cast<int>(under.size()) < cfg.min_flat_points) o.reject = "few_points";
    else {
      Eigen::Vector3f m = Eigen::Vector3f::Zero();
      for (const auto & p : under) m += p;
      m /= static_cast<float>(under.size());
      Eigen::Matrix3f C = Eigen::Matrix3f::Zero();
      for (const auto & p : under) C += (p - m) * (p - m).transpose();
      C /= static_cast<float>(under.size());
      const double rms = std::sqrt(std::max(0.f, Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f>(C).eigenvalues()[0]));
      if (rms > cfg.flat_tol) o.reject = "not_flat";
      else if (o.wall_dist_m < cfg.wall_margin_m) o.reject = "wall";
    }
  }

  // Highest box first, by its top corner: face centres tie between a box lying long_a/b up and a leaning one with
  // front/back up (user 2026-11-25). Then, among the boxes within height_tol of it, the best suction point; near-equal
  // scores by position, so the same scene always yields the same box (user 2026-11-26).
  std::vector<int> left;
  for (int i = 0; i < n; ++i) {
    PickResult & o = res[i];
    if (!o.reject.empty()) continue;
    left.push_back(i);
    o.score = cfg.w_tilt * std::cos(o.tilt_deg * M_PI / 180.0) + cfg.w_fitness * cands[i].fitness +
              cfg.w_wall * std::min(o.wall_dist_m / cfg.wall_norm_m, 1.0);
  }
  std::stable_sort(left.begin(), left.end(), [&](int a, int b) { return res[a].top > res[b].top; });
  // Fixed position order for tied scores. shortcut: 15 mm column tolerance (boxes >= 30 mm apart, pose noise ~4 mm),
  // two boxes ~15 mm apart in x can still swap; move to PickConfig if a scene needs it.
  auto before = [&](int a, int b) {
    const Eigen::Vector3f & p = res[a].point, & q = res[b].point;
    return std::abs(p.x() - q.x()) >= 0.015f ? p.x() < q.x() : p.y() < q.y();
  };
  std::vector<PickResult> out;
  while (!left.empty()) {  // a band = the highest box left and every box within height_tol below it
    const float low = res[left[0]].top - static_cast<float>(cfg.height_tol);
    const auto end = std::partition_point(left.begin(), left.end(), [&](int i) { return res[i].top >= low; });
    std::vector<int> band(left.begin(), end);
    left.erase(left.begin(), end);
    while (!band.empty()) {  // repeated selection: the tolerance comparisons are not a strict weak order for std::sort
      double best = -1e9;
      for (int i : band) best = std::max(best, res[i].score);
      auto pick = band.end();
      for (auto it = band.begin(); it != band.end(); ++it) {
        if (res[*it].score >= best - cfg.score_tol && (pick == band.end() || before(*it, *pick))) pick = it;
      }
      out.push_back(res[*pick]);
      band.erase(pick);
    }
  }
  for (const auto & o : res) {
    if (!o.reject.empty()) out.push_back(o);
  }
  return out;
}

}  // namespace ar4_perception

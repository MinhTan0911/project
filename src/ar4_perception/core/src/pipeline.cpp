#include "ar4_core/pipeline.hpp"

#include "ar4_core/depth_cloud.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/common/io.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <stdexcept>

namespace ar4_perception {

namespace {
// Corners of the top face `f` of `pose`, projected to pixels.
std::vector<cv::Point2f> facePixels(const TopFace & f, const Eigen::Matrix4f & pose, const Eigen::Vector3f & box_dims,
                                    const cv::Matx33d & K) {
  const int a1 = (f.axis + 1) % 3, a2 = (f.axis + 2) % 3;
  const Eigen::Vector3f e1 = 0.5f * box_dims[a1] * pose.block<3, 1>(0, a1), e2 = 0.5f * box_dims[a2] * pose.block<3, 1>(0, a2);
  return {project(K, f.centre - e1 - e2), project(K, f.centre + e1 - e2), project(K, f.centre + e1 + e2),
          project(K, f.centre - e1 + e2)};
}
}  // namespace

bool reachesUnder(const Eigen::Matrix4f & pose, const Eigen::Vector3f & box_dims, const std::array<cv::Point2f, 4> & quad,
                  const cv::Matx33d & K_color) {
  // shortcut: the whole quad counts as lying on top, so a box resting on a no-depth box is rejected too (a lost pick,
  // never a pinned one); use the SIFT inlier hull if that costs picks. 0.15: live pinned box ~30 % under its occluder.
  const TopFace f = topFace(pose, box_dims);
  const std::vector<cv::Point2f> q(quad.begin(), quad.end());
  if (!cv::isContourConvex(q) || cv::pointPolygonTest(q, project(K_color, f.centre), false) >= 0) return false;  // own box
  const auto face = facePixels(f, pose, box_dims, K_color);
  std::vector<cv::Point2f> inter;
  return cv::intersectConvexConvex(face, q, inter) > 0.15 * cv::contourArea(face);
}

bool straddlesQuad(const Eigen::Matrix4f & pose, const Eigen::Vector3f & box_dims, const std::array<cv::Point2f, 4> & quad,
                   float quad_z, const cv::Matx33d & K_color) {
  // shortcut: thresholds from one live scene (2026-11-23: straddling IoU 0.16-0.25 / >= 33 % of its area in the quad;
  // matching IoU >= 0.40; touching neighbour <= 24 %), move them to config when another scene needs other values.
  const TopFace f = topFace(pose, box_dims);
  if (std::abs(f.centre.z() - quad_z) > 0.015f) return false;
  const auto face = facePixels(f, pose, box_dims, K_color);
  const std::vector<cv::Point2f> q(quad.begin(), quad.end());
  if (!cv::isContourConvex(q)) return false;
  std::vector<cv::Point2f> inter;
  const double A = cv::contourArea(face), I = cv::intersectConvexConvex(face, q, inter), U = A + cv::contourArea(q) - I;
  return I > 0.3 * A && I < 0.35 * U;
}

void PipelineConfig::check() const {
  scene.check();
  init.check();
  icp.check();
  depth.check();
  pick.check();
  if (crop_from_cam && !(crop_lo.array() < crop_hi.array()).all()) {
    throw std::invalid_argument("bin crop needs lo < hi on every axis");
  }
}

Eigen::Vector4f floorInCamera(const Eigen::Affine3f & T, float floor_z) {
  const Eigen::Vector3f n = T.linear().row(2).transpose();
  return {n.x(), n.y(), n.z(), T.translation().z() - floor_z};
}

pcl::PointCloud<pcl::PointXYZ> cropBox(const pcl::PointCloud<pcl::PointXYZ> & cloud, const Eigen::Affine3f & T,
                                       const Eigen::Vector3f & lo, const Eigen::Vector3f & hi) {
  pcl::PointCloud<pcl::PointXYZ> out;
  for (const auto & p : cloud) {
    const Eigen::Vector3f q = T * p.getVector3fMap();
    if ((q.array() >= lo.array()).all() && (q.array() <= hi.array()).all()) out.push_back(p);
  }
  return out;
}

PipelineResult runPipeline(
  const cv::Mat & color, const cv::Mat & depth, const cv::Matx33d & K_color, const cv::Matx33d & K_depth,
  double depth_scale, const std::array<double, 2> & z_range, const pcl::PointCloud<pcl::PointNormal> & model,
  const SiftDetector & sift, const PipelineConfig & cfg, const PpfMatcher * ppf) {
  using Clock = std::chrono::steady_clock;
  PipelineResult r;
  auto t = Clock::now();
  const auto t_start = t;
  auto lap = [&](const char * name) {
    const auto now = Clock::now();
    r.timings_ms.emplace_back(name, std::chrono::duration<double, std::milli>(now - t).count());
    t = now;
  };

  r.detections = sift.detect(color).detections;
  lap("sift");

  std::vector<Eigen::Matrix4f> known;
  for (const auto & det : r.detections) {
    try {  // one bad detection (unknown face, quad off-image) must not drop the depth branch for the frame
      const auto scene = cropScene(det.corners, depth, K_depth, K_color, depth_scale, z_range, cfg.scene);
      const auto init = estimateInitPose(det, K_color, scene, cfg.init);
      std::vector<Eigen::Matrix4f> inits;
      if (init) inits.push_back(init->pose);
      else if (ppf) inits = ppf->match(scene);  // SIFT saw the box but the hybrid init failed
      for (const auto & T0 : inits) {
        auto icp = refinePose(T0, model, scene, init ? withoutJump(cfg.icp) : cfg.icp);
        // In-plane, the SIFT quad beats ICP on a box seen face-on (replay 2026-12-04: ICP yaw spread 10-12 deg -> 2-4)
        if (icp && init) icp = pullAndRescore(T0, *icp, model, scene, cfg.icp, cfg.depth);
        if (!icp) continue;
        r.poses.push_back({icp->pose, icp->fitness, icp->rmse_m, init ? "sift" : "ppf"});
        known.push_back(icp->pose);
        break;
      }
    } catch (const std::exception &) {
      continue;
    }
  }
  lap("sift_pose");

  // ROI is in colour pixels; the depth branch works in depth pixels.
  const cv::Rect rc = sift.roi_for(color.size());
  const auto q = mapQuad({cv::Point2f(rc.tl()), cv::Point2f(rc.x + rc.width, rc.y), cv::Point2f(rc.br()),
                          cv::Point2f(rc.x, rc.y + rc.height)}, K_color, K_depth);
  // Rounded corners, not boundingRect on floats (that adds 1 px: [340,215,200,200] became 201x201).
  float x0 = q[0].x, x1 = q[0].x, y0 = q[0].y, y1 = q[0].y;
  for (const auto & p : q) { x0 = std::min(x0, p.x); x1 = std::max(x1, p.x); y0 = std::min(y0, p.y); y1 = std::max(y1, p.y); }
  const cv::Rect roi = cv::Rect(cv::Point(cvRound(x0), cvRound(y0)), cv::Point(cvRound(x1), cvRound(y1))) &
                       cv::Rect(0, 0, depth.cols, depth.rows);
  cv::Mat bin_depth = depth;  // depth outside the bin outline (if any) never enters the bin cloud
  std::vector<cv::Point> outline;  // bin outline in depth px (empty = none); also the walls for edge_px / wall_margin_m
  if (!sift.config().roi_poly.empty()) {
    for (const cv::Point2f c : sift.config().roi_poly) outline.emplace_back(mapPixel(c, K_color, K_depth));  // rounded
    cv::Mat inside = cv::Mat::zeros(depth.size(), CV_8U);
    cv::fillConvexPoly(inside, outline, 255);
    cv::Mat masked(depth.size(), depth.type(), cv::Scalar(0));  // new buffer: assigning zeros() to bin_depth would wipe depth
    depth.copyTo(masked, inside);
    bin_depth = masked;
  }
  const auto xyzrgb = depthToCloud(bin_depth, K_depth, depth_scale, z_range, cv::Mat(), roi);
  pcl::PointCloud<pcl::PointXYZ>::Ptr xyz(new pcl::PointCloud<pcl::PointXYZ>), vox(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ> bin;
  pcl::copyPointCloud(xyzrgb, *xyz);
  if (cfg.crop_from_cam) *xyz = cropBox(*xyz, *cfg.crop_from_cam, cfg.crop_lo, cfg.crop_hi);
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setInputCloud(xyz);
  vg.setLeafSize(static_cast<float>(cfg.scene.leaf), static_cast<float>(cfg.scene.leaf), static_cast<float>(cfg.scene.leaf));
  vg.filter(*vox);
  if (vox->size() > static_cast<size_t>(cfg.scene.sor_k)) {  // PCL SOR reads past its k-NN result on fewer points
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(vox);
    sor.setMeanK(cfg.scene.sor_k);
    sor.setStddevMulThresh(cfg.scene.sor_std);
    sor.filter(bin);
  } else {
    bin = *vox;
  }
  lap("bin_cloud");

  // Median depth of the bin points inside each SIFT quad. A detection whose own pose failed leaves its box to the
  // depth branch, which can then fit one box across it and a touching neighbour (live 2026-11-23): drop those.
  std::vector<float> quad_z;
  std::vector<bool> no_depth;  // SIFT box with < 20 % depth pixels in its quad (stacked carton live: 0-0.2 %)
  for (const auto & det : r.detections) {
    const auto dq = mapQuad(det.corners, K_color, K_depth);
    const std::vector<cv::Point2f> poly(dq.begin(), dq.end());
    std::vector<cv::Point> pix;
    for (const auto & p : dq) pix.emplace_back(cvRound(p.x), cvRound(p.y));
    cv::Mat mask = cv::Mat::zeros(depth.size(), CV_8U);
    cv::fillConvexPoly(mask, pix, 255);
    const int area = cv::countNonZero(mask);
    no_depth.push_back(area > 0 && cv::countNonZero((depth > 0) & mask) < 0.2 * area);
    std::vector<float> zs;
    for (const auto & p : bin) {
      if (cv::pointPolygonTest(poly, project(K_depth, p.getVector3fMap()), false) >= 0) zs.push_back(p.z);
    }
    std::nth_element(zs.begin(), zs.begin() + zs.size() / 2, zs.end());
    quad_z.push_back(zs.empty() ? -1.f : zs[zs.size() / 2]);  // -1: no face height matches
  }
  for (const auto & d : estimateDepthPoses(bin, K_depth, roi, model, known, cfg.depth, ppf, &r.floor, outline)) {
    bool straddles = false;
    for (size_t k = 0; k < r.detections.size(); ++k) {
      straddles |= straddlesQuad(d.pose, cfg.pick.box_dims, r.detections[k].corners, quad_z[k], K_color);
    }
    if (!straddles) r.poses.push_back({d.pose, d.fitness, d.rmse_m, d.source});
  }
  lap("depth_pose");

  // No floor plane found (e.g. rejected against the TF floor): rank, tilt and below_floor use the TF floor instead.
  if (r.floor.head<3>().norm() < 0.5f && cfg.depth.expected_floor) {
    r.floor = *cfg.depth.expected_floor / cfg.depth.expected_floor->head<3>().norm();
  }
  r.picks = selectPicks(r.poses, bin, K_depth, roi, cfg.pick, r.floor, outline);  // floor: pick order, tilt, below_floor
  // The occluded check needs the covering box's depth. A box seen only in colour may lie on the one we would lift.
  for (auto & p : r.picks) {
    for (size_t k = 0; k < r.detections.size() && p.reject.empty(); ++k) {
      if (no_depth[k] && reachesUnder(r.poses[p.candidate].pose, cfg.pick.box_dims, r.detections[k].corners, K_color)) {
        p.reject = "occluded";
      }
    }
  }
  std::stable_partition(r.picks.begin(), r.picks.end(), [](const PickResult & p) { return p.reject.empty(); });
  lap("pick");
  r.timings_ms.emplace_back("total", std::chrono::duration<double, std::milli>(Clock::now() - t_start).count());
  return r;
}

std::vector<std::string> describePicks(const PipelineResult & r) {
  const bool have_floor = r.floor.head<3>().norm() > 0.5f;
  std::vector<std::string> out;
  bool first_valid = true;
  for (const auto & p : r.picks) {
    if (p.reject == "duplicate") continue;
    const std::string st = !p.reject.empty() ? p.reject : first_valid ? "PICK" : "ok";
    if (p.reject.empty()) first_valid = false;
    const std::string h = have_floor ? std::to_string(std::lround((p.top + r.floor[3]) * 1000)) + "mm" : "?";
    char buf[160];
    std::snprintf(buf, sizeof buf, "#%zu %s %s fit %.2f tilt %.0f h %s", out.size() + 1, st.c_str(),
                  r.poses[p.candidate].source.c_str(), r.poses[p.candidate].fitness, p.tilt_deg, h.c_str());
    out.push_back(buf);
  }
  return out;
}

std::vector<std::string> describePoses(
  const PipelineResult & r, const std::optional<Eigen::Affine3f> & to_frame, const std::string & frame) {
  std::vector<std::string> out;
  for (const auto & p : r.picks) {
    if (p.reject == "duplicate") continue;
    Eigen::Matrix4f T = r.poses[p.candidate].pose;
    if (to_frame) T = to_frame->matrix() * T;
    const Eigen::Matrix3f R = T.topLeftCorner<3, 3>();
    const Eigen::Quaternionf q(R);
    const double d = 180.0 / M_PI;  // roll/pitch/yaw as tf2 getRPY: R = Rz(yaw) Ry(pitch) Rx(roll)
    const double roll = std::atan2(R(2, 1), R(2, 2)) * d, pitch = std::asin(std::clamp(-R(2, 0), -1.0f, 1.0f)) * d,
                 yaw = std::atan2(R(1, 0), R(0, 0)) * d;
    char a[128], b[128];
    std::snprintf(a, sizeof a, "#%zu %s xyz %.1f %.1f %.1f mm", out.size() / 2 + 1, frame.c_str(), T(0, 3) * 1000,
                  T(1, 3) * 1000, T(2, 3) * 1000);
    std::snprintf(b, sizeof b, "   rpy %.1f %.1f %.1f deg  q(xyzw) %.3f %.3f %.3f %.3f", roll, pitch, yaw, q.x(), q.y(),
                  q.z(), q.w());
    out.push_back(a);
    out.push_back(b);
  }
  return out;
}

cv::Mat drawPipelineDebug(
  const cv::Mat & color, const cv::Matx33d & K, const PipelineResult & r, const Eigen::Vector3f & box_dims,
  const std::vector<std::string> & pose_lines) {
  cv::Mat img = color.channels() == 1 ? cv::Mat() : color.clone();
  if (img.empty()) cv::cvtColor(color, img, cv::COLOR_GRAY2BGR);
  auto text = [&](const std::string & s, cv::Point2f at, double scale, const cv::Scalar & col) {  // outlined: readable on any background
    cv::putText(img, s, at, cv::FONT_HERSHEY_SIMPLEX, scale, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(img, s, at, cv::FONT_HERSHEY_SIMPLEX, scale, col, 1, cv::LINE_AA);
  };
  for (const auto & d : r.detections) {  // SIFT quads (cyan): where each face was found, before any pose
    for (int i = 0; i < 4; ++i) cv::line(img, d.corners[i], d.corners[(i + 1) % 4], cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
    text(d.face + " " + std::to_string(d.inliers), d.corners[3] + cv::Point2f(0, 12), 0.35, cv::Scalar(255, 255, 0));
  }
  const auto lines = describePicks(r);
  std::vector<cv::Scalar> cols;
  bool first_valid = true;
  for (const auto & p : r.picks) {
    if (p.reject == "duplicate") continue;
    const bool valid = p.reject.empty();
    const cv::Scalar col = !valid ? cv::Scalar(0, 0, 255) : first_valid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
    cols.push_back(col);
    const Eigen::Matrix4f & T = r.poses[p.candidate].pose;
    std::array<cv::Point2f, 8> c;
    for (int i = 0; i < 8; ++i) {
      const Eigen::Vector3f m(
        (i & 1 ? 0.5f : -0.5f) * box_dims.x(), (i & 2 ? 0.5f : -0.5f) * box_dims.y(), (i & 4 ? 0.5f : -0.5f) * box_dims.z());
      c[i] = project(K, T.topLeftCorner(3, 3) * m + T.block<3, 1>(0, 3));
    }
    for (int i = 0; i < 8; ++i) {
      for (int b = 0; b < 3; ++b) {
        if (!(i & (1 << b))) cv::line(img, c[i], c[i | (1 << b)], col, 1, cv::LINE_AA);
      }
    }
    const Eigen::Matrix3f Ro = T.topLeftCorner<3, 3>();
    const cv::Point2f o = project(K, T.block<3, 1>(0, 3));
    for (int a = 0; a < 3; ++a) {  // 5 mm past each face so the tip shows outside the box
      const cv::Scalar ac = a == 0 ? cv::Scalar(0, 0, 255) : a == 1 ? cv::Scalar(0, 255, 0) : cv::Scalar(255, 0, 0);
      const float len = 0.5f * box_dims[a] + 0.005f;
      const cv::Point2f tip = project(K, T.block<3, 1>(0, 3) + len * Ro.col(a));
      cv::arrowedLine(img, o, tip, ac, 2, cv::LINE_AA, 0, 0.15);
      text(std::string(1, static_cast<char>('x' + a)), tip, 0.45, ac);
    }
    if (valid) {
      const cv::Point2f a = project(K, p.point), b = project(K, p.point + 0.03f * p.normal);
      cv::circle(img, a, 3, col, cv::FILLED);
      cv::arrowedLine(img, a, b, col, 1, cv::LINE_AA);
      first_valid = false;
    }
    text("#" + std::to_string(cols.size()), c[0], 0.5, col);
  }
  for (size_t i = 0; i < lines.size(); ++i) text(lines[i], cv::Point2f(6, 16 + 16 * static_cast<float>(i)), 0.45, cols[i]);
  for (size_t i = 0; i < pose_lines.size() && i / 2 < cols.size(); ++i) {  // bottom-left, 2 lines per box
    text(pose_lines[i], cv::Point2f(6, static_cast<float>(img.rows) - 8 - 15 * static_cast<float>(pose_lines.size() - 1 - i)),
         0.42, cols[i / 2]);
  }
  return img;
}

std::vector<std::pair<std::string, cv::Mat>> loadTemplates(const std::filesystem::path & dir) {
  std::vector<std::pair<std::string, cv::Mat>> t;
  for (const auto & e : std::filesystem::directory_iterator(dir)) {
    if (e.path().extension() == ".png") t.emplace_back(e.path().stem().string(), cv::imread(e.path().string()));
  }
  std::sort(t.begin(), t.end(), [](const auto & a, const auto & b) { return a.first < b.first; });
  return t;
}

}  // namespace ar4_perception

#include "ar4_core/depth_pose.hpp"

#include "ar4_core/depth_cloud.hpp"

#include <Eigen/Geometry>
#include <opencv2/imgproc.hpp>
#include <pcl/common/centroid.h>
#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <iostream>
#include <stdexcept>

namespace ar4_perception {

using Cloud = pcl::PointCloud<pcl::PointNormal>;
using CloudXYZ = pcl::PointCloud<pcl::PointXYZ>;

void DepthPoseConfig::check() const {
  const double ds[] = {floor_dist, floor_min_frac, floor_margin, explain_dist, normal_radius, cluster_tol,
                       plane_dist, plane_normal_cos, size_tol, weak_prior, min_view_cos, min_visible_frac, dedup_dist,
                       box_dims[0], box_dims[1], box_dims[2], floor_check_deg, floor_check_m, max_floor_sink, max_pull_fit_drop};
  for (double d : ds) {
    if (!std::isfinite(d) || !(d > 0)) throw std::invalid_argument("Invalid DepthPoseConfig: value must be > 0");
  }
  if (floor_min_frac > 1 || min_visible_frac > 1 || plane_normal_cos > 1 || edge_px < 0 || cluster_min < 1 ||
      plane_max_iter < 1 || max_planes < 1 || min_plane_points < 3 || floor_check_deg > 90 ||
      (expected_floor && !(expected_floor->allFinite() && expected_floor->head<3>().norm() > 0.5f))) {
    throw std::invalid_argument("Invalid DepthPoseConfig: parameter out of range");
  }
  icp.check();
}

namespace {

using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

// Largest RANSAC plane; false when none. Coefficients normalised (n, d).
bool fitPlane(const CloudXYZ::Ptr & c, double dist, int iters, Eigen::Vector4f & plane, pcl::PointIndices & in) {
  pcl::SACSegmentation<pcl::PointXYZ> seg;
  seg.setOptimizeCoefficients(true);
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(dist);
  seg.setMaxIterations(iters);
  seg.setInputCloud(c);
  pcl::ModelCoefficients co;
  seg.segment(in, co);
  if (in.indices.empty() || co.values.size() < 4) return false;
  plane = Eigen::Vector4f(co.values[0], co.values[1], co.values[2], co.values[3]);
  plane /= plane.head<3>().norm();
  return true;
}

template <class PC>
std::vector<pcl::PointIndices> euclid(const typename PC::Ptr & c, double tol, int min_n) {
  typename pcl::search::KdTree<typename PC::PointType>::Ptr tree(new pcl::search::KdTree<typename PC::PointType>);
  pcl::EuclideanClusterExtraction<typename PC::PointType> ec;
  ec.setClusterTolerance(tol);
  ec.setMinClusterSize(min_n);
  ec.setMaxClusterSize(1000000);
  ec.setSearchMethod(tree);
  ec.setInputCloud(c);
  std::vector<pcl::PointIndices> out;
  ec.extract(out);
  return out;
}

struct Face {  // box face type: the model axis along its normal, long side and short side
  int n, l, s;
  double L, S;
};

struct Candidate {
  Eigen::Matrix4f init;
  size_t cluster;
  size_t pts;
  std::string source = "depth";
};

// Box symmetric under 180 deg about each axis.
double symRotErr(const Eigen::Matrix3f & a, const Eigen::Matrix3f & b) {
  const Eigen::Matrix3f D = a.transpose() * b;
  double best = 1e9;
  for (int k = 0; k < 4; ++k) {
    Eigen::Matrix3f S = Eigen::Matrix3f::Identity();
    if (k) S = Eigen::AngleAxisf(static_cast<float>(M_PI), Eigen::Vector3f::Unit(k - 1)).toRotationMatrix();
    best = std::min(best, Eigen::AngleAxisf(D * S).angle() * 180.0 / M_PI);
  }
  return best;
}

struct Carved {
  int face;
  double cx, cy, theta;  // rect centre and long-side angle in the plane basis
  double hidden;         // long-side length not seen (the rect is a shortened window)
};

// Greedy rectangle packing: repeatedly place the box-face rectangle (3 types x angle) that covers the most still
// unclaimed 2D points while being >= `fill` full, then claim its points. 10 deg steps, refined to 1 deg.
std::vector<Carved> carveBoxes(const std::vector<cv::Point2f> & pts, const DepthPoseConfig & cfg, const Face * faces,
                               const bool * allowed) {
  const double cell = 0.004, fill = 0.75;
  std::vector<cv::Point2f> rest = pts;
  std::vector<Carved> out;
  struct Best {
    double score = 0;
    int face = -1;
    double cx = 0, cy = 0, theta = 0, len = 0;
  };
  auto search = [&](const std::vector<cv::Point2f> & P, double theta, Best & best) {
    const double ct = std::cos(theta), st = std::sin(theta);
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    std::vector<cv::Point2f> q(P.size());
    for (size_t i = 0; i < P.size(); ++i) {
      q[i] = {static_cast<float>(ct * P[i].x + st * P[i].y), static_cast<float>(-st * P[i].x + ct * P[i].y)};
      x0 = std::min<double>(x0, q[i].x); x1 = std::max<double>(x1, q[i].x);
      y0 = std::min<double>(y0, q[i].y); y1 = std::max<double>(y1, q[i].y);
    }
    const int W = static_cast<int>((x1 - x0) / cell) + 2, H = static_cast<int>((y1 - y0) / cell) + 2;
    cv::Mat occ = cv::Mat::zeros(H, W, CV_8U);
    for (const auto & p : q) occ.at<uchar>(static_cast<int>((p.y - y0) / cell), static_cast<int>((p.x - x0) / cell)) = 1;
    cv::Mat ii;
    cv::integral(occ, ii, CV_32S);
    for (int fv = 0; fv < 9; ++fv) {  // 3 faces x long side fully / 75 % / min_visible_frac visible
      const int f = fv / 3;
      if (!allowed[f]) continue;
      const double len = faces[f].L * (fv % 3 == 0 ? 1.0 : fv % 3 == 1 ? 0.75 : cfg.min_visible_frac);
      if (fv % 3 == 2 && cfg.min_visible_frac >= 0.75) continue;
      const int w = static_cast<int>(std::lround(len / cell)), h = static_cast<int>(std::lround(faces[f].S / cell));
      if (w > W || h > H) continue;
      for (int y = 0; y + h <= H; ++y) {
        for (int x = 0; x + w <= W; ++x) {
          const int cnt = ii.at<int>(y + h, x + w) - ii.at<int>(y, x + w) - ii.at<int>(y + h, x) + ii.at<int>(y, x);
          if (cnt < fill * w * h || cnt <= best.score) continue;
          best.score = cnt;
          best.face = f;
          const double mx = x0 + (x + 0.5 * w) * cell, my = y0 + (y + 0.5 * h) * cell;
          best.cx = ct * mx - st * my;
          best.cy = st * mx + ct * my;
          best.theta = theta;
          best.len = len;
        }
      }
    }
  };
  for (int k = 0; k < 5 && rest.size() >= static_cast<size_t>(cfg.min_plane_points); ++k) {
    Best best;
    for (int d = 0; d < 180; d += 10) search(rest, d * M_PI / 180.0, best);
    if (best.face < 0) break;
    const double t0 = best.theta;
    for (int d = -9; d <= 9; ++d) {
      if (d) search(rest, t0 + d * M_PI / 180.0, best);
    }
    out.push_back({best.face, best.cx, best.cy, best.theta, faces[best.face].L - best.len});
    const double ct = std::cos(best.theta), st = std::sin(best.theta);
    const double hl = 0.5 * best.len + 0.002, hs = 0.5 * faces[best.face].S + 0.002;
    std::vector<cv::Point2f> left;
    for (const auto & p : rest) {
      const double dx = p.x - best.cx, dy = p.y - best.cy;
      if (std::abs(ct * dx + st * dy) > hl || std::abs(-st * dx + ct * dy) > hs) left.push_back(p);
    }
    rest.swap(left);
  }
  return out;
}

// Plane patch -> box pose candidates (0, 1 or 2 per tiling cell).
void patchCandidates(const CloudXYZ & patch, const Eigen::Vector4f & plane, const DepthPoseConfig & cfg,
                     size_t cluster, std::vector<Candidate> & out, const std::optional<Eigen::Vector4f> & floor_plane) {
  Eigen::Vector4f c4;
  pcl::compute3DCentroid(patch, c4);
  const Eigen::Vector3f c0 = c4.head<3>();
  Eigen::Matrix3f cov;
  pcl::computeCovarianceMatrixNormalized(patch, c4, cov);
  Eigen::Vector3f n = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f>(cov).eigenvectors().col(0);  // least squares normal
  if (n.dot(plane.head<3>()) < 0) n = -n;
  if (n.dot(c0) > 0) n = -n;  // toward the camera = outward face normal
  const Eigen::Vector3f e1 = n.unitOrthogonal(), e2 = n.cross(e1);
  std::vector<cv::Point2f> p2;
  p2.reserve(patch.size());
  for (const auto & p : patch) {
    const Eigen::Vector3f d = p.getVector3fMap() - c0;
    p2.emplace_back(d.dot(e1), d.dot(e2));
  }
  cv::RotatedRect rr = cv::minAreaRect(p2);
  cv::Point2f dir(1, 0);
  float a = rr.size.width, b = rr.size.height;
  const double ang = rr.angle * M_PI / 180.0;
  dir = cv::Point2f(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
  if (a < b) {
    std::swap(a, b);
    dir = cv::Point2f(-dir.y, dir.x);
  }
  const Eigen::Vector3f u = dir.x * e1 + dir.y * e2;  // long side direction
  const Eigen::Vector3f rc = c0 + rr.center.x * e1 + rr.center.y * e2;

  const auto & D = cfg.box_dims;
  const Face faces[3] = {{1, 2, 0, D[2], D[0]}, {0, 2, 1, D[2], D[1]}, {2, 0, 1, D[0], D[1]}};
  // A face type whose box would reach under the floor is impossible (live 2026-12-04: a flat box, front up 30 mm, read
  // as long_a up 45 mm, 7 mm into the floor). Patch height above the floor vs the box thickness under that face.
  bool allowed[3] = {true, true, true};
  if (floor_plane) {
    const float h = floor_plane->head<3>().dot(c0) + (*floor_plane)[3];
    for (int f = 0; f < 3; ++f) allowed[f] = D[faces[f].n] <= h + cfg.max_floor_sink;
  }
  const Eigen::Vector3f w = n.cross(u);  // in-plane, perpendicular to the long rect side
  // The box long side lies along the rect long side (swap = false) or across it (swap = true, e.g. 3 boxes side by side).
  const Face * best = nullptr;
  int best_ka = 1, best_kb = 1;
  bool best_swap = false;
  double best_err = 1e9;
  for (const auto & f : faces) {
    if (!allowed[&f - faces]) continue;
    for (int swap = 0; swap < 2; ++swap) {
      const double la = swap ? b : a, lb = swap ? a : b;  // visible length along the box long / short side
      for (int ka = 1; ka <= 3; ++ka) {
        for (int kb = 1; kb <= 4 && ka * kb <= 8; ++kb) {
          const double A = ka * f.L, B = kb * f.S;
          // several boxes side by side must add up tightly; a lone face gets the full size_tol. Shorter by up to
          // size_tol always: depth loses ~2.5 mm at each patch edge (live 2026-12-04: a 120 x 90 pair read 115 x 90).
          const double tol = ka * kb > 1 ? 0.5 * cfg.size_tol : cfg.size_tol;
          auto off = [&](double meas, double want) { return meas < want ? want - meas > cfg.size_tol : meas - want > tol; };
          if (off(lb, B)) continue;
          double err;
          if (ka * kb == 1 && la < A) {  // partly hidden long side (single box only)
            if (la < cfg.min_visible_frac * A - tol) continue;
            err = std::abs(lb - B) + 0.25 * (A - la);
          } else {
            if (off(la, A)) continue;
            err = std::abs(lb - B) + std::abs(la - A);
          }
          err += 0.002 * (ka * kb - 1);  // prefer a single box when equal
          if (err < best_err) {
            best_err = err;
            best = &f;
            best_ka = ka;
            best_kb = kb;
            best_swap = swap;
          }
        }
      }
    }
  }

  auto emit = [&](const Face & f, const Eigen::Vector3f & on_face, const Eigen::Vector3f & eL) {
    Eigen::Matrix3f R;
    R.col(f.n) = n;
    R.col(f.l) = eL;
    R.col(f.s) = (f.n + 1) % 3 == f.l ? n.cross(eL) : eL.cross(n);
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = R;
    T.block<3, 1>(0, 3) = on_face - n * static_cast<float>(0.5 * D[f.n]);
    out.push_back({T, cluster, patch.size()});
  };
  if (!best && std::max(a, b) < 0.2 && b > std::min({D[0], D[1], D[2]}) - cfg.size_tol) {  // several boxes in one plane (maybe with different yaw): carve
    const auto carved = carveBoxes(p2, cfg, faces, allowed);
    for (const auto & r : carved) {
      const Eigen::Vector3f eL = std::cos(r.theta) * e1 + std::sin(r.theta) * e2, mid = c0 + r.cx * e1 + r.cy * e2;
      if (r.hidden < cfg.size_tol) {
        emit(faces[r.face], mid, eL);
      } else {  // the window is the visible part: the box sticks out on either end
        emit(faces[r.face], mid + eL * static_cast<float>(0.5 * r.hidden), eL);
        emit(faces[r.face], mid - eL * static_cast<float>(0.5 * r.hidden), eL);
      }
    }
    return;
  }
  if (!best) return;

  const Eigen::Vector3f eL = best_swap ? w : u, eS = best_swap ? u : w;  // box long / short side directions
  const int ka = best_ka, kb = best_kb;
  const double hidden = (ka == 1) ? std::max(0.0, best->L - (best_swap ? b : a)) : 0.0;
  const bool two = hidden > cfg.size_tol;
  for (int ia = 0; ia < ka; ++ia) {
    for (int ib = 0; ib < kb; ++ib) {
      const Eigen::Vector3f cell = rc + eL * static_cast<float>((ia - 0.5 * (ka - 1)) * best->L) +
                                   eS * static_cast<float>((ib - 0.5 * (kb - 1)) * best->S);
      for (int sgn = two ? -1 : 0; sgn <= (two ? 1 : 0); sgn += 2) {
        emit(*best, cell + eL * static_cast<float>(sgn * 0.5 * hidden), eL);
      }
    }
  }
}

}  // namespace

// twist = W (icp - init) with W = H (H + prior N I)^-1, H = sum of g g^T, g = [(p x n) / r; n] over the visible model
// points at the ICP pose that have scene support (p about the box centre, r = 4 cm so rotation and translation weigh alike).
Eigen::Matrix4f pullWeakDirections(const Eigen::Matrix4f & init, const Eigen::Matrix4f & icp, const Cloud & model,
                                   const Cloud & scene, const IcpConfig & icfg, double prior) {
  pcl::KdTreeFLANN<pcl::PointNormal> tree;
  tree.setInputCloud(scene.makeShared());
  std::vector<int> nn(1);
  std::vector<float> nd(1);
  using Vec6 = Eigen::Matrix<float, 6, 1>;
  const float r = 0.04f;
  const Eigen::Matrix3f R0 = init.topLeftCorner(3, 3), R1 = icp.topLeftCorner(3, 3);
  const Eigen::Vector3f c = icp.block<3, 1>(0, 3);
  Eigen::Matrix<float, 6, 6> H = Eigen::Matrix<float, 6, 6>::Zero();
  int n = 0;
  for (const auto & p : model) {
    const Eigen::Vector3f nw = R1 * p.getNormalVector3fMap(), pc = R1 * p.getVector3fMap();
    if (nw.dot(pc + c) >= 0) continue;
    pcl::PointNormal q;  // only points with scene support constrain the pose (not those hidden by a neighbour)
    q.getVector3fMap() = pc + c;
    if (tree.nearestKSearch(q, 1, nn, nd) < 1 || nd[0] > icfg.inlier_dist * icfg.inlier_dist) continue;
    const Eigen::Vector3f ns = scene[nn[0]].getNormalVector3fMap();  // point-to-plane uses the scene normal
    Vec6 g;
    g << pc.cross(ns) / r, ns;
    H += g * g.transpose();
    ++n;
  }
  if (n == 0) return icp;
  const Eigen::AngleAxisf dR(R1 * R0.transpose());
  Vec6 d;
  d << dR.axis() * dR.angle() * r, c - init.block<3, 1>(0, 3);
  const Eigen::Matrix<float, 6, 6> I6 = Eigen::Matrix<float, 6, 6>::Identity();
  d = H * (H + static_cast<float>(prior * n) * I6).inverse() * d;
  Eigen::Matrix4f out = Eigen::Matrix4f::Identity();
  const float ang = d.head<3>().norm() / r;
  const Eigen::Matrix3f Rd = ang > 1e-9f ? Eigen::AngleAxisf(ang, d.head<3>().normalized()).toRotationMatrix()
                                         : Eigen::Matrix3f::Identity();
  out.topLeftCorner(3, 3) = Rd * R0;
  out.block<3, 1>(0, 3) = init.block<3, 1>(0, 3) + d.tail<3>();
  return out;
}

std::optional<IcpResult> pullAndRescore(const Eigen::Matrix4f & init, const IcpResult & icp, const Cloud & model,
                                        const Cloud & scene, const IcpConfig & icfg, const DepthPoseConfig & cfg) {
  auto r = rescorePose(init, pullWeakDirections(init, icp.pose, model, scene, icfg, cfg.weak_prior), model, scene, icfg);
  if (r && r->fitness < icp.fitness - cfg.max_pull_fit_drop) return std::nullopt;
  return r;
}

std::vector<DepthPose> estimateDepthPoses(
  const CloudXYZ & bin, const cv::Matx33d & K, const cv::Rect & roi, const Cloud & model,
  const std::vector<Eigen::Matrix4f> & known, const DepthPoseConfig & cfg, const PpfMatcher * ppf,
  Eigen::Vector4f * floor, const std::vector<cv::Point> & outline) {
  cfg.check();
  std::vector<DepthPose> result;
  auto t = Clock::now();

  // 2. walls: keep points away from the ROI border
  CloudXYZ::Ptr c(new CloudXYZ);
  for (const auto & p : bin) {
    if (!std::isfinite(p.x + p.y + p.z) || p.z <= 0) continue;
    const cv::Point2f uv = project(K, p.getVector3fMap());
    if (uv.x >= roi.x + cfg.edge_px && uv.x < roi.x + roi.width - cfg.edge_px && uv.y >= roi.y + cfg.edge_px &&
        uv.y < roi.y + roi.height - cfg.edge_px && (outline.empty() || cv::pointPolygonTest(outline, uv, true) >= cfg.edge_px)) {
      c->push_back(p);
    }
  }
  if (c->size() < static_cast<size_t>(cfg.cluster_min)) return result;

  // 3. floor: biggest plane, behind the median depth
  Cloud band;
  std::optional<Eigen::Vector4f> floor_plane;  // n.p + d = height above it
  {
    std::vector<float> zs;
    for (const auto & p : *c) zs.push_back(p.z);
    std::nth_element(zs.begin(), zs.begin() + zs.size() / 2, zs.end());
    const float zmed = zs[zs.size() / 2];
    Eigen::Vector4f fl;
    pcl::PointIndices in;
    if (fitPlane(c, cfg.floor_dist, 500, fl, in) &&
        in.indices.size() >= static_cast<size_t>(cfg.floor_min_frac * c->size())) {
      Eigen::Vector3f cen = Eigen::Vector3f::Zero();
      for (int i : in.indices) cen += (*c)[i].getVector3fMap();
      cen /= static_cast<float>(in.indices.size());
      bool is_floor = cen.z() > zmed;
      if (cfg.expected_floor) {
        const Eigen::Vector3f en = cfg.expected_floor->head<3>();
        const double deg = std::acos(std::min(1.f, std::abs(fl.head<3>().dot(en)) / en.norm())) * 180.0 / M_PI;
        const double off = (en.dot(cen) + (*cfg.expected_floor)[3]) / en.norm();  // centroid height above it
        is_floor = deg <= cfg.floor_check_deg && std::abs(off) <= cfg.floor_check_m;
        if (!is_floor) {
          std::cerr << "[depth_pose] largest plane is " << deg << " deg, " << off * 1000 << " mm off the expected floor, floor kept\n";
          // Most points on one plane tilted off the TF floor: the camera moved or the TF is stale, so every height and
          // tilt would be wrong. A layer of box tops lies parallel to the floor and never trips this (full bin).
          if (deg > cfg.floor_check_deg && 2 * in.indices.size() >= c->size()) {
            throw std::runtime_error("floor rejected: largest plane (" + std::to_string(100 * in.indices.size() / c->size()) +
                                     " % of bin points) is " + std::to_string(std::lround(deg)) +
                                     " deg off the TF floor - camera moved or TF stale?");
          }
        }
      } else if (!is_floor) {
        std::cerr << "[depth_pose] largest plane is not behind the median depth, floor kept\n";
      }
      if (is_floor) {
        if (fl.head<3>().dot(cen) > 0) fl = -fl;  // normal toward camera
        floor_plane = fl / fl.head<3>().norm();
        if (floor) *floor = *floor_plane;
        CloudXYZ::Ptr keep(new CloudXYZ);
        pcl::PointNormal q;
        q.getNormalVector3fMap() = fl.head<3>();
        for (const auto & p : *c) {
          const double d = fl.head<3>().dot(p.getVector3fMap()) + fl[3];
          if (d >= cfg.floor_margin) {
            keep->push_back(p);
          } else if (d >= -cfg.floor_dist) {  // floor + box feet: only used as ICP scene, not to find faces
            q.getVector3fMap() = p.getVector3fMap();
            band.push_back(q);
          }
        }
        c = keep;
      }
    } else {
      std::cerr << "[depth_pose] no floor found\n";
    }
  }

  // 4. drop points explained by known poses
  for (const auto & T : known) {
    Cloud moved;
    pcl::transformPointCloudWithNormals(model, moved, T);
    pcl::KdTreeFLANN<pcl::PointNormal> tree;
    tree.setInputCloud(moved.makeShared());
    CloudXYZ::Ptr keep(new CloudXYZ);
    std::vector<int> idx(1);
    std::vector<float> d2(1);
    pcl::PointNormal q;
    for (const auto & p : *c) {
      q.x = p.x; q.y = p.y; q.z = p.z;
      if (tree.nearestKSearch(q, 1, idx, d2) > 0 && d2[0] < cfg.explain_dist * cfg.explain_dist) continue;
      keep->push_back(p);
    }
    c = keep;
  }
  if (c->size() < static_cast<size_t>(cfg.cluster_min)) return result;
  const double t_filter = msSince(t);
  t = Clock::now();

  // 5. normals (toward the camera at the origin)
  pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal> ne;
  ne.setInputCloud(c);
  ne.setSearchMethod(pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>));
  ne.setRadiusSearch(cfg.normal_radius);
  ne.setViewPoint(0, 0, 0);
  pcl::PointCloud<pcl::Normal> nrm;
  ne.compute(nrm);

  // 6. clusters -> planes -> patches -> candidates
  const auto clusters = euclid<CloudXYZ>(c, cfg.cluster_tol, cfg.cluster_min);
  std::vector<Cloud> scenes, objs;  // objs: box points per cluster for PPF (empty when ppf is off)
  std::vector<Candidate> cands;
  const double t_cluster = msSince(t);
  t = Clock::now();
  pcl::KdTreeFLANN<pcl::PointNormal> band_tree;  // built once, searched per cluster
  if (!band.empty()) band_tree.setInputCloud(band.makeShared());
  for (const auto & cl : clusters) {
    CloudXYZ::Ptr cx(new CloudXYZ);
    std::vector<Eigen::Vector3f> cn;
    Cloud sc;
    for (int i : cl.indices) {
      const auto & p = (*c)[i];
      const auto & n = nrm[i];
      if (!std::isfinite(n.normal_x + n.normal_y + n.normal_z)) continue;
      cx->push_back(p);
      cn.emplace_back(n.normal_x, n.normal_y, n.normal_z);
      pcl::PointNormal q;
      q.x = p.x; q.y = p.y; q.z = p.z;
      q.normal_x = n.normal_x; q.normal_y = n.normal_y; q.normal_z = n.normal_z;
      sc.push_back(q);
    }
    objs.push_back(ppf ? sc : Cloud());  // box points only (before the floor band): what PPF should see
    if (!band.empty()) {  // floor/box-foot points next to the cluster (the floor cut must not pull the ICP)
      std::vector<char> take(band.size(), 0);
      std::vector<int> idx;
      std::vector<float> d2;
      const size_t n_obj = sc.size();
      for (size_t i = 0; i < n_obj; ++i) {
        if (band_tree.radiusSearch(sc[i], cfg.cluster_tol, idx, d2) > 0) {
          for (int k : idx) take[k] = 1;
        }
      }
      for (size_t k = 0; k < band.size(); ++k) {
        if (take[k]) sc.push_back(band[k]);
      }
    }
    scenes.push_back(std::move(sc));
    for (int k = 0; k < cfg.max_planes && cx->size() >= static_cast<size_t>(cfg.min_plane_points); ++k) {
      Eigen::Vector4f pl;
      pcl::PointIndices in;
      if (!fitPlane(cx, cfg.plane_dist, cfg.plane_max_iter, pl, in)) break;
      std::vector<char> used(cx->size(), 0);
      CloudXYZ::Ptr face(new CloudXYZ);
      for (int i : in.indices) {
        if (std::abs(cn[i].dot(pl.head<3>())) >= cfg.plane_normal_cos) {
          face->push_back((*cx)[i]);
          used[i] = 1;
        }
      }
      if (face->size() < static_cast<size_t>(cfg.min_plane_points)) break;
      for (const auto & pc : euclid<CloudXYZ>(face, cfg.cluster_tol, cfg.min_plane_points)) {
        CloudXYZ patch;
        pcl::copyPointCloud(*face, pc.indices, patch);
        patchCandidates(patch, pl, cfg, scenes.size() - 1, cands, floor_plane);
      }
      CloudXYZ::Ptr rest(new CloudXYZ);
      std::vector<Eigen::Vector3f> rn;
      for (size_t i = 0; i < cx->size(); ++i) {
        if (!used[i]) {
          rest->push_back((*cx)[i]);
          rn.push_back(cn[i]);
        }
      }
      cx = rest;
      cn = std::move(rn);
    }
  }
  const double t_planes = msSince(t);
  t = Clock::now();

  // 10. ICP, biggest patches first; a candidate that lands on an accepted pose only adds a face
  std::stable_sort(cands.begin(), cands.end(), [](const Candidate & a, const Candidate & b) { return a.pts > b.pts; });
  int icp_runs = 0;
  std::vector<char> covered(scenes.size(), 0);  // cluster got a pose (face-fit first, PPF only for the rest)
  auto tryCand = [&](const Candidate & cd) {
    bool dup = false;
    for (auto & r : result) {
      if ((r.pose.block<3, 1>(0, 3) - cd.init.block<3, 1>(0, 3)).norm() < cfg.dedup_dist &&
          symRotErr(r.pose.block<3, 3>(0, 0), cd.init.block<3, 3>(0, 0)) < 15.0) {
        ++r.faces;
        dup = true;
        break;
      }
    }
    if (dup) {
      covered[cd.cluster] = 1;
      return;
    }
    ++icp_runs;
    // Model points seen at a grazing angle have no scene points (the sensor misses them): leave them out.
    Cloud seen;
    {
      const Eigen::Matrix3f R = cd.init.topLeftCorner(3, 3);
      for (const auto & p : model) {
        const Eigen::Vector3f pw = R * p.getVector3fMap() + cd.init.block<3, 1>(0, 3);
        if ((R * p.getNormalVector3fMap()).dot(pw) < -cfg.min_view_cos * pw.norm()) seen.push_back(p);
      }
    }
    // jump checked after the pull: on a flat patch wider than the box (a touching twin) ICP slides/turns freely
    const bool pull = cd.source != "ppf";
    auto r = refinePose(cd.init, seen, scenes[cd.cluster], pull ? withoutJump(cfg.icp) : cfg.icp);
    if (r && pull) r = pullAndRescore(cd.init, *r, seen, scenes[cd.cluster], cfg.icp, cfg);
    if (!r) return;
    covered[cd.cluster] = 1;
    bool merged = false;
    for (auto & o : result) {
      if ((o.pose.block<3, 1>(0, 3) - r->pose.block<3, 1>(0, 3)).norm() < cfg.dedup_dist) {
        ++o.faces;
        // A PPF pose never replaces a SIFT/face-fit pose: on a cuboid it can fit well with the wrong rotation.
        if (cd.source != "ppf" && r->fitness > o.fitness) {
          o.pose = r->pose;
          o.fitness = r->fitness;
          o.rmse_m = r->rmse_m;
          o.source = cd.source;
        }
        merged = true;
        break;
      }
    }
    if (!merged) result.push_back({r->pose, r->fitness, r->rmse_m, 1, cd.source});
  };
  for (const auto & cd : cands) tryCand(cd);
  size_t n_ppf = 0;
  if (ppf) {  // guide §5.7: PPF only on clusters face-fit could not explain (slow, ambiguous on single faces)
    for (size_t k = 0; k < scenes.size(); ++k) {
      if (covered[k]) continue;
      for (const auto & T : ppf->match(objs[k])) {
        ++n_ppf;
        tryCand({T, k, 0, "ppf"});
      }
    }
  }
  std::cerr << "[depth_pose] filter " << t_filter << " ms, normals+clusters " << t_cluster << " ms, planes "
            << t_planes << " ms, icp " << msSince(t) << " ms (" << icp_runs << "/" << cands.size()
            << " candidates, " << n_ppf << " ppf), " << result.size() << " poses\n";
  return result;
}

}  // namespace ar4_perception

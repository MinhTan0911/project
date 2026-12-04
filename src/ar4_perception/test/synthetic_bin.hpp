#pragma once
// Synthetic bin scene generator shared by test_depth_pose and test_pick_select.
#include "ar4_core/init_pose.hpp"

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <string>
#include <random>
#include <vector>

namespace synth {
using CloudXYZ = pcl::PointCloud<pcl::PointXYZ>;

inline const cv::Matx33d kK(570.3422047415297, 0, 319.5, 0, 570.3422047415297, 239.5, 0, 0, 1);
inline const double kFloorZ = 0.80;

// Box pose: long axis along `d`, X axis horizontal; rests on the floor (farthest corner at kFloorZ).
inline Eigen::Matrix4f boxPose(float x, float y, const Eigen::Vector3f & d_in) {
  const Eigen::Vector3f d = d_in.normalized();
  Eigen::Vector3f c0 = d.cross(Eigen::Vector3f::UnitZ());
  if (c0.norm() < 1e-3f) c0 = Eigen::Vector3f::UnitX();
  c0.normalize();
  Eigen::Matrix3f R;
  R.col(0) = c0;
  R.col(2) = d;
  R.col(1) = d.cross(c0);
  float zmax = -1e9f;
  for (int i = 0; i < 8; ++i) {
    const Eigen::Vector3f corner((i & 1 ? 1 : -1) * 0.0225f, (i & 2 ? 1 : -1) * 0.015f, (i & 4 ? 1 : -1) * 0.06f);
    zmax = std::max(zmax, (R * corner).z());
  }
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  T.block<3, 3>(0, 0) = R;
  T.block<3, 1>(0, 3) = Eigen::Vector3f(x, y, static_cast<float>(kFloorZ) - zmax);
  return T;
}

inline Eigen::Vector3f dirOf(double phi_deg, double tilt_deg) {  // tilt > 0 raises the far end toward the camera
  const double p = phi_deg * M_PI / 180.0, t = tilt_deg * M_PI / 180.0;
  return {static_cast<float>(std::cos(t) * std::cos(p)), static_cast<float>(std::cos(t) * std::sin(p)),
          static_cast<float>(-std::sin(t))};
}

struct Bin {
  CloudXYZ cloud;          // noisy, voxelised, in the ROI
  cv::Rect roi;
  std::vector<Eigen::Matrix4f> gt;
  std::vector<bool> findable;  // >= 50 % of a face visible
};

// z-depth of the ray (x/z, y/z) = (dx, dy) against one box (slab test in the box frame); inf on a miss.
inline float rayBox(const Eigen::Matrix4f & T, float dx, float dy) {
  const Eigen::Matrix3f Rt = T.topLeftCorner(3, 3).transpose();
  const Eigen::Vector3f o = Rt * (-T.block<3, 1>(0, 3)), d = Rt * Eigen::Vector3f(dx, dy, 1.f);
  const float h[3] = {0.0225f, 0.015f, 0.06f};
  float t0 = 0, t1 = std::numeric_limits<float>::infinity();
  for (int a = 0; a < 3; ++a) {
    if (std::abs(d[a]) < 1e-9f) {
      if (std::abs(o[a]) > h[a]) return t1;
      continue;
    }
    float ta = (-h[a] - o[a]) / d[a], tb = (h[a] - o[a]) / d[a];
    if (ta > tb) std::swap(ta, tb);
    t0 = std::max(t0, ta);
    t1 = std::min(t1, tb);
  }
  return t0 <= t1 ? t0 : std::numeric_limits<float>::infinity();
}

// Nearest of floor (z = zf), the four walls (inner faces, 120 mm high) and the boxes along the ray (dx, dy, 1).
inline float rayDepth(const std::vector<Eigen::Matrix4f> & boxes, float dx, float dy, float hx, float hy, float zf) {
  float z = zf;
  const float zw = zf - 0.12f;
  if (dx != 0) {
    const float t = (dx > 0 ? hx : -hx) / dx;
    if (t >= zw && t < z && std::abs(dy * t) <= hy) z = t;
  }
  if (dy != 0) {
    const float t = (dy > 0 ? hy : -hy) / dy;
    if (t >= zw && t < z && std::abs(dx * t) <= hx) z = t;
  }
  for (const auto & T : boxes) z = std::min(z, rayBox(T, dx, dy));
  return z;
}

// Bin 0.40 x 0.30 m, floor z = 0.80, walls 120 mm high; `boxes` are model->camera poses.
inline Bin makeBin(const std::vector<Eigen::Matrix4f> & boxes, unsigned seed, bool with_boxes = true) {
  const float hx = 0.2f, hy = 0.15f, zf = static_cast<float>(kFloorZ);
  const std::vector<Eigen::Matrix4f> placed = with_boxes ? boxes : std::vector<Eigen::Matrix4f>();
  cv::Mat depth(480, 640, CV_32F, cv::Scalar(std::numeric_limits<float>::infinity()));
  for (int v = 0; v < 480; ++v) {
    for (int u = 0; u < 640; ++u) {
      depth.at<float>(v, u) = rayDepth(placed, static_cast<float>((u - kK(0, 2)) / kK(0, 0)),
                                       static_cast<float>((v - kK(1, 2)) / kK(1, 1)), hx, hy, zf);
    }
  }

  Bin b;
  const int m = 14;  // ROI = projected inner floor + 14 px: the wall faces fall at the border
  const int u0 = static_cast<int>(kK(0, 2) - kK(0, 0) * hx / zf) - m, u1 = static_cast<int>(kK(0, 2) + kK(0, 0) * hx / zf) + m;
  const int v0 = static_cast<int>(kK(1, 2) - kK(1, 1) * hy / zf) - m, v1 = static_cast<int>(kK(1, 2) + kK(1, 1) * hy / zf) + m;
  b.roi = cv::Rect(u0, v0, u1 - u0, v1 - v0);
  std::mt19937 rng(seed);
  std::normal_distribution<float> noise(0.f, 0.0015f);
  CloudXYZ raw;
  for (int v = b.roi.y; v < b.roi.br().y; ++v) {
    for (int u = b.roi.x; u < b.roi.br().x; ++u) {
      const float z = depth.at<float>(v, u);
      if (!std::isfinite(z)) continue;
      const float zn = z + noise(rng);
      raw.emplace_back(static_cast<float>((u - kK(0, 2)) / kK(0, 0) * zn), static_cast<float>((v - kK(1, 2)) / kK(1, 1) * zn), zn);
    }
  }
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setInputCloud(raw.makeShared());
  vg.setLeafSize(0.003f, 0.003f, 0.003f);
  vg.filter(b.cloud);

  b.gt = boxes;
  for (const auto & T : boxes) {  // visible fraction of each face
    bool ok = false;
    const float h[3] = {0.0225f, 0.015f, 0.06f};
    for (int ax = 0; ax < 3 && !ok; ++ax) {
      for (int sgn = -1; sgn <= 1 && !ok; sgn += 2) {
        int vis = 0, tot = 0;
        const int a1 = (ax + 1) % 3, a2 = (ax + 2) % 3;
        for (float u = -h[a1]; u <= h[a1]; u += 0.003f) {
          for (float v = -h[a2]; v <= h[a2]; v += 0.003f) {
            Eigen::Vector3f p;
            p[ax] = sgn * h[ax];
            p[a1] = u;
            p[a2] = v;
            p = T.block<3, 3>(0, 0) * p + T.block<3, 1>(0, 3);
            const int pu = static_cast<int>(std::lround(kK(0, 0) * p.x() / p.z() + kK(0, 2)));
            const int pv = static_cast<int>(std::lround(kK(1, 1) * p.y() / p.z() + kK(1, 2)));
            ++tot;
            if (pu >= 0 && pv >= 0 && pu < 640 && pv < 480 && std::abs(depth.at<float>(pv, pu) - p.z()) < 0.0015f) ++vis;
          }
        }
        ok = vis >= 0.5 * tot && tot > 0;
      }
    }
    b.findable.push_back(ok);
  }
  return b;
}

// Bilinear BGR sample of `img` at (u, v) pixels, clamped.
inline cv::Vec3f texel(const cv::Mat & img, float u, float v) {
  u = std::clamp(u, 0.f, img.cols - 1.001f);
  v = std::clamp(v, 0.f, img.rows - 1.001f);
  const int x = static_cast<int>(u), y = static_cast<int>(v);
  const float fx = u - x, fy = v - y;
  return (cv::Vec3f(img.at<cv::Vec3b>(y, x)) * (1 - fx) + cv::Vec3f(img.at<cv::Vec3b>(y, x + 1)) * fx) * (1 - fy) +
         (cv::Vec3f(img.at<cv::Vec3b>(y + 1, x)) * (1 - fx) + cv::Vec3f(img.at<cv::Vec3b>(y + 1, x + 1)) * fx) * fy;
}

struct Frame {
  cv::Mat color;  // 640x480 BGR
  cv::Mat depth;  // 640x480 uint16 mm, 0 = none
};

// Colour + depth of the bin scene of makeBin. Box faces get textures[face name] (the face's own template image,
// Lambert-shaded); floor / walls = grey. Gaussian noise: 2 grey levels on colour, 1.5 mm on depth.
inline Frame renderScene(const std::vector<Eigen::Matrix4f> & boxes, const std::map<std::string, cv::Mat> & textures,
                         unsigned seed) {
  const float hx = 0.2f, hy = 0.15f, zf = static_cast<float>(kFloorZ);
  const Eigen::Vector3f h(0.0225f, 0.015f, 0.06f);
  const auto faces = ar4_perception::defaultFaces();
  std::mt19937 rng(seed);
  std::normal_distribution<float> gray_noise(0.f, 2.f), depth_noise(0.f, 0.0015f);
  Frame f{cv::Mat(480, 640, CV_8UC3), cv::Mat(480, 640, CV_16U, cv::Scalar(0))};
  for (int v = 0; v < 480; ++v) {
    for (int u = 0; u < 640; ++u) {
      const float dx = static_cast<float>((u - kK(0, 2)) / kK(0, 0)), dy = static_cast<float>((v - kK(1, 2)) / kK(1, 1));
      const float z = rayDepth(boxes, dx, dy, hx, hy, zf);
      cv::Vec3f c(150.f, 150.f, 150.f);
      for (const auto & T : boxes) {
        if (rayBox(T, dx, dy) != z) continue;
        const Eigen::Vector3f p = T.topLeftCorner(3, 3).transpose() * (Eigen::Vector3f(dx * z, dy * z, z) - T.block<3, 1>(0, 3));
        int ax = 0;  // face = axis where the hit lies on the slab
        for (int a = 1; a < 3; ++a) if (std::abs(p[a]) / h[a] > std::abs(p[ax]) / h[ax]) ax = a;
        const Eigen::Vector3f n = Eigen::Vector3f::Unit(ax) * (p[ax] > 0 ? 1.f : -1.f);
        for (const auto & [name, fa] : faces) {
          const auto tex = textures.find(name);
          if (!fa.normal.isApprox(n) || tex == textures.end()) continue;
          const Eigen::Vector3f up = fa.normal.cross(fa.right);
          const float W = fa.right.cwiseAbs().dot(h), H = up.cwiseAbs().dot(h);
          const float tu = (p.dot(fa.right) + W) / (2 * W) * tex->second.cols, tv = (H - p.dot(up)) / (2 * H) * tex->second.rows;
          const Eigen::Vector3f ray = Eigen::Vector3f(dx, dy, 1.f).normalized();
          c = texel(tex->second, tu, tv) * std::abs((T.topLeftCorner(3, 3) * n).dot(ray));
        }
      }
      f.color.at<cv::Vec3b>(v, u) = cv::Vec3b(cv::saturate_cast<uchar>(c[0] + gray_noise(rng)),
        cv::saturate_cast<uchar>(c[1] + gray_noise(rng)), cv::saturate_cast<uchar>(c[2] + gray_noise(rng)));
      f.depth.at<uint16_t>(v, u) = cv::saturate_cast<uint16_t>((z + depth_noise(rng)) * 1000.f);
    }
  }
  return f;
}

}  // namespace synth

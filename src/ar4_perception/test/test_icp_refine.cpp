#include "ar4_core/icp_refine.hpp"
#include "ar4_core/init_pose.hpp"
#include "ar4_core/model_prep.hpp"
#include "ar4_core/sample_io.hpp"
#include "ar4_core/scene_crop.hpp"

#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <random>

#ifndef AR4_SAMPLE_DIR
#define AR4_SAMPLE_DIR ""
#endif
#ifndef AR4_MODEL_PLY
#define AR4_MODEL_PLY ""
#endif

using namespace ar4_perception;
using Cloud = pcl::PointCloud<pcl::PointNormal>;

namespace {

bool haveModel() { return std::filesystem::exists(AR4_MODEL_PLY); }

const Cloud & model() {
  static const Cloud m = prepareModel(AR4_MODEL_PLY);
  return m;
}

Eigen::Matrix4f makePose(const Eigen::Matrix3f & R, const Eigen::Vector3f & t) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  T.block<3, 3>(0, 0) = R;
  T.block<3, 1>(0, 3) = t;
  return T;
}

Eigen::Matrix3f rot(const Eigen::Vector3f & axis, double deg) {
  return Eigen::AngleAxisf(static_cast<float>(deg * M_PI / 180.0), axis.normalized()).toRotationMatrix();
}

Eigen::Vector3f randDir(std::mt19937 & rng) {
  std::normal_distribution<float> n(0.f, 1.f);
  return Eigen::Vector3f(n(rng), n(rng), n(rng)).normalized();
}

void addVisible(const Cloud & model, const Eigen::Matrix4f & T, const Eigen::Vector3f & shift, std::mt19937 & rng,
                Cloud & out) {
  Cloud moved;
  pcl::transformPointCloudWithNormals(model, moved, T);
  std::normal_distribution<float> nz(0.f, 0.0015f);
  for (auto p : moved) {
    p.x += shift.x();
    p.y += shift.y();
    p.z += shift.z();
    if (p.normal_x * p.x + p.normal_y * p.y + p.normal_z * p.z >= 0) continue;
    p.x += nz(rng);
    p.y += nz(rng);
    p.z += nz(rng);
    out.push_back(p);
  }
}

struct Synth {
  Cloud scene;
  Eigen::Matrix4f gt;
};

// Visible model (+1.5 mm noise) + a neighbour box beside it (75 mm along the short side, 30 mm gap) + a 200 x 150 mm wall 30 mm behind the box.
Synth makeScene(std::mt19937 & rng) {
  std::uniform_real_distribution<float> U(-1.f, 1.f);
  const float a = U(rng) * static_cast<float>(M_PI);
  Synth s;
  const Eigen::Matrix3f R = rot(Eigen::Vector3f::UnitZ(), U(rng) * 180.0) *
                            rot({std::cos(a), std::sin(a), 0}, 25.0 * std::abs(U(rng))) *
                            Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::UnitY(), -Eigen::Vector3f::UnitZ())
                              .toRotationMatrix();
  s.gt = makePose(R, {0.08f * U(rng), 0.06f * U(rng), 0.74f + 0.04f * U(rng)});
  addVisible(model(), s.gt, Eigen::Vector3f::Zero(), rng, s.scene);
  addVisible(model(), s.gt, 0.075f * R.col(0), rng, s.scene);
  for (float x = -0.1f; x <= 0.1f; x += 0.003f) {
    for (float y = -0.075f; y <= 0.075f; y += 0.003f) {
      pcl::PointNormal p;
      p.x = s.gt(0, 3) + x;
      p.y = s.gt(1, 3) + y;
      p.z = s.gt(2, 3) + 0.045f + 0.03f;
      p.normal_x = p.normal_y = 0;
      p.normal_z = -1;
      s.scene.push_back(p);
    }
  }
  return s;
}

Eigen::Matrix4f perturb(const Eigen::Matrix4f & gt, double max_deg, double max_m, std::mt19937 & rng) {
  std::uniform_real_distribution<double> U(0.5, 1.0);
  Eigen::Matrix4f T = gt;
  T.block<3, 3>(0, 0) = rot(randDir(rng), max_deg * U(rng)) * gt.block<3, 3>(0, 0);
  T.block<3, 1>(0, 3) += randDir(rng) * static_cast<float>(max_m * U(rng));
  return T;
}

// Box is symmetric under 180 deg about each model axis.
double rotErr(const Eigen::Matrix4f & est, const Eigen::Matrix4f & gt) {
  const Eigen::Matrix3f D = est.block<3, 3>(0, 0).transpose() * gt.block<3, 3>(0, 0);
  double best = 1e9;
  for (const auto & S : {Eigen::Matrix3f::Identity().eval(), rot(Eigen::Vector3f::UnitX(), 180).eval(),
                         rot(Eigen::Vector3f::UnitY(), 180).eval(), rot(Eigen::Vector3f::UnitZ(), 180).eval()}) {
    best = std::min(best, Eigen::AngleAxisf(D * S).angle() * 180.0 / M_PI);
  }
  return best;
}

double transErr(const Eigen::Matrix4f & a, const Eigen::Matrix4f & b) {
  return (a.block<3, 1>(0, 3) - b.block<3, 1>(0, 3)).norm();
}

void expectRotation(const Eigen::Matrix4f & T) {
  const Eigen::Matrix3f R = T.block<3, 3>(0, 0);
  EXPECT_NEAR(R.determinant(), 1.0, 1e-4);
  EXPECT_LT((R.transpose() * R - Eigen::Matrix3f::Identity()).norm(), 1e-4);
}

}  // namespace

TEST(IcpRefine, Synthetic) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  std::mt19937 rng(11);
  double worst_r = 0, worst_t = 0;
  for (int i = 0; i < 20; ++i) {
    const auto s = makeScene(rng);
    const auto init = perturb(s.gt, 10, 0.015, rng);
    const auto r = refinePose(init, model(), s.scene);
    ASSERT_TRUE(r.has_value()) << "run " << i;
    worst_r = std::max(worst_r, rotErr(r->pose, s.gt));
    worst_t = std::max(worst_t, transErr(r->pose, s.gt));
    expectRotation(r->pose);
  }
  std::cout << "[IcpRefine] worst rot " << worst_r << " deg, worst t " << worst_t * 1000 << " mm" << std::endl;
  EXPECT_LE(worst_r, 2.0);
  EXPECT_LE(worst_t, 0.002);
}

TEST(IcpRefine, WrongInit) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  std::mt19937 rng(13);
  int accepted = 0;
  for (int i = 0; i < 10; ++i) {
    const auto s = makeScene(rng);
    Eigen::Matrix4f init = s.gt;
    init.block<3, 3>(0, 0) = rot(randDir(rng), 30) * s.gt.block<3, 3>(0, 0);
    const auto r = refinePose(init, model(), s.scene);
    if (!r) continue;
    ++accepted;
    EXPECT_LE(rotErr(r->pose, s.gt), 2.0) << "run " << i;
    EXPECT_LE(transErr(r->pose, s.gt), 0.002) << "run " << i;
    expectRotation(r->pose);
  }
  std::cout << "[IcpRefine] 30 deg init: " << accepted << "/10 accepted" << std::endl;
}

TEST(IcpRefine, Rejections) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  std::mt19937 rng(3);
  const auto s = makeScene(rng);
  EXPECT_TRUE(refinePose(s.gt, model(), s.scene).has_value());
  EXPECT_FALSE(refinePose(s.gt, model(), Cloud()).has_value());

  Cloud wall;  // wall only
  for (const auto & p : s.scene) {
    if (std::abs(p.normal_z + 1.f) < 1e-6f) wall.push_back(p);
  }
  EXPECT_FALSE(refinePose(s.gt, model(), wall).has_value());

  IcpConfig cfg;
  cfg.max_corr = {};
  EXPECT_THROW(refinePose(s.gt, model(), s.scene, cfg), std::invalid_argument);
  cfg.max_corr = {0.005, 0.010};
  EXPECT_THROW(cfg.check(), std::invalid_argument);
  cfg = IcpConfig();
  cfg.max_rmse = 0;
  EXPECT_THROW(cfg.check(), std::invalid_argument);
  cfg = IcpConfig();
  cfg.min_view_cos = 1;
  EXPECT_THROW(cfg.check(), std::invalid_argument);
  EXPECT_NO_THROW(IcpConfig().check());
}

TEST(IcpRefine, Timing) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  std::mt19937 rng(5);
  const auto s = makeScene(rng);
  const auto init = perturb(s.gt, 10, 0.015, rng);
  refinePose(init, model(), s.scene);  // warm-up
  std::vector<double> ms;
  for (int i = 0; i < 10; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    refinePose(init, model(), s.scene);
    ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
  }
  std::sort(ms.begin(), ms.end());
  std::cout << "[IcpRefine] refinePose median: " << ms[5] << " ms" << std::endl;
#ifdef NDEBUG
  EXPECT_LT(ms[5], 100.0);
#endif
}

namespace {
double sceneIn5mm(const Eigen::Matrix4f & pose, const Cloud & scene) {
  Cloud moved;
  pcl::transformPointCloudWithNormals(model(), moved, pose);
  pcl::KdTreeFLANN<pcl::PointNormal> tree;
  tree.setInputCloud(moved.makeShared());
  size_t near = 0;
  std::vector<int> idx(1);
  std::vector<float> d2(1);
  for (const auto & p : scene) {
    if (tree.nearestKSearch(p, 1, idx, d2) > 0 && d2[0] <= 0.005f * 0.005f) ++near;
  }
  return static_cast<double>(near) / static_cast<double>(scene.size());
}
}  // namespace

// Live 2026-12-01: long_b (120 x 30 mm) up, facing the camera within 7 deg; the SIFT crop holds that face only. The
// 120 x 45 mm side face at ~83 deg used to count as visible, so fitness stayed ~0.4 and a right pose was dropped.
TEST(IcpRefine, NarrowFaceOnlyInScene) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const Eigen::Vector3f t(0.03f, 0.2f, 0.85f), u = t.normalized();
  const Eigen::Matrix3f R0 = Eigen::Quaternionf::FromTwoVectors(-Eigen::Vector3f::UnitX(), -u).toRotationMatrix();
  const Eigen::Matrix4f gt = makePose(rot(R0.col(2), 7.0) * R0, t);
  Cloud moved, scene;
  pcl::transformPointCloudWithNormals(model(), moved, gt);
  const Eigen::Vector3f top = -gt.block<3, 1>(0, 0);  // long_b outward normal
  for (const auto & p : moved) {
    if (p.getNormalVector3fMap().dot(top) > 0.95f) scene.push_back(p);
  }
  ASSERT_GT(scene.size(), 50u);
  IcpConfig all_facing;
  all_facing.min_view_cos = 0;  // the old rule: every point with n . p < 0
  EXPECT_FALSE(refinePose(gt, model(), scene, all_facing).has_value());
  const auto r = refinePose(gt, model(), scene);
  ASSERT_TRUE(r.has_value());
  EXPECT_GE(r->fitness, 0.8);  // 0.86: points near the face edges keep blended normals
  EXPECT_LT(rotErr(r->pose, gt), 2.0);
  EXPECT_LT(transErr(r->pose, gt), 0.003);
}

TEST(IcpRefine, Sample000) {
  const std::filesystem::path dir = AR4_SAMPLE_DIR;
  if (!haveModel() || !std::filesystem::exists(dir / "info.json")) GTEST_SKIP() << "Missing model or sample";
  const auto sample = loadSample(dir);
  // Same "Vinamilk 180" quad as InitPose.Sample000.
  const std::array<cv::Point2f, 4> quad = {
    cv::Point2f(368, 222), cv::Point2f(468, 212), cv::Point2f(467, 262), cv::Point2f(365, 253)};
  Detection det;
  det.face = "front";
  det.corners = quad;  // landscape template: long edge TL->TR
  det.center = (quad[0] + quad[2]) * 0.5f;
  for (auto & p : det.corners) p = det.center + (p - det.center) * 0.88f;
  const auto scene = cropScene(quad, sample.depth, sample.K, sample.K, sample.depth_scale, sample.z_range);
  const auto init = estimateInitPose(det, sample.K, scene);
  ASSERT_TRUE(init.has_value());

  const auto t0 = std::chrono::steady_clock::now();
  const auto r = refinePose(init->pose, model(), scene);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_TRUE(r.has_value());
  const double before = sceneIn5mm(init->pose, scene), after = sceneIn5mm(r->pose, scene);
  std::cout << "[IcpRefine] sample_000: " << ms << " ms, fitness " << r->fitness << ", rmse " << r->rmse_m * 1000
            << " mm, iterations " << r->iterations << ", scene-in-5mm " << before * 100 << " -> " << after * 100
            << " %" << std::endl;
  expectRotation(r->pose);
  EXPECT_GE(r->fitness, 0.7);
  EXPECT_LE(r->rmse_m, 0.003);
  EXPECT_GE(after, 0.7);
  EXPECT_GE(after, before);
}

// rescorePose: the gates refinePose applies, on a pose given from outside (pullWeakDirections output).
TEST(IcpRefine, Rescore) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  std::mt19937 rng(3);
  const auto s = makeScene(rng);
  const auto r = rescorePose(s.gt, s.gt, model(), s.scene);
  ASSERT_TRUE(r.has_value());
  EXPECT_GT(r->fitness, 0.9);
  Eigen::Matrix4f off = s.gt;
  off(0, 3) += 0.04f;
  EXPECT_FALSE(rescorePose(s.gt, off, model(), s.scene).has_value());  // 40 mm from init: jump
  EXPECT_FALSE(rescorePose(off, off, model(), s.scene).has_value());   // no jump, but fits nothing
}

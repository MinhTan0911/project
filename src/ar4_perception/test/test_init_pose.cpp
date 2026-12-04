#include "ar4_core/init_pose.hpp"
#include "ar4_core/model_prep.hpp"
#include "ar4_core/sample_io.hpp"
#include "ar4_core/scene_crop.hpp"
#include "ar4_core/sift_detector.hpp"

#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <random>

#ifndef AR4_SAMPLE_DIR
#define AR4_SAMPLE_DIR ""
#endif
#ifndef AR4_MODEL_PLY
#define AR4_MODEL_PLY ""
#endif
#ifndef AR4_TEMPLATE_DIR
#define AR4_TEMPLATE_DIR ""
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
  return Eigen::AngleAxisf(static_cast<float>(deg * M_PI / 180.0), axis).toRotationMatrix();
}

const cv::Matx33d kK(570, 0, 319.5, 0, 570, 239.5, 0, 0, 1);
const Eigen::Vector3f kDims(0.045f, 0.030f, 0.120f);

struct FaceGeom { float W, H, T; Eigen::Vector3f up; };

FaceGeom geom(const FaceAxes & f) {
  const Eigen::Vector3f up = f.normal.cross(f.right);
  return {f.right.cwiseAbs().dot(kDims), up.cwiseAbs().dot(kDims), f.normal.cwiseAbs().dot(kDims), up};
}

cv::Point2f project(const Eigen::Vector3f & p) {
  return {static_cast<float>(kK(0, 0) * p.x() / p.z() + kK(0, 2)), static_cast<float>(kK(1, 1) * p.y() / p.z() + kK(1, 2))};
}

struct Synth {
  Cloud scene;
  Detection det;
  Eigen::Matrix4f T;
};

// Face `face` tilted `tilt` deg away from the camera, random yaw/position; scene = visible model points + z noise;
// corners = projected face corners TL,TR,BR,BL (+ pixel noise).
Synth makeScene(const std::string & face, double tilt, std::mt19937 & rng) {
  std::uniform_real_distribution<float> U(-1.f, 1.f);
  const FaceAxes f = defaultFaces().at(face);
  const FaceGeom g = geom(f);
  const float a = U(rng) * static_cast<float>(M_PI);
  const Eigen::Matrix3f R =
    rot(Eigen::Vector3f::UnitZ(), U(rng) * 180.0) * rot({std::cos(a), std::sin(a), 0}, tilt) *
    Eigen::Quaternionf::FromTwoVectors(f.normal, -Eigen::Vector3f::UnitZ()).toRotationMatrix();
  Synth s;
  s.T = makePose(R, {0.08f * U(rng), 0.06f * U(rng), 0.74f + 0.04f * U(rng)});
  s.det.face = face;

  Cloud moved;
  pcl::transformPointCloudWithNormals(model(), moved, s.T);
  std::normal_distribution<float> nz(0.f, 0.002f), np(0.f, 1.f);
  for (auto p : moved) {
    if (-(p.normal_x * p.x + p.normal_y * p.y + p.normal_z * p.z) <= 0) continue;
    p.z += nz(rng);
    s.scene.push_back(p);
  }
  const Eigen::Vector3f cm = f.normal * (g.T / 2);
  const Eigen::Vector3f mc[4] = {cm - f.right * (g.W / 2) + g.up * (g.H / 2), cm + f.right * (g.W / 2) + g.up * (g.H / 2),
                                 cm + f.right * (g.W / 2) - g.up * (g.H / 2), cm - f.right * (g.W / 2) - g.up * (g.H / 2)};
  for (int i = 0; i < 4; ++i) {
    s.det.corners[i] = project(R * mc[i] + s.T.block<3, 1>(0, 3)) + cv::Point2f(np(rng), np(rng));
  }
  s.det.center = (s.det.corners[0] + s.det.corners[2]) * 0.5f;
  return s;
}

}  // namespace

TEST(InitPose, FaceTableIsOrthonormal) {
  for (const auto & [name, f] : defaultFaces()) {
    EXPECT_NEAR(f.normal.norm(), 1.0, 1e-6) << name;
    EXPECT_NEAR(f.right.norm(), 1.0, 1e-6) << name;
    EXPECT_NEAR(f.normal.dot(f.right), 0.0, 1e-6) << name;
  }
}

// The table must follow the templates SIFT really loads: the face's TL->TR edge (W) vs TL->BL edge (H) must have
// the template's aspect. The old portrait table failed this for every long face (W 45 mm vs a 648 px wide template).
TEST(InitPose, FaceTableMatchesTemplateAspect) {
  const std::filesystem::path dir = AR4_TEMPLATE_DIR;
  int checked = 0;
  for (const auto & [name, f] : defaultFaces()) {
    const cv::Mat t = cv::imread((dir / (name + ".png")).string(), cv::IMREAD_GRAYSCALE);
    if (t.empty()) continue;
    const FaceGeom g = geom(f);
    const double tpl = static_cast<double>(t.cols) / t.rows, box = g.W / g.H;
    EXPECT_NEAR(std::log(tpl / box), 0.0, 0.25) << name << ": template " << t.cols << "x" << t.rows << ", face "
                                                << g.W * 1000 << "x" << g.H * 1000 << " mm";
    ++checked;
  }
  if (checked == 0) GTEST_SKIP() << "No templates in " << dir;
}

namespace {
// Rotation error, face symmetric under 180 deg about its normal.
double rotErr(const Eigen::Matrix4f & est, const Eigen::Matrix4f & gt, const FaceAxes & f) {
  const Eigen::Matrix3f Re = est.block<3, 3>(0, 0), Rg = gt.block<3, 3>(0, 0);
  const double a = Eigen::AngleAxisf(Re.transpose() * Rg).angle();
  const double b = Eigen::AngleAxisf(Re.transpose() * Rg * rot(f.normal, 180)).angle();
  return std::min(a, b) * 180.0 / M_PI;
}
}  // namespace

TEST(InitPose, SyntheticTilts) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  std::mt19937 rng(7);
  const std::vector<std::pair<std::string, std::vector<double>>> cases = {
    {"front", {0, 15, 25, 35}}, {"long_a", {0, 10, 20}}};
  for (const auto & [face, tilts] : cases) {
    for (double tilt : tilts) {
      double worst_r = 0, worst_t = 0;
      for (int i = 0; i < 10; ++i) {
        const auto s = makeScene(face, tilt, rng);
        const auto r = estimateInitPose(s.det, kK, s.scene);
        ASSERT_TRUE(r.has_value()) << face << " tilt " << tilt << " run " << i;
        const Eigen::Matrix3f R = r->pose.block<3, 3>(0, 0);
        const double dr = rotErr(r->pose, s.T, defaultFaces().at(face));
        const double dt = (r->pose.block<3, 1>(0, 3) - s.T.block<3, 1>(0, 3)).norm();
        worst_r = std::max(worst_r, dr);
        worst_t = std::max(worst_t, dt);
        EXPECT_NEAR(R.determinant(), 1.0, 1e-4);
        EXPECT_LT((R.transpose() * R - Eigen::Matrix3f::Identity()).norm(), 1e-4);
      }
      std::cout << "[InitPose] " << face << " tilt " << tilt << ": worst rot " << worst_r << " deg, worst t "
                << worst_t * 1000 << " mm" << std::endl;
      EXPECT_LE(worst_r, 5.0) << face << " tilt " << tilt;
      EXPECT_LE(worst_t, 0.005) << face << " tilt " << tilt;
    }
  }
}

TEST(InitPose, Rejections) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  std::mt19937 rng(3);
  auto s = makeScene("front", 10, rng);
  EXPECT_TRUE(estimateInitPose(s.det, kK, s.scene).has_value());

  auto big = s.det;  // corners blown up x1.5 around the centre
  cv::Point2f c(0, 0);
  for (auto & p : big.corners) c += p * 0.25f;
  for (auto & p : big.corners) p = c + (p - c) * 1.5f;
  EXPECT_FALSE(estimateInitPose(big, kK, s.scene).has_value());

  EXPECT_FALSE(estimateInitPose(s.det, kK, Cloud()).has_value());
  auto far = s.det;  // quad far from every scene point
  for (auto & p : far.corners) p.x += 300;
  EXPECT_FALSE(estimateInitPose(far, kK, s.scene).has_value());

  auto bad = s.det;
  bad.face = "nope";
  EXPECT_THROW(estimateInitPose(bad, kK, s.scene), std::invalid_argument);
  InitPoseConfig cfg;
  cfg.quad_shrink = 0;
  EXPECT_THROW(estimateInitPose(s.det, kK, s.scene, cfg), std::invalid_argument);
  cfg = InitPoseConfig();
  cfg.faces.clear();
  EXPECT_THROW(cfg.check(), std::invalid_argument);
  cfg = InitPoseConfig();
  cfg.faces["front"].right = cfg.faces["front"].normal;
  EXPECT_THROW(cfg.check(), std::invalid_argument);
  EXPECT_NO_THROW(InitPoseConfig().check());
}

TEST(InitPose, Timing) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  std::mt19937 rng(5);
  const auto s = makeScene("front", 20, rng);
  estimateInitPose(s.det, kK, s.scene);  // warm-up
  const auto t0 = std::chrono::steady_clock::now();
  estimateInitPose(s.det, kK, s.scene);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::cout << "[InitPose] estimateInitPose: " << ms << " ms" << std::endl;
#ifdef NDEBUG
  EXPECT_LT(ms, 50.0);
#endif
}

TEST(InitPose, Sample000) {
  const std::filesystem::path dir = AR4_SAMPLE_DIR;
  if (!haveModel() || !std::filesystem::exists(dir / "info.json")) GTEST_SKIP() << "Missing model or sample";
  const auto sample = loadSample(dir);
  // "Vinamilk 180" quad from test_scene_crop (long edge TL->TR, same as the models/milk template).
  const std::array<cv::Point2f, 4> quad = {
    cv::Point2f(368, 222), cv::Point2f(468, 212), cv::Point2f(467, 262), cv::Point2f(365, 253)};
  Detection det;
  det.face = "front";
  det.corners = quad;  // landscape template: long edge TL->TR
  det.center = (quad[0] + quad[2]) * 0.5f;
  // The hand-measured quad is ~12 % loose (3D size 53 x 133 mm vs 45 x 120): tighten it like a SIFT quad would be.
  for (auto & p : det.corners) p = det.center + (p - det.center) * 0.88f;
  const auto scene = cropScene(quad, sample.depth, sample.K, sample.K, sample.depth_scale, sample.z_range);
  const auto r = estimateInitPose(det, sample.K, scene);
  ASSERT_TRUE(r.has_value());

  Cloud moved;
  pcl::transformPointCloudWithNormals(model(), moved, r->pose);
  pcl::KdTreeFLANN<pcl::PointNormal> tree;
  tree.setInputCloud(moved.makeShared());
  size_t near = 0;
  std::vector<int> idx(1);
  std::vector<float> d2(1);
  for (const auto & p : scene) {
    if (tree.nearestKSearch(p, 1, idx, d2) > 0 && d2[0] <= 0.005f * 0.005f) ++near;
  }
  const double frac = static_cast<double>(near) / static_cast<double>(scene.size());
  std::cout << "[InitPose] sample_000: scene-in-5mm " << frac * 100 << " %, inliers " << r->plane_inliers
            << ", size_err " << r->size_err_m * 1000 << " mm, pnp diff " << r->pnp_rot_diff_deg << " deg" << std::endl;
  EXPECT_GE(frac, 0.60);
}

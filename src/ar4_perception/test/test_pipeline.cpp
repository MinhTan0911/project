#include "ar4_core/model_prep.hpp"
#include "ar4_core/pipeline.hpp"
#include "synthetic_bin.hpp"

#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>
#include <filesystem>

#ifndef AR4_MODEL_PLY
#define AR4_MODEL_PLY ""
#endif
#ifndef AR4_TEMPLATE_DIR
#define AR4_TEMPLATE_DIR ""
#endif

using namespace ar4_perception;
using namespace synth;

namespace {
const float kHalf[3] = {0.0225f, 0.015f, 0.06f};

// Rotation error to GT, min over the box symmetries (180 deg about each axis), degrees.
double rotErrDeg(const Eigen::Matrix4f & gt, const Eigen::Matrix4f & est) {
  double best = 1e9;
  for (int a = -1; a < 3; ++a) {
    Eigen::Matrix3f S = Eigen::Matrix3f::Identity();
    if (a >= 0) {
      S = -Eigen::Matrix3f::Identity();
      S(a, a) = 1.f;
    }
    const Eigen::Matrix3f d = (gt.topLeftCorner(3, 3) * S).transpose() * est.topLeftCorner(3, 3);
    best = std::min(best, std::acos(std::clamp((d.trace() - 1.f) / 2.f, -1.f, 1.f)) * 180 / M_PI);
  }
  return best;
}

// Centre and outward normal of the face looking most towards the camera.
void gtFace(const Eigen::Matrix4f & T, Eigen::Vector3f & c, Eigen::Vector3f & n) {
  float best = 1e9f;
  for (int a = 0; a < 3; ++a) {
    for (float s : {-1.f, 1.f}) {
      const Eigen::Vector3f d = s * T.block<3, 1>(0, a);
      if (d.z() < best) { best = d.z(); n = d; c = T.block<3, 1>(0, 3) + kHalf[a] * d; }
    }
  }
}
}  // namespace

// scale = colour size / depth size (1 or 2): colour is the rendered frame resized, K_color scaled to match.
// as_poly: the ROI also given as an outline (roi_poly) must change nothing; a corner sliver must drop everything.
void checkThreeBoxes(int scale, bool as_poly = false) {
  const std::filesystem::path tdir = AR4_TEMPLATE_DIR;
  if (!std::filesystem::exists(AR4_MODEL_PLY) || !std::filesystem::exists(tdir / "front.png")) GTEST_SKIP() << "Missing model/templates";
  auto top = boxPose(-0.08f, -0.05f, dirOf(90, 0));
  top(2, 3) -= 0.030f;  // lies on the box below it
  const std::vector<Eigen::Matrix4f> gt = {boxPose(-0.08f, -0.05f, dirOf(90, 0)), boxPose(0.07f, 0.0f, dirOf(60, 0)), top};
  const auto bin = makeBin(gt, 1);

  const auto templates = loadTemplates(tdir);
  std::map<std::string, cv::Mat> tex(templates.begin(), templates.end());
  auto frame = renderScene(gt, tex, 1);
  cv::Matx33d Kc = kK;
  if (scale != 1) {
    cv::resize(frame.color, frame.color, cv::Size(), scale, scale, cv::INTER_LINEAR);
    Kc = cv::Matx33d(kK(0, 0) * scale, 0, kK(0, 2) * scale + 0.5 * (scale - 1), 0, kK(1, 1) * scale,
                     kK(1, 2) * scale + 0.5 * (scale - 1), 0, 0, 1);
  }

  SiftConfig sc;
  sc.roi = cv::Rect(bin.roi.x * scale, bin.roi.y * scale, bin.roi.width * scale, bin.roi.height * scale);
  sc.max_objects = 8;
  sc.upscale = 2.0;
  if (as_poly) sc.roi_poly = {sc.roi.tl(), {sc.roi.x + sc.roi.width, sc.roi.y}, sc.roi.br(), {sc.roi.x, sc.roi.y + sc.roi.height}};
  const SiftDetector sift(templates, sc);
  const auto model = prepareModel(AR4_MODEL_PLY);
  const auto r = runPipeline(frame.color, frame.depth, Kc, kK, 0.001, {0.3, 1.0}, model, sift);

  double total = 0;
  for (const auto & [n, ms] : r.timings_ms) { if (n == "total") total = ms; std::cout << n << " " << ms << " ms  "; }
  std::cout << "\n" << r.detections.size() << " SIFT detections, " << r.poses.size() << " poses\n";
#ifdef NDEBUG
  EXPECT_LT(total, 1000.0);
#endif
  ASSERT_FALSE(r.picks.empty());
  const auto & pick = r.picks[0];
  ASSERT_TRUE(pick.reject.empty()) << pick.reject;
  const auto & est = r.poses[pick.candidate];
  EXPECT_LE(rotErrDeg(gt[2], est.pose), 5.0);
  EXPECT_LE((est.pose.block<3, 1>(0, 3) - gt[2].block<3, 1>(0, 3)).norm(), 0.005);
  Eigen::Vector3f c, n;
  gtFace(gt[2], c, n);
  EXPECT_LE((pick.point - c).norm(), 0.005);
  EXPECT_LE(std::acos(std::min(1.f, pick.normal.dot(n))) * 180 / M_PI, 5.0);
  // floor found; the stacked box (flat, 30 mm on a 30 mm box) tops out 60 mm above it; first line = the pick
  ASSERT_GT(r.floor.head<3>().norm(), 0.5f);
  EXPECT_NEAR((pick.top + r.floor[3]) * 1000, 60.0, 4.0);
  const auto lines = describePicks(r);
  ASSERT_FALSE(lines.empty());
  EXPECT_EQ(lines[0].rfind("#1 PICK ", 0), 0u) << lines[0];
  // the covered box is not pickable
  for (const auto & p : r.picks) {
    if (p.reject.empty()) {
      Eigen::Vector3f c2, n2;
      gtFace(r.poses[p.candidate].pose, c2, n2);
      EXPECT_GT((c2 - gt[0].block<3, 1>(0, 3)).norm(), 0.03) << "picked the covered box";
    }
  }
  if (as_poly) {
    sc.roi_poly = {sc.roi.tl(), sc.roi.tl() + cv::Point(10, 0), sc.roi.tl() + cv::Point(0, 10)};
    const SiftDetector corner(templates, sc);
    const auto r2 = runPipeline(frame.color, frame.depth, Kc, kK, 0.001, {0.3, 1.0}, model, corner);
    EXPECT_TRUE(r2.detections.empty());
    EXPECT_TRUE(r2.poses.empty());
  }
}

TEST(Pipeline, ThreeBoxesOneStacked) { checkThreeBoxes(1); }

// Colour twice the size of depth (real camera: 1280x720 vs 640x480): the ROI must be mapped to depth pixels.
TEST(Pipeline, ColorLargerThanDepth) { checkThreeBoxes(2); }

// Bin outline polygon: same result as the rectangle (mapped to depth px at 2x colour), nothing outside it.
TEST(Pipeline, RoiPolygon) { checkThreeBoxes(2, true); }

// Texture orientation check of renderScene: a lone box must be found by SIFT and match GT through the init pose + ICP.
TEST(Pipeline, SiftBranchOnRenderedBox) {
  const std::filesystem::path tdir = AR4_TEMPLATE_DIR;
  if (!std::filesystem::exists(AR4_MODEL_PLY) || !std::filesystem::exists(tdir / "front.png")) GTEST_SKIP() << "Missing model/templates";
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0.0f, 0.0f, dirOf(90, 0))};
  const auto templates = loadTemplates(tdir);
  const auto frame = renderScene(gt, std::map<std::string, cv::Mat>(templates.begin(), templates.end()), 1);
  SiftConfig sc;
  sc.roi = makeBin(gt, 1).roi;
  sc.upscale = 2.0;  // as config/sift_detection.yaml
  const auto r = runPipeline(frame.color, frame.depth, kK, kK, 0.001, {0.3, 1.0}, prepareModel(AR4_MODEL_PLY), SiftDetector(templates, sc));
  std::cout << r.detections.size() << " detections";
  for (const auto & d : r.detections) std::cout << " " << d.face << "(" << d.inliers << ")";
  std::cout << "\n";
  ASSERT_FALSE(r.detections.empty());
  ASSERT_FALSE(r.poses.empty());
  EXPECT_EQ(r.poses[0].source, "sift");
  EXPECT_LE(rotErrDeg(gt[0], r.poses[0].pose), 5.0);
  EXPECT_LE((r.poses[0].pose.block<3, 1>(0, 3) - gt[0].block<3, 1>(0, 3)).norm(), 0.005);
}

// The detected box's own face passes; a pose half on it and half on a neighbour does not; a touching neighbour and
// a box stacked on it pass.
TEST(Pipeline, StraddlesQuad) {
  const Eigen::Vector3f dims(0.045f, 0.030f, 0.120f);
  const Eigen::Matrix4f gt = boxPose(0, 0, dirOf(90, 0));
  const TopFace f = topFace(gt, dims);
  const int a1 = (f.axis + 1) % 3, a2 = (f.axis + 2) % 3;
  const Eigen::Vector3f e1 = 0.5f * dims[a1] * gt.block<3, 1>(0, a1), e2 = 0.5f * dims[a2] * gt.block<3, 1>(0, a2);
  const Eigen::Vector3f cs[4] = {f.centre - e1 - e2, f.centre + e1 - e2, f.centre + e1 + e2, f.centre - e1 + e2};
  std::array<cv::Point2f, 4> quad;
  for (int k = 0; k < 4; ++k) {
    quad[k] = cv::Point2f(static_cast<float>(kK(0, 0) * cs[k].x() / cs[k].z() + kK(0, 2)),
                          static_cast<float>(kK(1, 1) * cs[k].y() / cs[k].z() + kK(1, 2)));
  }
  auto moved = [&](float across, float up) {  // across the 45 mm side, up towards the camera
    Eigen::Matrix4f T = gt;
    T.block<3, 1>(0, 3) += across * gt.block<3, 1>(0, 0) + up * f.normal;
    return T;
  };
  const float z = f.centre.z();
  EXPECT_FALSE(straddlesQuad(gt, dims, quad, z, kK));
  EXPECT_FALSE(straddlesQuad(moved(0.003f, 0), dims, quad, z, kK));      // pose error
  EXPECT_TRUE(straddlesQuad(moved(0.025f, 0), dims, quad, z, kK));       // 20 of 45 mm on the box: IoU 0.29
  EXPECT_FALSE(straddlesQuad(moved(0.040f, 0), dims, quad, z, kK));      // touching neighbour, 5 mm overlap
  EXPECT_FALSE(straddlesQuad(moved(0.025f, 0.030f), dims, quad, z, kK)); // stacked on the detected box
}

// A box lying across the end of the pose's face covers part of it; its own quad and touching neighbours do not count.
TEST(Pipeline, ReachesUnder) {
  const Eigen::Vector3f dims(0.045f, 0.030f, 0.120f);
  const Eigen::Matrix4f gt = boxPose(0, 0, dirOf(90, 0));
  auto quadOf = [&](const Eigen::Matrix4f & T) {
    const TopFace f = topFace(T, dims);
    const int a1 = (f.axis + 1) % 3, a2 = (f.axis + 2) % 3;
    const Eigen::Vector3f e1 = 0.5f * dims[a1] * T.block<3, 1>(0, a1), e2 = 0.5f * dims[a2] * T.block<3, 1>(0, a2);
    const Eigen::Vector3f cs[4] = {f.centre - e1 - e2, f.centre + e1 - e2, f.centre + e1 + e2, f.centre - e1 + e2};
    std::array<cv::Point2f, 4> q;
    for (int k = 0; k < 4; ++k) {
      q[k] = cv::Point2f(static_cast<float>(kK(0, 0) * cs[k].x() / cs[k].z() + kK(0, 2)),
                         static_cast<float>(kK(1, 1) * cs[k].y() / cs[k].z() + kK(1, 2)));
    }
    return q;
  };
  auto across = [&](float y) {  // box with its long axis across gt, 30 mm higher (lying on it), centre at y
    Eigen::Matrix4f T = boxPose(0, y, dirOf(0, 0));
    T(2, 3) -= 0.030f;
    return T;
  };
  auto beside = [&](float x) { return boxPose(x, 0, dirOf(90, 0)); };
  EXPECT_FALSE(reachesUnder(gt, dims, quadOf(gt), kK));               // its own quad
  EXPECT_TRUE(reachesUnder(gt, dims, quadOf(across(-0.06f)), kK));    // over 22 of 120 mm: 19 %
  EXPECT_TRUE(reachesUnder(gt, dims, quadOf(across(-0.045f)), kK));   // over 37 mm, like the live stack
  EXPECT_FALSE(reachesUnder(gt, dims, quadOf(across(-0.085f)), kK));  // touching its end
  EXPECT_FALSE(reachesUnder(gt, dims, quadOf(beside(0.040f)), kK));   // touching neighbour, 5 of 45 mm overlap
}

// Live 2026-11-23: a carton stacked across another returned no depth, so the box under it looked free. Box B lies
// across the end of box A with its depth erased: A must not be picked, the free box C must.
TEST(Pipeline, NoDepthBoxOnTopBlocksPick) {
  const std::filesystem::path tdir = AR4_TEMPLATE_DIR;
  if (!std::filesystem::exists(AR4_MODEL_PLY) || !std::filesystem::exists(tdir / "front.png")) GTEST_SKIP() << "Missing model/templates";
  auto b = boxPose(-0.08f, -0.095f, dirOf(0, 0));
  b(2, 3) -= 0.030f;  // lies on A
  const std::vector<Eigen::Matrix4f> gt = {boxPose(-0.08f, -0.05f, dirOf(90, 0)), boxPose(0.07f, 0.0f, dirOf(60, 0)), b};
  const auto templates = loadTemplates(tdir);
  auto frame = renderScene(gt, std::map<std::string, cv::Mat>(templates.begin(), templates.end()), 1);
  int erased = 0;
  for (int v = 0; v < frame.depth.rows; ++v) {
    for (int u = 0; u < frame.depth.cols; ++u) {
      const float zb = rayBox(b, static_cast<float>((u - kK(0, 2)) / kK(0, 0)), static_cast<float>((v - kK(1, 2)) / kK(1, 1)));
      auto & z = frame.depth.at<uint16_t>(v, u);
      if (std::isfinite(zb) && std::abs(zb * 1000.f - z) < 6.f) { z = 0; ++erased; }
    }
  }
  ASSERT_GT(erased, 1000);
  SiftConfig sc;
  sc.roi = makeBin(gt, 1).roi;
  sc.max_objects = 8;
  sc.upscale = 2.0;
  const auto r = runPipeline(frame.color, frame.depth, kK, kK, 0.001, {0.3, 1.0}, prepareModel(AR4_MODEL_PLY), SiftDetector(templates, sc));
  auto near = [&](const PickResult & p, const Eigen::Matrix4f & T) {
    return (r.poses[p.candidate].pose.block<3, 1>(0, 3) - T.block<3, 1>(0, 3)).head<2>().norm() < 0.03f;
  };
  int a_occluded = 0;
  for (const auto & p : r.picks) {
    if (near(p, gt[0])) {
      EXPECT_FALSE(p.reject.empty()) << "picked the box under the no-depth box";
      a_occluded += p.reject == "occluded";
    }
  }
  EXPECT_GT(a_occluded, 0) << "A got no pose: the test does not exercise the no-depth occluder";
  ASSERT_FALSE(r.picks.empty());
  EXPECT_TRUE(r.picks[0].reject.empty());
  EXPECT_TRUE(near(r.picks[0], gt[1]));
}

// Bin crop: box in a rotated + shifted frame (as world <- camera); points just inside kept, just outside dropped.
// Largest plane rejected against the expected floor (TF 5 cm off): picks fall back to the expected floor, normalised.
TEST(Pipeline, ExpectedFloorFallback) {
  const std::filesystem::path tdir = AR4_TEMPLATE_DIR;
  if (!std::filesystem::exists(AR4_MODEL_PLY) || !std::filesystem::exists(tdir / "front.png")) GTEST_SKIP() << "Missing model/templates";
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0.0f, 0.0f, dirOf(90, 0))};
  const auto templates = loadTemplates(tdir);
  const auto frame = renderScene(gt, std::map<std::string, cv::Mat>(templates.begin(), templates.end()), 1);
  SiftConfig sc;
  sc.roi = makeBin(gt, 1).roi;
  sc.upscale = 2.0;
  PipelineConfig cfg;
  const Eigen::Vector4f off(0, 0, -2, 2 * (static_cast<float>(kFloorZ) - 0.05f));  // camera -z up, 5 cm above the floor
  cfg.depth.expected_floor = off;
  const auto r = runPipeline(frame.color, frame.depth, kK, kK, 0.001, {0.3, 1.0}, prepareModel(AR4_MODEL_PLY),
                             SiftDetector(templates, sc), cfg);
  EXPECT_TRUE(r.floor.isApprox(off / 2, 1e-5f)) << r.floor.transpose();
}

TEST(Pipeline, CropBox) {
  const Eigen::Affine3f T = Eigen::Translation3f(0.1f, -0.3f, 0.8f) * Eigen::AngleAxisf(2.5f, Eigen::Vector3f(1, 0.2f, 0).normalized());
  const Eigen::Vector3f lo(-0.15f, -0.15f, 0.f), hi(0.15f, 0.15f, 0.5f);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  auto add = [&](float x, float y, float z) {  // given in the box frame, stored in the camera frame
    const Eigen::Vector3f p = T.inverse() * Eigen::Vector3f(x, y, z);
    cloud.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  };
  add(0.f, 0.f, 0.01f);      // inside
  add(0.149f, -0.149f, 0.3f);  // inside, near a corner
  add(0.151f, 0.f, 0.05f);   // past +x
  add(0.f, -0.151f, 0.05f);  // past -y
  add(0.f, 0.f, -0.001f);    // below the floor
  add(0.f, 0.f, 0.501f);     // above the top
  const auto kept = cropBox(cloud, T, lo, hi);
  ASSERT_EQ(kept.size(), 2u);
  EXPECT_NEAR((T * kept[0].getVector3fMap()).z(), 0.01f, 1e-5f);
  EXPECT_NEAR((T * kept[1].getVector3fMap()).x(), 0.149f, 1e-5f);

  // floor plane z = 0.003 of the box frame, in camera coordinates: height of a camera point above it
  const Eigen::Vector4f fl = floorInCamera(T, 0.003f);
  const Eigen::Vector3f p = T.inverse() * Eigen::Vector3f(0.02f, -0.05f, 0.053f);
  EXPECT_NEAR(fl.head<3>().dot(p) + fl[3], 0.05f, 1e-5f);
  EXPECT_NEAR(fl.head<3>().norm(), 1.f, 1e-5f);

  PipelineConfig cfg;
  cfg.crop_from_cam = T;
  cfg.crop_lo = lo;
  cfg.crop_hi = Eigen::Vector3f(0.15f, -0.2f, 0.5f);  // y max < y min
  EXPECT_THROW(cfg.check(), std::invalid_argument);
}

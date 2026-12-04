#include "ar4_core/sift_detector.hpp"
#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#endif
#include <algorithm>
#include <cmath>
#include <filesystem>

using ar4_perception::SiftConfig;
using ar4_perception::SiftDetector;

namespace {
const std::string kDir = AR4_TEMPLATE_DIR;
const std::vector<std::string> kFaces{"front", "long_a", "long_b", "end_a", "end_b"};

bool has_templates() {
  return std::filesystem::exists(kDir + "/front.png");
}

std::vector<std::pair<std::string, cv::Mat>> templates() {
  std::vector<std::pair<std::string, cv::Mat>> t;
  for (const auto & f : kFaces) t.emplace_back(f, cv::imread(kDir + "/" + f + ".png"));
  return t;
}

// Smooth light-gray floor like the white Forex bin bottom.
cv::Mat floor_image() {
  cv::Mat noise(720, 1280, CV_8UC3), img;
  cv::randn(noise, cv::Scalar::all(200), cv::Scalar::all(6));
  cv::GaussianBlur(noise, img, {0, 0}, 2);
  return img;
}

// Paste a template rotated by deg and scaled; returns the affine map template -> scene.
cv::Mat paste(cv::Mat & scene, const std::string & face, double deg, double scale, cv::Point2f at) {
  const cv::Mat t = cv::imread(kDir + "/" + face + ".png");
  cv::Mat M = cv::getRotationMatrix2D({t.cols / 2.f, t.rows / 2.f}, deg, scale);
  M.at<double>(0, 2) += at.x - t.cols / 2.0; M.at<double>(1, 2) += at.y - t.rows / 2.0;
  cv::Mat warped, mask;
  cv::warpAffine(t, warped, M, scene.size());
  cv::warpAffine(cv::Mat(t.size(), CV_8U, cv::Scalar(255)), mask, M, scene.size(), cv::INTER_NEAREST);
  warped.copyTo(scene, mask);
  return M;
}
}  // namespace

TEST(SiftDetector, FindsRotatedScaledFrontWithPoseInFrame) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  for (const double up : {1.0, 2.0}) for (const bool subtract : {false, true}) {
    const cv::Mat bg = floor_image();
    cv::Mat scene = bg.clone();
    const cv::Mat M = paste(scene, "front", 30, 0.6, {600, 380});
    SiftConfig c; c.roi = {300, 150, 700, 500}; c.upscale = up;
    SiftDetector det(templates(), c);
    if (subtract) det.set_background(bg);
    const auto r = det.detect(scene);
    ASSERT_FALSE(r.detections.empty()) << "subtract=" << subtract << " upscale=" << up;
    EXPECT_EQ(r.detections[0].face, "front");
    EXPECT_LT(cv::norm(r.detections[0].center - cv::Point2f(600, 380)), 3.0);
    const double expected = std::atan2(M.at<double>(1, 0), M.at<double>(0, 0));
    EXPECT_LT(std::abs(r.detections[0].angle_rad - expected), 2.0 * CV_PI / 180);
    EXPECT_GE(r.detections[0].inliers, c.min_inliers);
    EXPECT_EQ(static_cast<int>(r.detections[0].inlier_pts.size()), r.detections[0].inliers);
    EXPECT_EQ(static_cast<int>(r.keypoints.size()), r.scene_keypoints);
    if (subtract) {
      // Foreground mask covers the pasted box (+ dilation) but not the floor.
      const double box = cv::imread(kDir + "/front.png").size().area() * 0.6 * 0.6;
      const double fg = cv::countNonZero(r.mask);
      EXPECT_GT(fg, 0.9 * box); EXPECT_LT(fg, 1.5 * box);
    }
  }
}

TEST(SiftDetector, PicksTheRightFace) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  cv::Mat scene = floor_image();
  paste(scene, "end_a", -50, 0.8, {640, 360});
  const auto r = SiftDetector(templates(), SiftConfig()).detect(scene);
  ASSERT_FALSE(r.detections.empty());
  EXPECT_EQ(r.detections[0].face, "end_a");
}

TEST(SiftDetector, FaceMinInliersOverridesOnlyThatFace) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  cv::Mat scene = floor_image();
  paste(scene, "end_a", 20, 0.8, {400, 360});
  paste(scene, "front", -10, 0.5, {900, 360});
  SiftConfig c; c.min_inliers = 1000; c.max_objects = 2;
  EXPECT_TRUE(SiftDetector(templates(), c).detect(scene).detections.empty());
  c.face_min_inliers["end_a"] = 10;
  const auto r = SiftDetector(templates(), c).detect(scene);
  ASSERT_EQ(r.detections.size(), 1u);  // front still needs 1000
  EXPECT_EQ(r.detections[0].face, "end_a");
}

TEST(SiftDetector, StretchedEndKeepsItsOwnSize) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  // Scene end_a stretched like the template, so the stretched descriptors match (a real, unstretched end
  // matches worse: 48 -> 25 ratio matches, measured 2026-11-01).
  cv::Mat scene = floor_image(), big;
  const cv::Mat end_a = cv::imread(kDir + "/end_a.png"), front = cv::imread(kDir + "/front.png");
  cv::resize(end_a, big, front.size(), 0, 0, cv::INTER_CUBIC);
  big.copyTo(scene(cv::Rect({640 - big.cols / 2, 360 - big.rows / 2}, big.size())));
  SiftConfig c; c.stretch_to_front = {"end_a"};
  const auto r = SiftDetector(templates(), c).detect(scene);
  ASSERT_FALSE(r.detections.empty());
  EXPECT_EQ(r.detections[0].face, "end_a");
  EXPECT_LT(cv::norm(r.detections[0].center - cv::Point2f(640, 360)), 3.0);
  // Keypoints mapped back to end_a pixels: the homography still outlines the pasted (front-sized) face.
  EXPECT_NEAR(r.detections[0].width_px, front.cols, 6);
  EXPECT_NEAR(r.detections[0].height_px, front.rows, 6);

  auto no_front = templates();
  no_front.erase(no_front.begin());  // kFaces[0] = front
  EXPECT_THROW(SiftDetector(no_front, c), std::invalid_argument);
}

TEST(SiftDetector, EmptyBinGivesNoDetection) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  const cv::Mat bg = floor_image();
  SiftDetector det(templates(), SiftConfig());
  EXPECT_TRUE(det.detect(bg).detections.empty());
  det.set_background(bg);
  const auto r = det.detect(bg);
  EXPECT_TRUE(r.detections.empty());
  EXPECT_EQ(cv::countNonZero(r.mask), 0);
}

TEST(SiftDetector, ShadowIsRemovedButBoxIsKept) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  const cv::Mat bg = floor_image();
  cv::Mat scene = bg.clone();
  const cv::Rect shade(700, 200, 200, 200);
  scene(shade) *= 0.6;  // gray shadow: darker, same color
  paste(scene, "front", 15, 0.6, {400, 360});
  SiftConfig c; c.bg_dilate_px = 0;
  SiftDetector det(templates(), c);
  det.set_background(bg);
  const auto r = det.detect(scene);
  EXPECT_EQ(cv::countNonZero(r.mask(shade)), 0);
  ASSERT_FALSE(r.detections.empty());
  EXPECT_EQ(r.detections[0].face, "front");

  c.shadow_max_ratio = 0;  // disabled -> the shadow is foreground again
  SiftDetector raw(templates(), c);
  raw.set_background(bg);
  EXPECT_GT(cv::countNonZero(raw.detect(scene).mask(shade)), shade.area() / 2);
}

TEST(SiftDetector, FindsTwoBoxesAtOnce) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  cv::Mat scene = floor_image();
  paste(scene, "front", 10, 0.5, {350, 250});
  paste(scene, "long_a", -20, 0.5, {850, 500});
  SiftConfig c;
  SiftDetector one(templates(), c);
  EXPECT_EQ(one.detect(scene).detections.size(), 1u);  // default max_objects = 1
  c.max_objects = 3;
  const auto r = SiftDetector(templates(), c).detect(scene);
  ASSERT_EQ(r.detections.size(), 2u);  // third round finds nothing: no duplicate of the same box
  std::vector<std::string> faces{r.detections[0].face, r.detections[1].face};
  std::sort(faces.begin(), faces.end());
  EXPECT_EQ(faces, (std::vector<std::string>{"front", "long_a"}));
  for (const auto & d : r.detections) {
    const cv::Point2f want = d.face == "front" ? cv::Point2f(350, 250) : cv::Point2f(850, 500);
    EXPECT_LT(cv::norm(d.center - want), 3.0) << d.face;
  }
}

TEST(SiftDetector, RoiIsClampedAndExcludesOutsideObjects) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  cv::Mat scene = floor_image();
  paste(scene, "front", 0, 0.6, {200, 200});
  SiftConfig c; c.roi = {900, 400, 1000, 1000};  // runs past the frame edge, box is outside
  SiftDetector det(templates(), c);
  EXPECT_EQ(det.roi_for(scene.size()), cv::Rect(900, 400, 380, 320));
  EXPECT_TRUE(det.detect(scene).detections.empty());
  c.roi = {2000, 2000, 10, 10};  // fully outside -> empty ROI, no crash
  EXPECT_TRUE(SiftDetector(templates(), c).detect(scene).detections.empty());
}

TEST(SiftDetector, RejectsBackgroundOfWrongSize) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  SiftDetector det(templates(), SiftConfig());
  det.set_background(cv::Mat(480, 640, CV_8UC3, cv::Scalar::all(200)));
  EXPECT_THROW(det.detect(floor_image()), std::invalid_argument);
}

// Live 2026-12-04: 3 identical boxes front up -> 0-1 detections. Matching template -> scene, each template feature had
// a near-equal match on every copy, so the ratio test threw nearly all of them away.
TEST(SiftDetector, FindsIdenticalBoxes) {
  if (!has_templates()) GTEST_SKIP() << "Missing template: " << kDir << "/front.png";
  cv::Mat scene = floor_image();
  const std::vector<cv::Point2f> at{{300, 250}, {700, 250}, {500, 520}};
  for (const auto & p : at) paste(scene, "front", 15, 0.4, p);
  SiftConfig c;
  c.max_objects = 5;
  const auto r = SiftDetector(templates(), c).detect(scene);
  ASSERT_EQ(r.detections.size(), at.size());
  for (const auto & p : at) {
    bool hit = false;
    for (const auto & d : r.detections) hit |= d.face == "front" && cv::norm(d.center - p) < 3.0;
    EXPECT_TRUE(hit) << "box at " << p;
  }
}

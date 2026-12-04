#include "ar4_core/scene_crop.hpp"
#include "ar4_core/sample_io.hpp"

#include <gtest/gtest.h>
#include <pcl/common/common.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <vector>

#ifndef AR4_SAMPLE_DIR
#define AR4_SAMPLE_DIR ""
#endif

TEST(SceneCrop, Sample000) {
  const std::filesystem::path sample_dir = AR4_SAMPLE_DIR;
  if (!std::filesystem::exists(sample_dir / "info.json") ||
      !std::filesystem::exists(sample_dir / "depth.png") ||
      !std::filesystem::exists(sample_dir / "color.png")) {
    GTEST_SKIP() << "Sample000 directory not found: " << sample_dir;
  }

  const auto sample = ar4_perception::loadSample(sample_dir);

  // 4 corners of "Vinamilk 180" middle-right box measured by hand on sample_000/color.png (640x480)
  // Measured on: 2026-11-18
  // Order: TL, TR, BR, BL
  const std::array<cv::Point2f, 4> corners = {
    cv::Point2f(368.0f, 222.0f),  // TL
    cv::Point2f(468.0f, 212.0f),  // TR
    cv::Point2f(467.0f, 262.0f),  // BR
    cv::Point2f(365.0f, 253.0f)   // BL
  };

  // Warm up one-time static / OpenMP thread pool initialization
  (void)ar4_perception::cropScene(
      corners, sample.depth, sample.K, sample.K, sample.depth_scale, sample.z_range);

  const auto t0 = std::chrono::steady_clock::now();
  const auto cloud = ar4_perception::cropScene(
      corners, sample.depth, sample.K, sample.K, sample.depth_scale, sample.z_range);
  const auto t1 = std::chrono::steady_clock::now();

  const double elapsed_ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();
  std::cout << "[SceneCrop.Sample000] Points: " << cloud.points.size()
            << ", Execution time: " << elapsed_ms << " ms" << std::endl;

#ifdef NDEBUG
  EXPECT_LT(elapsed_ms, 50.0);
#endif

  // Criteria: >= 300 points
  EXPECT_GE(cloud.points.size(), 300u);

  // Extents: x/y <= 0.14 m, z <= 0.04 m
  pcl::PointNormal min_pt, max_pt;
  pcl::getMinMax3D(cloud, min_pt, max_pt);
  const double dx = max_pt.x - min_pt.x;
  const double dy = max_pt.y - min_pt.y;
  const double dz = max_pt.z - min_pt.z;

  std::cout << "[SceneCrop.Sample000] Extent dx=" << dx
            << " m, dy=" << dy << " m, dz=" << dz << " m" << std::endl;

  EXPECT_LE(dx, 0.14);
  EXPECT_LE(dy, 0.14);
  EXPECT_LE(dz, 0.04);

  // Normals: 0 NaN, >= 95% facing camera
  size_t toward_camera_count = 0;
  for (const auto & pt : cloud.points) {
    EXPECT_TRUE(std::isfinite(pt.normal_x));
    EXPECT_TRUE(std::isfinite(pt.normal_y));
    EXPECT_TRUE(std::isfinite(pt.normal_z));

    const double dot = pt.normal_x * (-pt.x) + pt.normal_y * (-pt.y) + pt.normal_z * (-pt.z);
    if (dot > 0.0) {
      ++toward_camera_count;
    }
  }

  const double ratio = static_cast<double>(toward_camera_count) / static_cast<double>(cloud.points.size());
  std::cout << "[SceneCrop.Sample000] Toward camera ratio: " << (ratio * 100.0) << "%" << std::endl;
  EXPECT_GE(ratio, 0.95);
}

TEST(SceneCrop, MapQuadIdentity) {
  const cv::Matx33d K(570.342, 0.0, 319.5,
                      0.0, 570.342, 239.5,
                      0.0, 0.0, 1.0);

  const std::array<cv::Point2f, 4> quad_in = {
    cv::Point2f(100.0f, 150.0f),
    cv::Point2f(250.0f, 140.0f),
    cv::Point2f(260.0f, 220.0f),
    cv::Point2f(110.0f, 230.0f)
  };

  const auto quad_out = ar4_perception::mapQuad(quad_in, K, K);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(quad_out[i].x, quad_in[i].x);
    EXPECT_FLOAT_EQ(quad_out[i].y, quad_in[i].y);
  }
}

TEST(SceneCrop, MapQuad1280) {
  // Giả định: K_color cho 1280x720 tạo từ K_depth 640x480:
  // fx_c = fy_c = 2 * fx_d, cx_c = 2 * cx_d, cy_c = (720 - 1) / 2
  const cv::Matx33d K_depth(570.342, 0.0, 319.5,
                            0.0, 570.342, 239.5,
                            0.0, 0.0, 1.0);

  const cv::Matx33d K_color(2.0 * K_depth(0, 0), 0.0, 2.0 * K_depth(0, 2),
                            0.0, 2.0 * K_depth(1, 1), (720.0 - 1.0) / 2.0,
                            0.0, 0.0, 1.0);

  // Tạo 20 điểm 3D (z trong khoảng 0.5 - 1.0 m) nằm trong cả hai FOV
  std::vector<cv::Point3d> pts_3d;
  for (int i = 0; i < 20; ++i) {
    const double z = 0.5 + 0.025 * i;
    const double x = -0.15 + 0.015 * (i % 5);
    const double y = -0.10 + 0.010 * (i / 5);
    pts_3d.emplace_back(x, y, z);
  }

  // Chia thành các nhóm 4 điểm và kiểm tra sai số mapQuad < 1 px
  for (size_t g = 0; g + 4 <= pts_3d.size(); g += 4) {
    std::array<cv::Point2f, 4> quad_c;
    std::array<cv::Point2f, 4> quad_d_true;

    for (size_t k = 0; k < 4; ++k) {
      const auto & p = pts_3d[g + k];
      // Chiếu qua K_color
      const double u_c = K_color(0, 0) * p.x / p.z + K_color(0, 2);
      const double v_c = K_color(1, 1) * p.y / p.z + K_color(1, 2);
      quad_c[k] = cv::Point2f(static_cast<float>(u_c), static_cast<float>(v_c));

      // Chiếu qua K_depth
      const double u_d = K_depth(0, 0) * p.x / p.z + K_depth(0, 2);
      const double v_d = K_depth(1, 1) * p.y / p.z + K_depth(1, 2);
      quad_d_true[k] = cv::Point2f(static_cast<float>(u_d), static_cast<float>(v_d));
    }

    const auto quad_d_mapped = ar4_perception::mapQuad(quad_c, K_color, K_depth);
    for (size_t k = 0; k < 4; ++k) {
      const double err = cv::norm(quad_d_mapped[k] - quad_d_true[k]);
      EXPECT_LT(err, 1.0) << "Error at point " << (g + k) << " is >= 1 px (" << err << " px)";
    }
  }
}

TEST(SceneCrop, ValidationAndEdgeCases) {
  ar4_perception::SceneConfig cfg;
  EXPECT_NO_THROW(cfg.check());

  cfg.margin_px = -1;
  EXPECT_THROW(cfg.check(), std::invalid_argument);
  cfg.margin_px = 10;

  cfg.leaf = 0.0;
  EXPECT_THROW(cfg.check(), std::invalid_argument);
  cfg.leaf = 0.003;

  cfg.sor_k = 0;
  EXPECT_THROW(cfg.check(), std::invalid_argument);
  cfg.sor_k = 50;

  const cv::Matx33d K(570.0, 0.0, 320.0, 0.0, 570.0, 240.0, 0.0, 0.0, 1.0);
  const std::array<double, 2> z_range = {0.3, 1.2};
  const std::array<cv::Point2f, 4> valid_quad = {
    cv::Point2f(10.0f, 10.0f), cv::Point2f(50.0f, 10.0f),
    cv::Point2f(50.0f, 50.0f), cv::Point2f(10.0f, 50.0f)
  };

  // Empty depth returns empty cloud
  const cv::Mat empty_depth;
  EXPECT_NO_THROW({
    const auto res = ar4_perception::cropScene(valid_quad, empty_depth, K, K, 0.001, z_range);
    EXPECT_TRUE(res.empty());
  });

  // Invalid depth type (CV_8UC1 instead of CV_16UC1)
  const cv::Mat bad_type_depth(480, 640, CV_8UC1, cv::Scalar(100));
  EXPECT_THROW(
      ar4_perception::cropScene(valid_quad, bad_type_depth, K, K, 0.001, z_range),
      std::invalid_argument);

  // Quad outside image
  const cv::Mat valid_depth(480, 640, CV_16UC1, cv::Scalar(750));
  const std::array<cv::Point2f, 4> outside_quad = {
    cv::Point2f(1000.0f, 1000.0f), cv::Point2f(1050.0f, 1000.0f),
    cv::Point2f(1050.0f, 1050.0f), cv::Point2f(1000.0f, 1050.0f)
  };
  EXPECT_THROW(
      ar4_perception::cropScene(outside_quad, valid_depth, K, K, 0.001, z_range),
      std::invalid_argument);
}

// Boxes packed side by side: the quad + margin holds only the target face, so the single (farthest) plane is that
// face, not the floor. It must be kept (it used to be removed, leaving an empty scene).
TEST(SceneCrop, FaceFillingCropIsNotTakenAsFloor) {
  const cv::Matx33d K(570.0, 0.0, 320.0, 0.0, 570.0, 240.0, 0.0, 0.0, 1.0);
  const cv::Mat depth(480, 640, CV_16UC1, cv::Scalar(800));
  const std::array<cv::Point2f, 4> quad = {
    cv::Point2f(280.0f, 220.0f), cv::Point2f(360.0f, 220.0f), cv::Point2f(360.0f, 260.0f), cv::Point2f(280.0f, 260.0f)};
  const auto scene = ar4_perception::cropScene(quad, depth, K, K, 0.001, {0.3, 1.2});
  EXPECT_GT(scene.size(), 100u);
}

// With a floor 40 mm behind the face visible in the margin, the floor is still removed and the face kept.
TEST(SceneCrop, FloorBehindFaceIsRemoved) {
  const cv::Matx33d K(570.0, 0.0, 320.0, 0.0, 570.0, 240.0, 0.0, 0.0, 1.0);
  cv::Mat depth(480, 640, CV_16UC1, cv::Scalar(840));
  depth(cv::Rect(270, 210, 100, 60)).setTo(800);  // face, larger than the quad
  const std::array<cv::Point2f, 4> quad = {
    cv::Point2f(280.0f, 220.0f), cv::Point2f(360.0f, 220.0f), cv::Point2f(360.0f, 260.0f), cv::Point2f(280.0f, 260.0f)};
  ar4_perception::SceneConfig cfg;
  cfg.margin_px = 40;
  const auto scene = ar4_perception::cropScene(quad, depth, K, K, 0.001, {0.3, 1.2}, cfg);
  ASSERT_GT(scene.size(), 100u);
  for (const auto & p : scene) EXPECT_LT(p.z, 0.83f);
}

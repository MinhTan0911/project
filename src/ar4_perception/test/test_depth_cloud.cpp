#include "ar4_core/sample_io.hpp"
#include "ar4_core/depth_cloud.hpp"
#include <Eigen/Core>
#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>
#include <pcl/io/ply_io.h>
#include <cmath>
#include <filesystem>
#include <unordered_map>

#ifndef AR4_SAMPLE_DIR
#define AR4_SAMPLE_DIR ""
#endif

TEST(LoadSample, ReadsInfo) {
  const std::filesystem::path sample_dir = AR4_SAMPLE_DIR;
  if (!std::filesystem::exists(sample_dir / "info.json")) {
    GTEST_SKIP() << "Sample dir not found: " << sample_dir;
  }

  const auto sample = ar4_perception::loadSample(sample_dir);
  EXPECT_NEAR(sample.K(0, 0), 570.342, 0.01);
  EXPECT_NEAR(sample.K(1, 1), 570.342, 0.01);
  EXPECT_NEAR(sample.K(0, 2), 319.5, 0.01);
  EXPECT_NEAR(sample.K(1, 2), 239.5, 0.01);

  EXPECT_EQ(sample.roi.x, 250);
  EXPECT_EQ(sample.roi.y, 100);
  EXPECT_EQ(sample.roi.width, 265);
  EXPECT_EQ(sample.roi.height, 270);

  EXPECT_EQ(sample.depth.type(), CV_16UC1);
  EXPECT_EQ(sample.depth.size(), cv::Size(640, 480));
  EXPECT_EQ(sample.color.size(), cv::Size(640, 480));

  EXPECT_EQ(sample.frame_id, "camera_color_optical_frame");
  EXPECT_DOUBLE_EQ(sample.depth_scale, 0.001);
  EXPECT_NEAR(sample.z_range[0], 0.3, 1e-4);
  EXPECT_NEAR(sample.z_range[1], 1.2, 1e-4);
}

TEST(LoadSample, ThrowsOnMissing) {
  EXPECT_THROW(ar4_perception::loadSample("non_existent_sample_directory_12345"), std::runtime_error);
}

TEST(DepthCloud, MatchesRosPly) {
  const std::filesystem::path sample_dir = AR4_SAMPLE_DIR;
  if (!std::filesystem::exists(sample_dir / "cloud.ply") ||
      !std::filesystem::exists(sample_dir / "info.json")) {
    GTEST_SKIP() << "Sample data not found: " << sample_dir;
  }

  const auto sample = ar4_perception::loadSample(sample_dir);
  const auto my_cloud = ar4_perception::depthToCloud(
      sample.depth, sample.K, sample.depth_scale, sample.z_range, sample.color, sample.roi);

  pcl::PointCloud<pcl::PointXYZRGB> ply_cloud;
  const int ret = pcl::io::loadPLYFile((sample_dir / "cloud.ply").string(), ply_cloud);
  ASSERT_EQ(ret, 0) << "Failed to load cloud.ply";

  const size_t N_mine = my_cloud.size();
  const size_t N_ply = ply_cloud.size();
  ASSERT_GT(N_ply, 0u);

  const double count_diff_ratio =
      std::abs(static_cast<double>(N_mine) - static_cast<double>(N_ply)) / static_cast<double>(N_ply);
  EXPECT_LT(count_diff_ratio, 0.02) << "Point count difference ratio is >= 2%";

  const double fx = sample.K(0, 0);
  const double fy = sample.K(1, 1);
  const double cx = sample.K(0, 2);
  const double cy = sample.K(1, 2);
  const int W = sample.depth.cols;

  std::unordered_map<int, pcl::PointXYZRGB> ply_map;
  ply_map.reserve(ply_cloud.size());
  for (const auto & pt : ply_cloud.points) {
    if (pt.z <= 0.0f) continue;
    const int u = static_cast<int>(std::round(fx * pt.x / pt.z + cx));
    const int v = static_cast<int>(std::round(fy * pt.y / pt.z + cy));
    ply_map[v * W + u] = pt;
  }

  size_t matched = 0;
  double sum_dist = 0.0;
  double sum_rgb_diff = 0.0;

  for (const auto & p_mine : my_cloud.points) {
    const int u = static_cast<int>(std::round(fx * p_mine.x / p_mine.z + cx));
    const int v = static_cast<int>(std::round(fy * p_mine.y / p_mine.z + cy));
    const auto it = ply_map.find(v * W + u);
    if (it != ply_map.end()) {
      const auto & p_ply = it->second;
      matched++;
      const double dx = p_mine.x - p_ply.x;
      const double dy = p_mine.y - p_ply.y;
      const double dz = p_mine.z - p_ply.z;
      sum_dist += std::sqrt(dx * dx + dy * dy + dz * dz);

      const double dr = std::abs(static_cast<int>(p_mine.r) - static_cast<int>(p_ply.r));
      const double dg = std::abs(static_cast<int>(p_mine.g) - static_cast<int>(p_ply.g));
      const double db = std::abs(static_cast<int>(p_mine.b) - static_cast<int>(p_ply.b));
      sum_rgb_diff += (dr + dg + db) / 3.0;
    }
  }

  const double match_ratio = static_cast<double>(matched) / static_cast<double>(N_ply);
  EXPECT_GT(match_ratio, 0.98) << "Matched ratio is <= 98%";

  ASSERT_GT(matched, 0u);
  const double avg_dist = sum_dist / static_cast<double>(matched);
  EXPECT_LT(avg_dist, 0.001) << "Average distance error is >= 1 mm (" << avg_dist * 1000.0 << " mm)";

  const double avg_rgb_diff = sum_rgb_diff / static_cast<double>(matched);
  EXPECT_LT(avg_rgb_diff, 5.0) << "Average RGB difference is >= 5 (" << avg_rgb_diff << ")";
}

TEST(DepthCloud, BboxOnly) {
  const int W = 40;
  const int H = 30;
  cv::Mat depth(H, W, CV_16UC1, cv::Scalar(1000));  // 1000 mm = 1.0 m

  const cv::Matx33d K(
      500.0, 0.0, 20.0,
      0.0, 500.0, 15.0,
      0.0, 0.0, 1.0);
  const double depth_scale = 0.001;
  const std::array<double, 2> z_range{0.3, 1.2};

  const cv::Rect bbox(10, 5, 8, 6);
  depth.at<uint16_t>(5 + 1, 10 + 1) = 0;
  depth.at<uint16_t>(5 + 2, 10 + 2) = 2000;

  depth.at<uint16_t>(0, 0) = 0;
  depth.at<uint16_t>(0, 1) = 2000;

  const auto cloud = ar4_perception::depthToCloud(depth, K, depth_scale, z_range, cv::Mat(), bbox);

  const size_t expected_count = bbox.area() - 2;  // 8 * 6 - 2 = 46
  EXPECT_EQ(cloud.size(), expected_count);

  for (const auto & pt : cloud.points) {
    const int u = static_cast<int>(std::round(K(0, 0) * pt.x / pt.z + K(0, 2)));
    const int v = static_cast<int>(std::round(K(1, 1) * pt.y / pt.z + K(1, 2)));
    EXPECT_GE(u, bbox.x);
    EXPECT_LT(u, bbox.x + bbox.width);
    EXPECT_GE(v, bbox.y);
    EXPECT_LT(v, bbox.y + bbox.height);
    EXPECT_EQ(pt.r, 255);
    EXPECT_EQ(pt.g, 255);
    EXPECT_EQ(pt.b, 255);
  }

  // Bbox overflowing image bounds: must not crash
  const cv::Rect overflow_bbox(35, 25, 20, 20);
  EXPECT_NO_THROW({
    const auto c_overflow = ar4_perception::depthToCloud(depth, K, depth_scale, z_range, cv::Mat(), overflow_bbox);
    const cv::Rect clamped = overflow_bbox & cv::Rect(0, 0, W, H);
    EXPECT_EQ(c_overflow.size(), static_cast<size_t>(clamped.area()));
  });

  // Empty bbox: full image
  EXPECT_NO_THROW({
    const auto c_full = ar4_perception::depthToCloud(depth, K, depth_scale, z_range, cv::Mat(), cv::Rect());
    EXPECT_EQ(c_full.size(), 1200u - 4u);
  });
}

TEST(AlignFrames, ShiftMovesDepthLeft) {
  cv::Mat color(4, 6, CV_8UC3, cv::Scalar::all(0)), depth(4, 6, CV_16UC1);
  for (int u = 0; u < 6; ++u) depth.col(u).setTo(100 + u);
  const cv::Matx33d K(500, 0, 3, 0, 500, 2, 0, 0, 1);
  ar4_perception::alignFrames(color, depth, K, {}, 2);
  EXPECT_EQ(depth.at<uint16_t>(1, 0), 102);
  EXPECT_EQ(depth.at<uint16_t>(1, 3), 105);
  EXPECT_EQ(depth.at<uint16_t>(1, 4), 0);
  ar4_perception::alignFrames(color, depth, K, {0, 0, 0, 0, 0}, -1);  // back right by one, zero D = no remap
  EXPECT_EQ(depth.at<uint16_t>(1, 0), 0);
  EXPECT_EQ(depth.at<uint16_t>(1, 1), 102);
}

// A plane seen with z_depth = z_true (1 + a + b x + c y) comes back as the true plane; zero coefficients change nothing.
TEST(CorrectDepth, TiltedPlaneBack) {
  const cv::Matx33d K(592, 0, 327, 0, 592, 247, 0, 0, 1);
  const std::array<double, 3> abc{0.002, -0.10, -0.017};  // ~ the 2026-11-25 bin floor fit
  const Eigen::Vector3d n = Eigen::Vector3d(0.02, -0.01, -1).normalized();  // true plane n.p + d = 0
  const double d = 0.93;
  cv::Mat depth(480, 640, CV_16UC1), truth(480, 640, CV_16UC1);
  for (int v = 0; v < 480; ++v) {
    for (int u = 0; u < 640; ++u) {
      const double x = (u - 327.0) / 592, y = (v - 247.0) / 592, z = -d / n.dot(Eigen::Vector3d(x, y, 1));
      truth.at<uint16_t>(v, u) = cv::saturate_cast<uint16_t>(z * 1000);
      depth.at<uint16_t>(v, u) = cv::saturate_cast<uint16_t>(z * 1000 * (1 + abc[0] + abc[1] * x + abc[2] * y));
    }
  }
  depth.at<uint16_t>(10, 10) = 0;  // no depth stays no depth
  cv::Mat off = depth.clone();
  ar4_perception::correctDepth(off, K, {0, 0, 0});
  EXPECT_EQ(cv::norm(off, depth, cv::NORM_INF), 0);
  ar4_perception::correctDepth(depth, K, abc);
  EXPECT_EQ(depth.at<uint16_t>(10, 10), 0);
  depth.at<uint16_t>(10, 10) = truth.at<uint16_t>(10, 10);
  EXPECT_LE(cv::norm(depth, truth, cv::NORM_INF), 1.0);  // mm, rounding only
  EXPECT_THROW(ar4_perception::correctDepth(depth, K, {0.9, 0, 0}), std::invalid_argument);
}

// Undistortion moves colour and depth with one map and never blends two depths.
TEST(AlignFrames, UndistortKeepsColourAndDepthTogether) {
  const cv::Matx33d K(592, 0, 327, 0, 592, 247, 0, 0, 1);
  const std::vector<double> D{0.056, 0.041, 0.0044, 0.0012, 0};  // the Astra colour calibration
  cv::Mat color(480, 640, CV_8UC3, cv::Scalar::all(0)), depth(480, 640, CV_16UC1, cv::Scalar(900));
  const cv::Rect box(520, 395, 20, 20);  // ROI corner, ~5 px of distortion there
  color(box).setTo(cv::Scalar::all(255));
  depth(box).setTo(800);
  ar4_perception::alignFrames(color, depth, K, D, 0);
  cv::Mat cm, dm;
  cv::inRange(color, cv::Scalar::all(128), cv::Scalar::all(255), cm);
  cv::inRange(depth, 1, 850, dm);
  const cv::Rect bc = cv::boundingRect(cm), bd = cv::boundingRect(dm);
  EXPECT_GT(cv::norm(bc.tl() - box.tl()), 2.0);  // it did move
  EXPECT_LE(std::abs(bc.x - bd.x), 1);
  EXPECT_LE(std::abs(bc.y - bd.y), 1);
  EXPECT_LE(std::abs(bc.br().x - bd.br().x), 1);
  EXPECT_LE(std::abs(bc.br().y - bd.br().y), 1);
  for (int v = 0; v < depth.rows; ++v) {
    for (int u = 0; u < depth.cols; ++u) {
      const uint16_t z = depth.at<uint16_t>(v, u);
      ASSERT_TRUE(z == 0 || z == 800 || z == 900) << z << " at " << u << "," << v;
    }
  }
  cv::Mat a(2, 3, CV_8UC3), b(3, 3, CV_16UC1);
  EXPECT_THROW(ar4_perception::alignFrames(a, b, K, D, 0), std::invalid_argument);
}


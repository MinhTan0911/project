#include <gtest/gtest.h>
#include "ar4_perception/preprocessor.hpp"
#include <cmath>
#include <cstring>
#include <limits>
using namespace ar4_perception;
using Cloud = sensor_msgs::msg::PointCloud2;
Cloud cloud() {
  Cloud c; c.header.frame_id = "camera"; c.header.stamp.sec = 10;
  c.width = 10; c.height = 3; c.point_step = 20; c.row_step = 208;
  for (int a = 0; a < 3; ++a) {
    sensor_msgs::msg::PointField f; f.name = std::string(1, "xyz"[a]);
    f.offset = 4 + 4*a; f.count = 1; f.datatype = f.FLOAT32; c.fields.push_back(f);
  }
  c.data.resize(c.row_step*c.height, 0xff);
  for (unsigned i = 0; i < 30; ++i) for (int a = 0; a < 3; ++a) {
    // Pairs 0.1 mm apart share a 3 mm voxel; pairs are 1 cm apart, away from voxel borders.
    float v = a == 2 ? 1.f : a == 1 ? 0.f : .01f*(i/2) + .0005f + .0001f*(i%2);
    std::memcpy(c.data.data()+(i/10)*c.row_step+(i%10)*c.point_step+4+4*a, &v, 4);
  }
  return c;
}
TEST(Preprocessor, PaddingOffsetsCentroidHeader) {
  auto c = cloud(); FilterConfig cfg; cfg.mean_k = 2; cfg.stddev = 100;
  auto r = preprocess(c, cfg, 10000000000LL);
  ASSERT_TRUE(r.error.empty()) << r.error;
  EXPECT_EQ(r.finite, 30u); EXPECT_EQ(r.voxel, 15u); EXPECT_EQ(r.sor, 15u); ASSERT_EQ(r.cloud.width, 15u);
  EXPECT_EQ(r.cloud.header, c.header); EXPECT_EQ(r.cloud.height, 1u); EXPECT_TRUE(r.cloud.is_dense);
  for (unsigned i = 0; i < r.cloud.width; ++i) {
    float x; std::memcpy(&x, r.cloud.data.data()+i*r.cloud.point_step+r.cloud.fields[0].offset, 4);
    EXPECT_NEAR(x - .00055f, .01f*std::round((x - .00055f)/.01f), 1e-6);  // pair centroid
  }
}
TEST(Preprocessor, NonfiniteAndOutlier) {
  auto c = cloud();
  for (int i = 0; i < 3; ++i) {
    float x = i == 0 ? std::numeric_limits<float>::quiet_NaN() :
      i == 1 ? std::numeric_limits<float>::infinity() : 10.f;
    std::memcpy(c.data.data()+i*c.point_step+4, &x, 4);
  }
  FilterConfig cfg; cfg.mean_k = 5;
  auto r = preprocess(c, cfg, 10000000000LL);
  ASSERT_TRUE(r.error.empty()) << r.error;
  EXPECT_EQ(r.finite, 28u); EXPECT_EQ(r.voxel, 15u); EXPECT_EQ(r.sor, 14u);
}
TEST(Preprocessor, RoiCrop) {
  auto c = cloud(); FilterConfig cfg; cfg.mean_k = 2; cfg.stddev = 100;
  cfg.roi_min = {0.0, -1.0, 0.5}; cfg.roi_max = {0.07, 1.0, 1.5};  // keeps pairs 0..6
  auto r = preprocess(c, cfg, 10000000000LL);
  ASSERT_TRUE(r.error.empty()) << r.error;
  EXPECT_EQ(r.finite, 30u); EXPECT_EQ(r.roi, 14u); EXPECT_EQ(r.voxel, 7u);
  cfg.roi_min[2] = 1.1;  // whole cloud (z = 1) is outside
  r = preprocess(c, cfg, 10000000000LL);
  EXPECT_EQ(r.roi, 0u); EXPECT_FALSE(r.error.empty()); EXPECT_EQ(r.cloud.width, 0u);
}
TEST(Preprocessor, RejectsBadAndSparse) {
  auto c = cloud(); FilterConfig cfg; cfg.mean_k = 30;
  EXPECT_FALSE(preprocess(c, cfg, 10000000000LL).error.empty());
  EXPECT_EQ(preprocess(c, cfg, 10000000000LL).cloud.width, 0u);
  EXPECT_FALSE(preprocess(c, {}, 11000000000LL).error.empty());
  EXPECT_FALSE(preprocess(c, {}, 9000000000LL).error.empty());
  c.data.pop_back(); EXPECT_FALSE(preprocess(c, {}, 10000000000LL).error.empty());
  EXPECT_FALSE(preprocess(Cloud{}, {}, 10000000000LL).error.empty());
}
TEST(Preprocessor, InvalidConfig) {
  FilterConfig c; c.mean_k = 0; EXPECT_THROW(c.check(), std::invalid_argument);
  c = {}; c.stddev = std::numeric_limits<double>::quiet_NaN(); EXPECT_THROW(c.check(), std::invalid_argument);
  c = {}; c.leaf = 0; EXPECT_THROW(c.check(), std::invalid_argument);
  c = {}; c.roi_min[0] = 1; c.roi_max[0] = 1; EXPECT_THROW(c.check(), std::invalid_argument);
  c = {}; c.roi_max[1] = std::numeric_limits<double>::quiet_NaN(); EXPECT_THROW(c.check(), std::invalid_argument);
}

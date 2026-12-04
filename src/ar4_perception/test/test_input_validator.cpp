#include "ar4_core/input_validator.hpp"
#include <gtest/gtest.h>
#include <limits>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

static Cloud fixture() {
  Cloud c;
  c.header.frame_id = "depth";
  c.header.stamp = 10000000ULL;  // 10 s in µs
  c.width = 2;
  c.height = 2;
  c.is_dense = false;
  c.points.resize(4);
  for (auto & pt : c.points) {
    pt.x = 0.0f;
    pt.y = 0.0f;
    pt.z = 1.0f;
  }
  return c;
}

static std::string check(const Cloud & c, int64_t now_ns = 10100000000LL) {
  return ar4_perception::validate(c, now_ns, .25, .02, "depth");
}

TEST(Input, BasicAndEmpty) {
  auto c = fixture();
  EXPECT_TRUE(check(c).empty());
  c.width = 4;
  c.height = 1;
  EXPECT_TRUE(check(c).empty());
  c = fixture();
  c.width = 0;
  EXPECT_FALSE(check(c).empty());
  c = fixture();
  c.height = 0;
  EXPECT_FALSE(check(c).empty());
  c = fixture();
  c.points.clear();
  EXPECT_FALSE(check(c).empty());
  c = fixture();
  c.width = 640;  // 640x2 header, 4 points
  EXPECT_EQ(check(c), "Malformed cloud layout");
}

TEST(Input, TimeAndFrame) {
  auto c = fixture();
  EXPECT_FALSE(check(c, 11000000000LL).empty());
  EXPECT_FALSE(check(c, 9000000000LL).empty());
  EXPECT_FALSE(check(c, 0).empty());
  c.header.stamp = 0;
  EXPECT_FALSE(check(c).empty());
  c = fixture();
  c.header.frame_id.clear();
  EXPECT_FALSE(check(c).empty());
  c.header.frame_id = "wrong";
  EXPECT_FALSE(check(c).empty());
}

TEST(Input, Nonfinite) {
  auto c = fixture();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  c.points[0].x = nan;
  EXPECT_TRUE(check(c).empty());  // Depth holes retained for subsequent filtering.
  c.is_dense = true;
  EXPECT_FALSE(check(c).empty());
  c.is_dense = false;
  for (auto & pt : c.points) {
    pt.x = nan;
  }
  EXPECT_FALSE(check(c).empty());
}

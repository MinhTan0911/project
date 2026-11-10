#include "ar4_perception/input_validator.hpp"
#include <gtest/gtest.h>
#include <cstring>
#include <limits>
using sensor_msgs::msg::PointCloud2;
PointCloud2 fixture() {
  PointCloud2 c;
  c.header.frame_id = "depth"; c.header.stamp.sec = 10;
  c.width = 2; c.height = 2; c.point_step = 12; c.row_step = 28;
  for (const auto * name : {"x", "y", "z"}) {
    sensor_msgs::msg::PointField f;
    f.name = name; f.offset = c.fields.size() * 4; f.count = 1; f.datatype = f.FLOAT32;
    c.fields.push_back(f);
  }
  c.data.resize(56);
  return c;
}
std::string check(const PointCloud2 & c, int64_t now = 10100000000LL) {
  return ar4_perception::validate(c, now, .25, .02, "depth");
}
TEST(Input, Layout) {
  auto c = fixture(); EXPECT_TRUE(check(c).empty());
  c.width = 4; c.height = 1; c.row_step = 48; c.data.resize(48);
  EXPECT_TRUE(check(c).empty());
  c.data.pop_back(); EXPECT_FALSE(check(c).empty());
  c = fixture(); c.row_step = 20; EXPECT_FALSE(check(c).empty());
  c = fixture(); c.fields[1].offset = 2; EXPECT_FALSE(check(c).empty());
  c = fixture(); c.fields[0].count = 2; EXPECT_FALSE(check(c).empty());
  c = fixture(); c.fields.pop_back(); EXPECT_FALSE(check(c).empty());
  c = fixture(); c.is_bigendian = true; EXPECT_FALSE(check(c).empty());
  c = fixture(); c.width = 0; EXPECT_FALSE(check(c).empty());
}
TEST(Input, TimeAndFrame) {
  auto c = fixture(); EXPECT_FALSE(check(c, 11000000000LL).empty());
  EXPECT_FALSE(check(c, 9000000000LL).empty());
  EXPECT_FALSE(check(c, 0).empty());
  c.header.stamp.sec = 0; EXPECT_FALSE(check(c).empty());
  c = fixture(); c.header.frame_id.clear(); EXPECT_FALSE(check(c).empty());
  c.header.frame_id = "wrong"; EXPECT_FALSE(check(c).empty());
}
TEST(Input, Nonfinite) {
  auto c = fixture();
  float nan = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(c.data.data(), &nan, 4);
  EXPECT_TRUE(check(c).empty());  // Depth holes retained for subsequent filtering.
  c.is_dense = true; EXPECT_FALSE(check(c).empty()); c.is_dense = false;
  for (size_t offset : {size_t(0), size_t(12), size_t(28), size_t(40)})
    std::memcpy(c.data.data() + offset, &nan, 4);
  EXPECT_FALSE(check(c).empty());
}

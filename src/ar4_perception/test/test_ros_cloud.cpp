#include <gtest/gtest.h>
#include "ar4_perception/ros_cloud.hpp"

using sensor_msgs::msg::PointCloud2;

static PointCloud2 fixture() {
  PointCloud2 c;
  c.header.frame_id = "depth";
  c.header.stamp.sec = 10;
  c.width = 2;
  c.height = 2;
  c.point_step = 12;
  c.row_step = 28;
  for (const auto * name : {"x", "y", "z"}) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = static_cast<uint32_t>(c.fields.size() * 4);
    f.count = 1;
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    c.fields.push_back(f);
  }
  c.data.resize(56);
  return c;
}

TEST(RosCloud, Layout) {
  auto c = fixture();
  EXPECT_TRUE(ar4_perception::validate_layout(c).empty());
  c.width = 4; c.height = 1; c.row_step = 48; c.data.resize(48);
  EXPECT_TRUE(ar4_perception::validate_layout(c).empty());
  c.data.pop_back();
  EXPECT_FALSE(ar4_perception::validate_layout(c).empty());
  c = fixture(); c.row_step = 20;
  EXPECT_FALSE(ar4_perception::validate_layout(c).empty());
  c = fixture(); c.fields[1].offset = 2;
  EXPECT_FALSE(ar4_perception::validate_layout(c).empty());
  c = fixture(); c.fields[0].count = 2;
  EXPECT_FALSE(ar4_perception::validate_layout(c).empty());
  c = fixture(); c.fields.pop_back();
  EXPECT_FALSE(ar4_perception::validate_layout(c).empty());
  c = fixture(); c.is_bigendian = true;
  EXPECT_FALSE(ar4_perception::validate_layout(c).empty());
  c = fixture(); c.width = 0;
  EXPECT_FALSE(ar4_perception::validate_layout(c).empty());
}

TEST(RosCloud, Conversion) {
  auto c = fixture();
  pcl::PointCloud<pcl::PointXYZ> cloud;
  EXPECT_TRUE(ar4_perception::from_msg(c, cloud).empty());
  std_msgs::msg::Header h;
  h.frame_id = "test_frame";
  auto msg = ar4_perception::to_msg(cloud, h);
  EXPECT_EQ(msg.header.frame_id, "test_frame");
  EXPECT_EQ(msg.height, c.height);
  EXPECT_EQ(msg.width, c.width);
  EXPECT_EQ(size_t(msg.row_step) * msg.height, msg.data.size());
  EXPECT_TRUE(ar4_perception::validate_layout(msg).empty());
}

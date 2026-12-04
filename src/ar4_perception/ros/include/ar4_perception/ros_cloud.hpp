#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>

namespace ar4_perception {

std::string validate_layout(const sensor_msgs::msg::PointCloud2 & msg);

std::string from_msg(const sensor_msgs::msg::PointCloud2 & msg,
  pcl::PointCloud<pcl::PointXYZ> & out);

sensor_msgs::msg::PointCloud2 to_msg(const pcl::PointCloud<pcl::PointXYZ> & c,
  const std_msgs::msg::Header & h);

}  // namespace ar4_perception

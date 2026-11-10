#include "ar4_perception/preprocessor.hpp"
#include "ar4_perception/input_validator.hpp"
#include <pcl/common/common.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
namespace ar4_perception {
void FilterConfig::check() const {
  if (mean_k < 2 || mean_k == std::numeric_limits<int>::max() ||
      !std::isfinite(stddev) || stddev <= 0 || !std::isfinite(leaf) ||
      leaf < std::numeric_limits<float>::min() || leaf > std::numeric_limits<float>::max())
    throw std::invalid_argument("Invalid SOR or voxel configuration");
  for (int a = 0; a < 3; ++a)
    if (!(roi_min[a] < roi_max[a])) throw std::invalid_argument("Invalid ROI bounds");
}
static sensor_msgs::msg::PointCloud2 xyz_msg(const pcl::PointCloud<pcl::PointXYZ> & points,
  const std_msgs::msg::Header & header) {
  sensor_msgs::msg::PointCloud2 out;
  pcl::toROSMsg(points, out);
  out.header = header; out.height = 1; out.is_dense = true;
  return out;
}
sensor_msgs::msg::PointCloud2 empty_xyz(const std_msgs::msg::Header & header) {
  return xyz_msg(pcl::PointCloud<pcl::PointXYZ>(), header);
}
FilterResult preprocess(const sensor_msgs::msg::PointCloud2 & c,
  const FilterConfig & config, int64_t now_ns, double max_age, double future,
  const std::string & frame) {
  config.check();
  const auto start = std::chrono::steady_clock::now();
  FilterResult result;
  result.cloud = empty_xyz(c.header);
  result.input = size_t(c.width) * c.height;
  result.error = validate(c, now_ns, max_age, future, frame);
  if (!result.error.empty()) return result;
  try {
    auto points = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    uint32_t offsets[3]{};
    for (const auto & f : c.fields) {
      if (f.name == "x") offsets[0] = f.offset;
      if (f.name == "y") offsets[1] = f.offset;
      if (f.name == "z") offsets[2] = f.offset;
    }
    points->reserve(result.input);
    for (uint32_t r = 0; r < c.height; ++r) for (uint32_t col = 0; col < c.width; ++col) {
      float xyz[3];
      for (int a = 0; a < 3; ++a)
        std::memcpy(&xyz[a], c.data.data() + size_t(r)*c.row_step + size_t(col)*c.point_step + offsets[a], 4);
      if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) continue;
      ++result.finite;
      bool inside = true;
      for (int a = 0; a < 3; ++a) inside = inside && xyz[a] >= config.roi_min[a] && xyz[a] <= config.roi_max[a];
      if (inside) points->emplace_back(xyz[0], xyz[1], xyz[2]);
    }
    result.roi = points->size();
    // Voxel before SOR: SOR on a full Astra frame (~230k points, ~720 ms) exceeds the frame age budget.
    auto voxelized = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    if (!points->empty()) {
      // Reject grids whose index space would overflow PCL's signed index type.
      pcl::PointXYZ lo, hi;
      pcl::getMinMax3D(*points, lo, hi);
      long double cells = 1;
      for (int a = 0; a < 3; ++a)
        cells *= std::floor(static_cast<long double>(hi.data[a])/config.leaf) -
          std::floor(static_cast<long double>(lo.data[a])/config.leaf) + 1;
      if (cells > std::numeric_limits<int32_t>::max())
        throw std::runtime_error("Voxel grid index range overflow");
      pcl::VoxelGrid<pcl::PointXYZ> voxel;
      voxel.setInputCloud(points);
      voxel.setLeafSize(config.leaf, config.leaf, config.leaf); voxel.filter(*voxelized);
    }
    result.voxel = voxelized->size();
    if (result.voxel <= size_t(config.mean_k)) {
      result.error = "Too few voxelized ROI points for configured SOR mean K";
    } else {
      pcl::PointCloud<pcl::PointXYZ> output;
      pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
      sor.setInputCloud(voxelized); sor.setMeanK(config.mean_k);
      sor.setStddevMulThresh(config.stddev); sor.filter(output);
      result.sor = output.size();
      result.cloud = xyz_msg(output, c.header);  // finite: voxel centroids of finite ROI points
      if (output.empty()) result.error = "No points after filtering";
    }
  } catch (const std::exception & e) {
    result.cloud = empty_xyz(c.header);
    result.error = std::string("PCL processing error: ") + e.what();
  }
  result.elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-start).count();
  return result;
}
}

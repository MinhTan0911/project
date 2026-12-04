#include "ar4_core/preprocessor.hpp"
#include "ar4_core/input_validator.hpp"
#include <pcl/common/common.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <chrono>
#include <cmath>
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

FilterResult preprocess(const pcl::PointCloud<pcl::PointXYZ> & c,
  const FilterConfig & config, int64_t now_ns, double max_age, double future,
  const std::string & frame) {
  config.check();
  const auto start = std::chrono::steady_clock::now();
  FilterResult result;
  result.cloud.header = c.header;
  result.cloud.height = 1;
  result.cloud.width = 0;
  result.cloud.is_dense = true;
  result.input = c.points.size();
  result.error = validate(c, now_ns, max_age, future, frame);
  if (!result.error.empty()) return result;

  try {
    auto points = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    points->reserve(result.input);
    for (const auto & pt : c.points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
      ++result.finite;
      bool inside = true;
      for (int a = 0; a < 3; ++a)
        inside = inside && pt.data[a] >= config.roi_min[a] && pt.data[a] <= config.roi_max[a];
      if (inside) points->push_back(pt);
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
      voxel.setLeafSize(config.leaf, config.leaf, config.leaf);
      voxel.filter(*voxelized);
    }
    result.voxel = voxelized->size();
    if (result.voxel <= size_t(config.mean_k)) {
      result.error = "Too few voxelized ROI points for configured SOR mean K";
    } else {
      pcl::PointCloud<pcl::PointXYZ> output;
      pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
      sor.setInputCloud(voxelized);
      sor.setMeanK(config.mean_k);
      sor.setStddevMulThresh(config.stddev);
      sor.filter(output);
      result.sor = output.size();
      result.cloud = std::move(output);
      result.cloud.header = c.header;
      result.cloud.height = 1;
      result.cloud.width = static_cast<uint32_t>(result.cloud.points.size());
      result.cloud.is_dense = true;
      if (result.cloud.empty()) result.error = "No points after filtering";
    }
  } catch (const std::exception & e) {
    result.cloud.clear();
    result.cloud.header = c.header;
    result.cloud.height = 1;
    result.cloud.width = 0;
    result.cloud.is_dense = true;
    result.error = std::string("PCL processing error: ") + e.what();
  }
  result.elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-start).count();
  return result;
}

}  // namespace ar4_perception

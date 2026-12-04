#include "ar4_core/sample_io.hpp"
#include "ar4_core/depth_cloud.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

int main(int argc, char ** argv) {
  if (argc < 2) {
    std::cerr << "Usage: ar4_sample_stats <sample_dir> [--full]\n";
    return 1;
  }

  std::filesystem::path sample_dir = argv[1];
  bool full = false;
  for (int i = 2; i < argc; ++i) {
    if (std::string(argv[i]) == "--full") {
      full = true;
    }
  }

  try {
    const auto t0 = std::chrono::steady_clock::now();
    const auto sample = ar4_perception::loadSample(sample_dir);
    const auto t1 = std::chrono::steady_clock::now();
    const double load_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    const cv::Rect bbox = full ? cv::Rect() : sample.roi;

    const auto t2 = std::chrono::steady_clock::now();
    const auto cloud = ar4_perception::depthToCloud(
        sample.depth, sample.K, sample.depth_scale, sample.z_range, sample.color, bbox);
    const auto t3 = std::chrono::steady_clock::now();
    const double proj_ms = std::chrono::duration<double, std::milli>(t3 - t2).count();

    float min_x = std::numeric_limits<float>::infinity();
    float max_x = -std::numeric_limits<float>::infinity();
    float min_y = std::numeric_limits<float>::infinity();
    float max_y = -std::numeric_limits<float>::infinity();
    float min_z = std::numeric_limits<float>::infinity();
    float max_z = -std::numeric_limits<float>::infinity();

    for (const auto & pt : cloud.points) {
      if (pt.x < min_x) min_x = pt.x;
      if (pt.x > max_x) max_x = pt.x;
      if (pt.y < min_y) min_y = pt.y;
      if (pt.y > max_y) max_y = pt.y;
      if (pt.z < min_z) min_z = pt.z;
      if (pt.z > max_z) max_z = pt.z;
    }

    std::cout << "Sample: " << sample_dir.string()
              << " (" << (full ? "full" : "roi") << ")\n";
    std::cout << "Points: " << cloud.size() << "\n";
    if (!cloud.empty()) {
      std::cout << std::fixed << std::setprecision(4);
      std::cout << "X: [" << min_x << ", " << max_x << "] m\n";
      std::cout << "Y: [" << min_y << ", " << max_y << "] m\n";
      std::cout << "Z: [" << min_z << ", " << max_z << "] m\n";
    }
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "Load: " << load_ms << " ms\n";
    std::cout << "Projection: " << proj_ms << " ms\n";

    return 0;
  } catch (const std::exception & e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
  }
}

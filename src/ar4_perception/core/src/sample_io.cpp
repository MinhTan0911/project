#include "ar4_core/sample_io.hpp"
#include <opencv2/imgcodecs.hpp>
#include <stdexcept>

namespace ar4_perception {

Sample loadSample(const std::filesystem::path & dir) {
  if (!std::filesystem::exists(dir)) {
    throw std::runtime_error("Sample directory does not exist: " + dir.string());
  }

  const auto info_path = dir / "info.json";
  if (!std::filesystem::exists(info_path)) {
    throw std::runtime_error("info.json not found: " + info_path.string());
  }

  cv::FileStorage fs(info_path.string(), cv::FileStorage::READ);
  if (!fs.isOpened()) {
    throw std::runtime_error("Failed to open " + info_path.string());
  }

  Sample sample;

  const cv::FileNode k_node = fs["K"];
  if (k_node.size() != 9) {
    throw std::runtime_error("Invalid or missing 'K' in info.json");
  }
  for (int i = 0; i < 9; ++i) {
    sample.K.val[i] = static_cast<double>(k_node[i]);
  }

  const cv::FileNode roi_node = fs["roi_xywh"];
  if (roi_node.size() != 4) {
    throw std::runtime_error("Invalid or missing 'roi_xywh' in info.json");
  }
  sample.roi = cv::Rect(
      static_cast<int>(static_cast<double>(roi_node[0])),
      static_cast<int>(static_cast<double>(roi_node[1])),
      static_cast<int>(static_cast<double>(roi_node[2])),
      static_cast<int>(static_cast<double>(roi_node[3])));

  const cv::FileNode z_node = fs["z_range_m"];
  if (z_node.size() != 2) {
    throw std::runtime_error("Invalid or missing 'z_range_m' in info.json");
  }
  sample.z_range[0] = static_cast<double>(z_node[0]);
  sample.z_range[1] = static_cast<double>(z_node[1]);

  const cv::FileNode frame_node = fs["frame_id"];
  if (frame_node.empty()) {
    throw std::runtime_error("Missing 'frame_id' in info.json");
  }
  sample.frame_id = static_cast<std::string>(frame_node);

  const cv::FileNode unit_node = fs["depth_unit"];
  if (unit_node.empty()) {
    throw std::runtime_error("Missing 'depth_unit' in info.json");
  }
  const std::string unit = static_cast<std::string>(unit_node);
  if (unit == "mm") {
    sample.depth_scale = 0.001;
  } else {
    throw std::runtime_error("Unsupported depth_unit: " + unit);
  }
  fs.release();

  const auto color_path = dir / "color.png";
  if (!std::filesystem::exists(color_path)) {
    throw std::runtime_error("color.png not found: " + color_path.string());
  }
  sample.color = cv::imread(color_path.string(), cv::IMREAD_COLOR);
  if (sample.color.empty()) {
    throw std::runtime_error("Failed to load color image: " + color_path.string());
  }

  const auto depth_path = dir / "depth.png";
  if (!std::filesystem::exists(depth_path)) {
    throw std::runtime_error("depth.png not found: " + depth_path.string());
  }
  sample.depth = cv::imread(depth_path.string(), cv::IMREAD_UNCHANGED);
  if (sample.depth.empty()) {
    throw std::runtime_error("Failed to load depth image: " + depth_path.string());
  }
  if (sample.depth.type() != CV_16UC1) {
    throw std::runtime_error("depth image is not 16-bit unsigned (CV_16U)");
  }

  if (sample.color.size() != sample.depth.size()) {
    throw std::runtime_error("Color and depth dimensions do not match");
  }

  return sample;
}

}  // namespace ar4_perception

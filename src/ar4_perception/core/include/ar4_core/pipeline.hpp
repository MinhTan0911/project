#pragma once

#include "ar4_core/depth_pose.hpp"
#include "ar4_core/icp_refine.hpp"
#include "ar4_core/init_pose.hpp"
#include "ar4_core/pick_select.hpp"
#include "ar4_core/scene_crop.hpp"
#include "ar4_core/sift_detector.hpp"

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace ar4_perception {

// Config of every step after SIFT. The SIFT config (incl. roi, max_objects ~ 8) goes into the SiftDetector.
struct PipelineConfig {
  SceneConfig scene;
  InitPoseConfig init;
  IcpConfig icp;
  DepthPoseConfig depth;
  PickConfig pick;
  // 3D bin crop of the depth branch: keep points p with crop_lo <= crop_from_cam * p <= crop_hi (per axis), e.g. the
  // bin interior in the world frame. The 2D outline still lets in what leans over the rim from outside. Unset = off.
  std::optional<Eigen::Affine3f> crop_from_cam;
  Eigen::Vector3f crop_lo = Eigen::Vector3f::Zero(), crop_hi = Eigen::Vector3f::Zero();

  void check() const;  // throws std::invalid_argument
};

// The plane z = floor_z of the frame T maps camera points into (z up, e.g. world) in camera coordinates, as
// n.p + d = height above it: the bin floor for DepthPoseConfig::expected_floor.
Eigen::Vector4f floorInCamera(const Eigen::Affine3f & T, float floor_z);

// Points of `cloud` with lo <= T * p <= hi on every axis.
pcl::PointCloud<pcl::PointXYZ> cropBox(const pcl::PointCloud<pcl::PointXYZ> & cloud, const Eigen::Affine3f & T,
                                       const Eigen::Vector3f & lo, const Eigen::Vector3f & hi);

struct PipelineResult {
  std::vector<Detection> detections;
  std::vector<PickCandidate> poses;  // SIFT poses first, then depth poses; PickResult::candidate indexes this
  std::vector<PickResult> picks;     // selectPicks(poses); picks[0] with empty reject = the box to pick
  std::vector<std::pair<std::string, double>> timings_ms;  // sift, sift_pose, bin_cloud, depth_pose, pick, total
  // n.p + d = 0, n unit "up" (towards the camera): the depth floor, else depth.expected_floor (TF); zero = neither
  Eigen::Vector4f floor = Eigen::Vector4f::Zero();
};

// One line per drawn pose, numbered as in drawPipelineDebug: "#1 PICK depth fit 0.91 tilt 24 h 73mm" (h = highest
// box corner above the floor; "h ?" when no floor was found).
std::vector<std::string> describePicks(const PipelineResult & r);

// SIFT -> cropScene -> estimateInitPose -> refinePose ("sift"), bin cloud -> estimateDepthPoses ("depth", skipping
// the SIFT poses) -> selectPicks. The ROI is sift.roi_for(color.size()) in colour pixels, mapped to depth pixels
// via K_color -> K_depth (depth may be smaller than colour). Depth is registered to colour. model = prepareModel().
PipelineResult runPipeline(
  const cv::Mat & color, const cv::Mat & depth, const cv::Matx33d & K_color, const cv::Matx33d & K_depth,
  double depth_scale, const std::array<double, 2> & z_range, const pcl::PointCloud<pcl::PointNormal> & model,
  const SiftDetector & sift, const PipelineConfig & cfg = {}, const PpfMatcher * ppf = nullptr);

// True when the top face of `pose` covers only part of a SIFT quad (colour px) while lying at the depth `quad_z` of
// the bin points inside it: one box placed across the detected box and its neighbour. A box stacked on it is higher.
bool straddlesQuad(const Eigen::Matrix4f & pose, const Eigen::Vector3f & box_dims, const std::array<cv::Point2f, 4> & quad,
                   float quad_z, const cv::Matx33d & K_color);

// True when > 15 % of the top face of `pose` lies inside another box's SIFT quad (colour px): that box is seen on top
// of it. runPipeline applies it only to quads without depth, which the occluded check of selectPicks cannot see.
bool reachesUnder(const Eigen::Matrix4f & pose, const Eigen::Vector3f & box_dims, const std::array<cv::Point2f, 4> & quad,
                  const cv::Matx33d & K_color);

// Box pose per non-duplicate pick, numbered as describePicks(): 2 lines each, "#i <frame> xyz .. mm" and
// "rpy .. deg q(xyzw) ..". Box centre + model (PLY) axes, mapped by to_frame (e.g. camera -> world) when given.
std::vector<std::string> describePoses(
  const PipelineResult & r, const std::optional<Eigen::Affine3f> & to_frame, const std::string & frame);

// color + box frames (green = picked, yellow = valid, red = rejected) numbered #1.. in pick order, suction point +
// normal arrow, model (PLY) axes (x red, y green, z blue, labelled), the describePicks() lines top-left and
// pose_lines (describePoses()) bottom-left.
cv::Mat drawPipelineDebug(
  const cv::Mat & color, const cv::Matx33d & K, const PipelineResult & r, const Eigen::Vector3f & box_dims,
  const std::vector<std::string> & pose_lines = {});

// All <dir>/*.png as (stem, image), sorted by name.
std::vector<std::pair<std::string, cv::Mat>> loadTemplates(const std::filesystem::path & dir);

}  // namespace ar4_perception

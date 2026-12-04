#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <string>
#include <vector>

namespace ar4_perception {

struct PickCandidate {
  Eigen::Matrix4f pose;  // model -> camera_color_optical_frame, metres
  double fitness;
  double rmse_m;
  std::string source;  // "sift" | "depth"
};

struct PickConfig {
  double suction_diameter_m = 0.020;
  Eigen::Vector3f box_dims{0.045f, 0.030f, 0.120f};  // extent along model X, Y, Z (m)
  double dedup_dist = 0.02;       // candidates with centres closer than this are the same box
  double max_tilt_deg = 30;       // max angle between face normal and the floor normal (camera -z when no floor)
  double occl_dist = 0.010;       // scene points higher than the face by this much inside the cup cylinder = occluded
  double flat_tol = 0.003;        // max RMS plane residual of scene points under the cup (m)
  int min_flat_points = 15;       // fewer points under the cup = face not really seen
  double overhang_frac = 0.03;    // max share of points seen through the face (6 mm in from its edges) > 6 mm behind it
  // Max share of points over the whole face (no inset: the box on top often rests on its last few mm) more than
  // occl_dist above it = another box lies across it, outside the cup. Live 2026-11-25: pinned 1.1-8.1 %, free <= 0.5 %.
  double cover_frac = 0.01;
  // m, lowest box corner this far under the floor = impossible pose. Live 2026-11-25: real boxes down to -18 mm
  // (pose error), phantom/standing poses -42..-92 mm.
  double max_below_floor = 0.025;
  double wall_margin_m = 0.03;    // min distance from the suction point to the ROI border
  double wall_norm_m = 0.05;      // wall distance that gets the full wall score
  // Highest box first (its top corner along `up`); boxes within height_tol of it count as equally high and the best
  // suction point among them (tilt, fitness, wall) wins. < 15 mm: a box with front/back up (30 mm) vs long_a/b up (45 mm).
  double height_tol = 0.010;
  double w_tilt = 1.0, w_fitness = 0.5, w_wall = 0.5;
  // Inside a band, scores this close tie and a fixed position order picks (smaller camera x; same column: smaller y),
  // so repeated detects of one scene choose the same box. Live 2026-11-26: ICP fitness of one box 0.76-0.91 between
  // frames = 0.08 of score, which alone flipped the pick 2/14. Side effect: tilt below ~25 deg (cos) no longer decides.
  double score_tol = 0.1;

  void check() const;  // throws std::invalid_argument
};

struct PickResult {
  int candidate;             // index into the input list
  Eigen::Vector3f point;     // suction point (m, camera frame)
  Eigen::Vector3f normal;    // unit, out of the box, towards the camera
  std::string face;          // model face name, log only
  double tilt_deg = 0, wall_dist_m = 0, score = 0;
  float top = 0;             // highest box corner along `up` (m); + the floor plane's d = height above the floor
  std::string reject;  // empty = valid; duplicate|below_floor|tilt|small_face|occluded|covered|overhang|few_points|not_flat|wall
};

// Face of a box pose whose outward normal points most towards the camera (-z); `axis` = model axis it is normal to.
struct TopFace {
  Eigen::Vector3f centre, normal;
  int axis;
};
TopFace topFace(const Eigen::Matrix4f & pose, const Eigen::Vector3f & box_dims);

// Merge, check and rank the candidates: valid ones first, highest box first (height_tol bands, inside a band by score,
// scores within score_tol: by position), then rejected in input order. result[0] with empty reject is the box to pick.
// bin = scene cloud (m, camera frame); K/roi = depth camera; floor = plane n.p + d = 0 (camera frame, n unit "up",
// towards the camera). Zero floor = unknown: up (height, tilt) = camera -z and no below_floor check. outline (convex, depth px, empty =
// none) = bin walls: wall_dist_m is the distance to the nearer of it and the roi border.
std::vector<PickResult> selectPicks(
  const std::vector<PickCandidate> & cands, const pcl::PointCloud<pcl::PointXYZ> & bin, const cv::Matx33d & K,
  const cv::Rect & roi, const PickConfig & cfg = {}, const Eigen::Vector4f & floor = Eigen::Vector4f::Zero(),
  const std::vector<cv::Point> & outline = {});

}  // namespace ar4_perception

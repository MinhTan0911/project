#pragma once
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace ar4_perception {

struct SiftConfig {
  cv::Rect roi;            // pixels in the full color frame; empty = whole frame; clamped to the frame
  // Bin outline inside roi (convex, full-frame colour px; empty = all of roi). SIFT keypoints and the depth bin
  // cloud are kept only inside it: a tilted camera sees the bin as a quad, the rectangle's corners lie outside.
  std::vector<cv::Point> roi_poly;
  double ratio = 0.75;     // Lowe ratio test
  int min_inliers = 20;    // > cross-face false matches seen between Coast templates (<= 12)
  std::map<std::string, int> face_min_inliers;  // per-face override of min_inliers (small end faces)
  // Faces whose template is resized (non-uniformly) to the "front" template size before SIFT; keypoints are
  // mapped back, so poses and shape checks still use the face's own size.
  std::vector<std::string> stretch_to_front;
  double ransac_px = 4.0;
  double clahe_clip = 2.0; // <= 0 disables CLAHE
  double upscale = 1.0;    // enlarge the ROI before SIFT (> 1 = more keypoints on small objects, slower)
  int bg_threshold = 25;   // max per-channel |Lab difference| to the empty-bin frame
  int bg_dilate_px = 7;    // grow the mask so box edges keep their descriptors
  // Shadow = darker than the background (L ratio in (min, max)) with the same color (|da|,|db| <= max_ab).
  double shadow_min_ratio = 0.4;
  double shadow_max_ratio = 0.95;  // <= shadow_min_ratio disables shadow removal
  int shadow_max_ab = 8;
  double min_area_px = 400.0;
  int max_objects = 1;     // detect up to this many boxes per frame
};

struct Detection {
  std::string face;
  std::array<cv::Point2f, 4> corners;  // template TL, TR, BR, BL in full-frame pixels
  cv::Point2f center;
  double angle_rad;                    // direction of the template's top edge (TL->TR) in the image
  double width_px, height_px;          // projected top and left edge lengths
  int inliers;
  std::vector<cv::Point2f> inlier_pts; // scene side of the RANSAC inliers, ROI pixels (debug view)
};

struct SiftResult {
  std::vector<Detection> detections;  // in the order found (not sorted: twin boxes split matches in round 1)
  cv::Mat roi_bgr;   // ROI with background painted black (debug view)
  cv::Mat mask;      // foreground mask in ROI coordinates
  int scene_keypoints = 0;
  std::vector<cv::KeyPoint> keypoints;  // scene keypoints, ROI pixels (debug view)
};

class SiftDetector {
public:
  // templates: (face name, BGR or gray image); throws if a template has no descriptors.
  SiftDetector(const std::vector<std::pair<std::string, cv::Mat>> & templates, const SiftConfig & config);
  // Empty-bin frame, same size as the frames passed to detect(); empty disables subtraction.
  void set_background(const cv::Mat & bgr);
  SiftResult detect(const cv::Mat & bgr) const;
  cv::Rect roi_for(const cv::Size & frame) const;
  const SiftConfig & config() const {return config_;}

private:
  struct Template {std::string face; cv::Size size; std::vector<cv::KeyPoint> kp; cv::Mat desc;
    cv::Ptr<cv::DescriptorMatcher> matcher;};  // over desc, built once
  cv::Mat gray(const cv::Mat & bgr) const;
  // Best face over all templates among the scene keypoints (ROI pixels) still `alive`; matches[t] = (scene keypoint,
  // template point) pairs of template t that passed the ratio test; tl = ROI offset in the frame.
  std::optional<Detection> best_face(const std::vector<cv::KeyPoint> & kp,
    const std::vector<std::vector<std::pair<int, cv::Point2f>>> & matches, const std::vector<char> & alive,
    const cv::Point2f & tl) const;
  std::vector<Template> templates_;
  SiftConfig config_;
  cv::Ptr<cv::SIFT> sift_;
  cv::Mat background_lab_;
};

}  // namespace ar4_perception

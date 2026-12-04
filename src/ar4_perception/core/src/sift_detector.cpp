#include "ar4_core/sift_detector.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ar4_perception {

SiftDetector::SiftDetector(const std::vector<std::pair<std::string, cv::Mat>> & templates,
  const SiftConfig & config) : config_(config), sift_(cv::SIFT::create()) {
  if (templates.empty()) throw std::invalid_argument("No SIFT templates");
  const auto front = std::find_if(templates.begin(), templates.end(), [](const auto & t) {return t.first == "front";});
  for (const auto & [face, image] : templates) {
    Template t{face, image.size(), {}, {}};
    const auto & s = config_.stretch_to_front;
    if (std::find(s.begin(), s.end(), face) != s.end()) {
      if (front == templates.end()) throw std::invalid_argument("stretch_to_front needs a 'front' template");
      cv::Mat big;
      cv::resize(image, big, front->second.size(), 0, 0, cv::INTER_CUBIC);
      sift_->detectAndCompute(gray(big), cv::noArray(), t.kp, t.desc);
      const float sx = float(image.cols) / big.cols, sy = float(image.rows) / big.rows;
      for (auto & k : t.kp) {k.pt.x *= sx; k.pt.y *= sy;}
    } else {
      sift_->detectAndCompute(gray(image), cv::noArray(), t.kp, t.desc);
    }
    if (t.kp.size() < 4) throw std::invalid_argument("Template '" + face + "' has too few SIFT keypoints");
    t.matcher = cv::BFMatcher::create(cv::NORM_L2);  // exact, and faster than FLANN here (~2000 x 600-1100 descriptors)
    t.matcher->add(std::vector<cv::Mat>{t.desc});
    t.matcher->train();
    templates_.push_back(std::move(t));
  }
}

cv::Mat SiftDetector::gray(const cv::Mat & bgr) const {
  cv::Mat g;
  if (bgr.channels() == 1) g = bgr.clone(); else cv::cvtColor(bgr, g, cv::COLOR_BGR2GRAY);
  if (config_.clahe_clip > 0) cv::createCLAHE(config_.clahe_clip, {8, 8})->apply(g, g);
  return g;
}

cv::Rect SiftDetector::roi_for(const cv::Size & frame) const {
  const cv::Rect all({0, 0}, frame);
  return config_.roi.area() > 0 ? config_.roi & all : all;
}

void SiftDetector::set_background(const cv::Mat & bgr) {
  background_lab_.release();
  if (!bgr.empty()) cv::cvtColor(bgr, background_lab_, cv::COLOR_BGR2Lab);
}

SiftResult SiftDetector::detect(const cv::Mat & bgr) const {
  SiftResult r;
  // Cut ROI.
  const cv::Rect roi = roi_for(bgr.size());
  if (roi.area() == 0) return r;
  const cv::Mat crop = bgr(roi);

  // Pre-processing: background subtraction against the empty-bin frame -> foreground mask; gray + CLAHE below.
  r.mask = cv::Mat(crop.size(), CV_8U, cv::Scalar(255));
  if (!background_lab_.empty()) {
    if (background_lab_.size() != bgr.size()) throw std::invalid_argument("Background size differs from frame");
    cv::Mat lab, diff, channels[3];
    cv::cvtColor(crop, lab, cv::COLOR_BGR2Lab);
    cv::absdiff(lab, background_lab_(roi), diff);
    cv::split(diff, channels);
    cv::max(channels[0], channels[1], diff); cv::max(diff, channels[2], diff);
    cv::threshold(diff, r.mask, config_.bg_threshold, 255, cv::THRESH_BINARY);
    if (config_.shadow_max_ratio > config_.shadow_min_ratio) {
      cv::Mat l, l_bg, ratio, ab;
      cv::extractChannel(lab, l, 0); cv::extractChannel(background_lab_(roi), l_bg, 0);
      l.convertTo(l, CV_32F, 1, 1); l_bg.convertTo(l_bg, CV_32F, 1, 1);  // +1 avoids division by zero
      cv::divide(l, l_bg, ratio);
      cv::max(channels[1], channels[2], ab);
      const cv::Mat shadow = (ratio > config_.shadow_min_ratio) & (ratio < config_.shadow_max_ratio) &
        (ab <= config_.shadow_max_ab);
      r.mask.setTo(0, shadow);
    }
    const auto k = cv::getStructuringElement(cv::MORPH_ELLIPSE, {5, 5});
    cv::morphologyEx(r.mask, r.mask, cv::MORPH_OPEN, k);
    cv::morphologyEx(r.mask, r.mask, cv::MORPH_CLOSE, k);
    if (config_.bg_dilate_px > 0) {
      const int d = 2 * config_.bg_dilate_px + 1;
      cv::dilate(r.mask, r.mask, cv::getStructuringElement(cv::MORPH_ELLIPSE, {d, d}));
    }
  }
  if (!config_.roi_poly.empty()) {  // bin outline: drop the rectangle's corners outside it
    cv::Mat inside = cv::Mat::zeros(crop.size(), CV_8U);
    std::vector<cv::Point> p;
    for (const auto & q : config_.roi_poly) p.push_back(q - roi.tl());
    cv::fillConvexPoly(inside, p, 255);
    r.mask &= inside;
  }
  r.roi_bgr = cv::Mat::zeros(crop.size(), crop.type());
  crop.copyTo(r.roi_bgr, r.mask);

  // Detection. Mask instead of the blacked image: the artificial black border would create fake keypoints.
  std::vector<cv::KeyPoint> kp; cv::Mat desc;
  if (config_.upscale > 1.0) {
    // Small box in the frame -> too few keypoints; detect on an enlarged ROI, then map back to ROI pixels.
    cv::Mat g, m;
    cv::resize(gray(crop), g, {}, config_.upscale, config_.upscale, cv::INTER_CUBIC);
    cv::resize(r.mask, m, g.size(), 0, 0, cv::INTER_NEAREST);
    sift_->detectAndCompute(g, m, kp, desc);
    for (auto & k : kp) {k.pt *= 1.0 / config_.upscale; k.size /= config_.upscale;}
  } else {
    sift_->detectAndCompute(gray(crop), r.mask, kp, desc);
  }
  r.scene_keypoints = static_cast<int>(kp.size());
  r.keypoints = kp;
  if (kp.size() < 4) return r;

  // Scene -> template: the ratio test then asks "unique in the template", so identical boxes in the bin do not cancel
  // each other (template -> scene: 0-1 of 3-4 boxes found, live 2026-12-04); RANSAC keeps one box. Matched once: a
  // scene keypoint's nearest template features do not depend on which other keypoints are left.
  std::vector<std::vector<std::pair<int, cv::Point2f>>> matches(templates_.size());
  for (size_t t = 0; t < templates_.size(); ++t) {
    std::vector<std::vector<cv::DMatch>> knn;
    templates_[t].matcher->knnMatch(desc, knn, 2);
    for (const auto & m : knn) {
      if (m.size() == 2 && m[0].distance < config_.ratio * m[1].distance) {
        matches[t].emplace_back(m[0].queryIdx, templates_[t].kp[m[0].trainIdx].pt);
      }
    }
  }

  // Several boxes: take the best one, drop its keypoints, search again on what is left.
  std::vector<char> alive(kp.size(), 1);
  size_t n_alive = kp.size();
  while (static_cast<int>(r.detections.size()) < config_.max_objects && n_alive >= 4) {
    const auto d = best_face(kp, matches, alive, cv::Point2f(roi.tl()));
    if (!d) break;
    r.detections.push_back(*d);
    std::vector<cv::Point2f> quad;
    for (const auto & p : d->corners) quad.push_back(p - cv::Point2f(roi.tl()));
    // shortcut: margin = 30% of the shorter edge also drops the box's side faces; tune if boxes touch.
    const double margin = 0.3 * std::min(d->width_px, d->height_px);
    for (size_t i = 0; i < kp.size(); ++i) {
      if (alive[i] && cv::pointPolygonTest(quad, kp[i].pt, true) >= -margin) {alive[i] = 0; --n_alive;}
    }
  }
  return r;
}

std::optional<Detection> SiftDetector::best_face(const std::vector<cv::KeyPoint> & kp,
  const std::vector<std::vector<std::pair<int, cv::Point2f>>> & matches, const std::vector<char> & alive,
  const cv::Point2f & tl) const {
  std::optional<Detection> best;
  for (size_t ti = 0; ti < templates_.size(); ++ti) {
    const auto & t = templates_[ti];
    std::vector<cv::Point2f> src, dst;
    for (const auto & [i, tp] : matches[ti]) {
      if (alive[i]) {src.push_back(tp); dst.push_back(kp[i].pt);}
    }
    const auto own = config_.face_min_inliers.find(t.face);
    const int min_inliers = own != config_.face_min_inliers.end() ? own->second : config_.min_inliers;
    if (static_cast<int>(src.size()) < std::max(4, min_inliers)) continue;
    std::vector<uchar> inlier_mask;
    const cv::Mat H = cv::findHomography(src, dst, cv::RANSAC, config_.ransac_px, inlier_mask);
    if (H.empty()) continue;
    const int inliers = cv::countNonZero(inlier_mask);
    if (inliers < min_inliers || (best && inliers <= best->inliers)) continue;

    const float w = t.size.width, h = t.size.height;
    std::vector<cv::Point2f> quad, c{{w / 2, h / 2}};
    cv::perspectiveTransform(std::vector<cv::Point2f>{{0, 0}, {w, 0}, {w, h}, {0, h}}, quad, H);
    cv::perspectiveTransform(c, c, H);
    if (!cv::isContourConvex(quad) || cv::contourArea(quad) < config_.min_area_px) continue;
    // Reject strongly sheared fits: a box face seen from above keeps roughly its aspect ratio.
    const double top = cv::norm(quad[1] - quad[0]), left = cv::norm(quad[3] - quad[0]);
    const double aspect = (top / left) / (w / h);
    if (aspect < 0.5 || aspect > 2.0) continue;

    Detection d{t.face, {}, c[0] + tl,
      std::atan2(quad[1].y - quad[0].y, quad[1].x - quad[0].x), top, left, inliers, {}};
    for (int i = 0; i < 4; ++i) d.corners[i] = quad[i] + tl;
    for (size_t i = 0; i < dst.size(); ++i) if (inlier_mask[i]) d.inlier_pts.push_back(dst[i]);
    best = d;
  }
  return best;
}

}  // namespace ar4_perception

#include "ar4_perception/sift_detector.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <algorithm>
#include <chrono>

using sensor_msgs::msg::Image;
using vision_msgs::msg::Detection2DArray;

class SiftDetectorNode : public rclcpp::Node {
public:
  SiftDetectorNode() : Node("sift_detector") {
    rcl_interfaces::msg::ParameterDescriptor d; d.read_only = true;
    ar4_perception::SiftConfig c;
    const auto roi = declare_parameter("roi_px", std::vector<int64_t>{0, 0, 0, 0}, d);
    if (roi.size() != 4) throw std::invalid_argument("roi_px needs [x, y, w, h]");
    c.roi = cv::Rect(roi[0], roi[1], roi[2], roi[3]);
    c.ratio = declare_parameter("ratio", c.ratio, d);
    c.min_inliers = declare_parameter("min_inliers", c.min_inliers, d);
    c.ransac_px = declare_parameter("ransac_px", c.ransac_px, d);
    c.clahe_clip = declare_parameter("clahe_clip", c.clahe_clip, d);
    c.upscale = declare_parameter("upscale", c.upscale, d);
    c.bg_threshold = declare_parameter("bg_threshold", c.bg_threshold, d);
    c.bg_dilate_px = declare_parameter("bg_dilate_px", c.bg_dilate_px, d);
    c.shadow_min_ratio = declare_parameter("shadow_min_ratio", c.shadow_min_ratio, d);
    c.shadow_max_ratio = declare_parameter("shadow_max_ratio", c.shadow_max_ratio, d);
    c.shadow_max_ab = declare_parameter("shadow_max_ab", c.shadow_max_ab, d);
    c.min_area_px = declare_parameter("min_area_px", c.min_area_px, d);
    c.max_objects = declare_parameter("max_objects", c.max_objects, d);
    const auto dir = declare_parameter("template_dir", std::string(""), d);
    const auto faces = declare_parameter("faces", std::vector<std::string>{"front"}, d);
    const auto bg = declare_parameter("background_path", std::string(""), d);
    // Parallel to faces; empty = min_inliers for every face.
    const auto own = declare_parameter("face_min_inliers", std::vector<int64_t>{}, d);
    if (!own.empty() && own.size() != faces.size()) throw std::invalid_argument("face_min_inliers needs one value per face");
    for (size_t i = 0; i < own.size(); ++i) c.face_min_inliers[faces[i]] = static_cast<int>(own[i]);
    c.stretch_to_front = declare_parameter("stretch_to_front", std::vector<std::string>{}, d);

    std::vector<std::pair<std::string, cv::Mat>> templates;
    for (const auto & f : faces) {
      const auto path = dir + "/" + f + ".png";
      cv::Mat img = cv::imread(path);
      if (img.empty()) throw std::invalid_argument("Cannot read template " + path);
      templates.emplace_back(f, img);
    }
    detector_ = std::make_unique<ar4_perception::SiftDetector>(templates, c);
    if (!bg.empty()) {
      cv::Mat img = cv::imread(bg);
      if (img.empty()) throw std::invalid_argument("Cannot read background " + bg);
      detector_->set_background(img);
    }
    RCLCPP_INFO(get_logger(), "%zu templates, background subtraction %s", templates.size(), bg.empty() ? "off" : "on");

    pub_ = create_publisher<Detection2DArray>("/perception/sift_detections", 10);
    // Reliable so rqt_image_view / RViz defaults receive it.
    debug_ = create_publisher<Image>("/perception/sift_debug", rclcpp::SensorDataQoS().keep_last(1).reliable());
    sub_ = create_subscription<Image>("/camera/rgb/image_raw", rclcpp::SensorDataQoS().keep_last(1),
      [this](Image::ConstSharedPtr msg) {on_image(msg);});
  }

private:
  // Obtain frame -> detector (ROI, pre-processing, detection) -> publish. PPF is the next stage.
  void on_image(const Image::ConstSharedPtr & msg) {
    const auto start = std::chrono::steady_clock::now();
    ar4_perception::SiftResult r;
    try {r = detector_->detect(cv_bridge::toCvShare(msg, "bgr8")->image);}
    catch (const std::exception & e) {RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what()); return;}
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

    Detection2DArray out; out.header = msg->header;
    for (const auto & d : r.detections) {
      vision_msgs::msg::Detection2D det; det.header = msg->header;
      det.bbox.center.position.x = d.center.x; det.bbox.center.position.y = d.center.y;
      det.bbox.center.theta = d.angle_rad; det.bbox.size_x = d.width_px; det.bbox.size_y = d.height_px;
      vision_msgs::msg::ObjectHypothesisWithPose h;
      h.hypothesis.class_id = d.face; h.hypothesis.score = d.inliers;  // score = RANSAC inlier count
      det.results.push_back(h); out.detections.push_back(det);
    }
    pub_->publish(out);
    std::string status = r.detections.empty() ? "no detection" : "";
    for (const auto & d : r.detections) {
      status += (status.empty() ? "" : ", ") + d.face + " inliers=" + std::to_string(d.inliers);
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%.1f ms, %d scene kp, %s", ms, r.scene_keypoints,
      status.c_str());

    if (debug_->get_subscription_count() == 0 || r.roi_bgr.empty()) return;
    cv::Mat view = r.roi_bgr;
    // Yellow = every scene keypoint (size + orientation), dots = inliers of each detected box.
    cv::drawKeypoints(view, r.keypoints, view, {0, 255, 255},
      cv::DrawMatchesFlags::DRAW_OVER_OUTIMG | cv::DrawMatchesFlags::DRAW_RICH_KEYPOINTS);
    const auto tl = cv::Point2f(detector_->roi_for({static_cast<int>(msg->width), static_cast<int>(msg->height)}).tl());
    const cv::Scalar colors[] = {{0, 255, 0}, {255, 0, 255}, {255, 128, 0}};  // green, magenta, blue per object
    for (size_t i = 0; i < r.detections.size(); ++i) {
      const auto & d = r.detections[i];
      const auto & col = colors[i % 3];
      for (const auto & p : d.inlier_pts) cv::circle(view, p, 3, col, cv::FILLED);
      std::vector<cv::Point> q;
      for (const auto & p : d.corners) q.emplace_back(p - tl);
      cv::polylines(view, q, true, col, 2);
      cv::line(view, q[0], q[1], {0, 0, 255}, 2);  // template top edge
      cv::putText(view, "#" + std::to_string(i + 1) + " " + d.face + " " + std::to_string(d.inliers),
        *std::min_element(q.begin(), q.end(), [](auto a, auto b) {return a.y < b.y;}) + cv::Point(-20, -6), cv::FONT_HERSHEY_SIMPLEX, 0.6, col, 2);
    }
    debug_->publish(*cv_bridge::CvImage(msg->header, "bgr8", view).toImageMsg());
  }
  std::unique_ptr<ar4_perception::SiftDetector> detector_;
  rclcpp::Publisher<Detection2DArray>::SharedPtr pub_;
  rclcpp::Publisher<Image>::SharedPtr debug_;
  rclcpp::Subscription<Image>::SharedPtr sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try {rclcpp::spin(std::make_shared<SiftDetectorNode>());}
  catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("sift_detector"), "%s", e.what()); rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}

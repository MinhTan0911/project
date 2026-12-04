#include "ar4_core/depth_cloud.hpp"
#include "ar4_core/model_prep.hpp"
#include "ar4_core/pipeline.hpp"
#include "ar4_core/ppf_pose.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/console/print.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <algorithm>
#include <cstdlib>
#include <limits>

using geometry_msgs::msg::PoseArray;
using geometry_msgs::msg::PoseStamped;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using std_srvs::srv::Trigger;
namespace ap = ar4_perception;

namespace {
geometry_msgs::msg::Pose toPose(const Eigen::Matrix3f & R, const Eigen::Vector3f & t) {
  geometry_msgs::msg::Pose p;
  p.position.x = t.x(); p.position.y = t.y(); p.position.z = t.z();
  const Eigen::Quaternionf q(R);
  p.orientation.x = q.x(); p.orientation.y = q.y(); p.orientation.z = q.z(); p.orientation.w = q.w();
  return p;
}

// Per-pixel median over frames, ignoring 0 (no depth). Astra depth flickers by a few mm frame to frame.
cv::Mat medianDepth(const std::vector<cv::Mat> & frames) {
  cv::Mat out(frames[0].size(), CV_16UC1);
  std::vector<uint16_t> v;
  for (int y = 0; y < out.rows; ++y) {
    for (int x = 0; x < out.cols; ++x) {
      v.clear();
      for (const auto & f : frames) {
        if (const uint16_t d = f.at<uint16_t>(y, x)) v.push_back(d);
      }
      // A pixel valid in under half the frames is noise at an edge: drop it.
      if (v.size() * 2 <= frames.size()) { out.at<uint16_t>(y, x) = 0; continue; }
      std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
      out.at<uint16_t>(y, x) = v[v.size() / 2];
    }
  }
  return out;
}
}  // namespace

class PipelineNode : public rclcpp::Node {
public:
  PipelineNode() : Node("ar4_pipeline") {
    rcl_interfaces::msg::ParameterDescriptor ro; ro.read_only = true;
    // --- SIFT: cùng tên tham số với sift_detector_node (khác: max_objects mặc định 8, có roi_poly_px, không có stretch_to_front) ---
    ap::SiftConfig c;
    const auto roi = declare_parameter("roi_px", std::vector<int64_t>{0, 0, 0, 0}, ro);
    if (roi.size() != 4) throw std::invalid_argument("roi_px needs [x, y, w, h]");
    c.roi = cv::Rect(roi[0], roi[1], roi[2], roi[3]);
    const auto poly = declare_parameter("roi_poly_px", std::vector<int64_t>{}, ro);
    if (!poly.empty()) {  // bin outline [u0, v0, u1, v1, ...]: its convex hull, and roi_px becomes its bounding box
      if (poly.size() < 6 || poly.size() % 2) throw std::invalid_argument("roi_poly_px needs [u0, v0, u1, v1, ...], >= 3 points");
      std::vector<cv::Point> pts;
      for (size_t i = 0; i < poly.size(); i += 2) pts.emplace_back(static_cast<int>(poly[i]), static_cast<int>(poly[i + 1]));
      cv::convexHull(pts, c.roi_poly);
      c.roi = cv::boundingRect(c.roi_poly);
    }
    c.ratio = declare_parameter("ratio", c.ratio, ro);
    c.min_inliers = declare_parameter("min_inliers", c.min_inliers, ro);
    c.ransac_px = declare_parameter("ransac_px", c.ransac_px, ro);
    c.clahe_clip = declare_parameter("clahe_clip", c.clahe_clip, ro);
    c.upscale = declare_parameter("upscale", c.upscale, ro);
    c.bg_threshold = declare_parameter("bg_threshold", c.bg_threshold, ro);
    c.bg_dilate_px = declare_parameter("bg_dilate_px", c.bg_dilate_px, ro);
    c.shadow_min_ratio = declare_parameter("shadow_min_ratio", c.shadow_min_ratio, ro);
    c.shadow_max_ratio = declare_parameter("shadow_max_ratio", c.shadow_max_ratio, ro);
    c.shadow_max_ab = declare_parameter("shadow_max_ab", c.shadow_max_ab, ro);
    c.min_area_px = declare_parameter("min_area_px", c.min_area_px, ro);
    c.max_objects = declare_parameter("max_objects", 8, ro);
    const auto dir = declare_parameter("template_dir", std::string(""), ro);
    const auto faces = declare_parameter("faces", std::vector<std::string>{"front"}, ro);
    const auto own = declare_parameter("face_min_inliers", std::vector<int64_t>{}, ro);
    if (!own.empty() && own.size() != faces.size()) throw std::invalid_argument("face_min_inliers needs one value per face");
    for (size_t i = 0; i < own.size(); ++i) c.face_min_inliers[faces[i]] = static_cast<int>(own[i]);
    std::vector<std::pair<std::string, cv::Mat>> templates;
    for (const auto & f : faces) {
      // runPipeline skips a detection whose face is unknown, so a typo here would look like "no detections".
      if (!cfg_.init.faces.count(f)) throw std::invalid_argument("faces: '" + f + "' has no entry in the face table");
      cv::Mat img = cv::imread(dir + "/" + f + ".png");
      if (img.empty()) throw std::invalid_argument("Cannot read template " + dir + "/" + f + ".png");
      templates.emplace_back(f, img);
    }
    sift_ = std::make_unique<ap::SiftDetector>(templates, c);
    const auto bg = declare_parameter("background_path", std::string(""), ro);
    if (!bg.empty()) {
      bg_raw_ = cv::imread(bg);  // raw colour frame: undistorted like the live frames on the first frame (needs D)
      if (bg_raw_.empty()) throw std::invalid_argument("Cannot read background " + bg);
    }

    // --- Model, pipeline ---
    const auto ply = declare_parameter("model_ply", std::string(""), ro);
    model_ = ap::prepareModel(ply);
    const auto z = declare_parameter("z_range_m", std::vector<double>{0.3, 1.2}, ro);
    if (z.size() != 2 || !(z[0] < z[1])) throw std::invalid_argument("z_range_m needs [min, max]");
    z_range_ = {z[0], z[1]};
    depth_shift_px_ = declare_parameter("depth_shift_px", 0, ro);
    if (std::abs(depth_shift_px_) > 50) throw std::invalid_argument("depth_shift_px: more than 50 px is not a registration error");
    const auto dc = declare_parameter("depth_correction", std::vector<double>{0, 0, 0}, ro);
    if (dc.size() != 3) throw std::invalid_argument("depth_correction needs [a, b, c]");
    depth_correction_ = {dc[0], dc[1], dc[2]};
    cfg_.pick.suction_diameter_m = declare_parameter("suction_diameter_m", cfg_.pick.suction_diameter_m, ro);
    crop_frame_ = declare_parameter("bin_crop_frame", std::string("world"), ro);
    const auto bc = declare_parameter("bin_crop_m", std::vector<double>{}, ro);
    if (!bc.empty()) {
      if (bc.size() != 6) throw std::invalid_argument("bin_crop_m needs [x_min, y_min, z_min, x_max, y_max, z_max]");
      cfg_.crop_lo = Eigen::Vector3d(bc[0], bc[1], bc[2]).cast<float>();
      cfg_.crop_hi = Eigen::Vector3d(bc[3], bc[4], bc[5]).cast<float>();
      cfg_.crop_from_cam = Eigen::Affine3f::Identity();  // per frame from TF; set here so check() validates lo < hi
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }
    // Bin floor height in bin_crop_frame (z up): checks the depth branch's floor plane. NaN = off; needs bin_crop_m (TF).
    floor_z_ = declare_parameter("bin_floor_z_m", std::numeric_limits<double>::quiet_NaN(), ro);
    if (std::isfinite(floor_z_) && !tf_buffer_) throw std::invalid_argument("bin_floor_z_m needs bin_crop_m (same TF)");
    if (std::isfinite(floor_z_)) cfg_.depth.expected_floor = Eigen::Vector4f(0, 0, -1, 1);  // per frame; placeholder for check()
    cfg_.check();
    if (declare_parameter("ppf_enable", false, ro)) ppf_ = std::make_unique<ap::PpfMatcher>(ply);
    pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);  // ICP "not enough correspondences" là bình thường

    // continuous: run on every frame (debugging). false: only on ~/detect, over detect_frames depth frames (median).
    continuous_ = declare_parameter("continuous", false, ro);
    detect_frames_ = declare_parameter("detect_frames", 5, ro);
    if (detect_frames_ < 1) throw std::invalid_argument("detect_frames must be >= 1");
    const double timeout_s = declare_parameter("detect_timeout_s", 3.0, ro);
    if (!(timeout_s > 0)) throw std::invalid_argument("detect_timeout_s must be > 0");
    detect_timeout_ = rclcpp::Duration::from_seconds(timeout_s);
    // No synced frames (camera down, bad remap, stamps outside sync_slop_s) must not leave ~/detect hanging.
    timeout_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] {
      if (!pending_ || steady_.now() - pending_since_ < detect_timeout_) return;
      Trigger::Response res; res.success = false;
      res.message = "timeout: " + std::to_string(frames_.size()) + "/" + std::to_string(detect_frames_) + " synced frames";
      detect_srv_->send_response(*pending_, res);
      pending_.reset();
      frames_.clear();
    });
    detect_srv_ = create_service<Trigger>("~/detect",
      [this](std::shared_ptr<rmw_request_id_t> h, std::shared_ptr<Trigger::Request>) {
        if (pending_) {  // one request at a time; answer the newcomer now
          Trigger::Response busy; busy.success = false; busy.message = "busy";
          detect_srv_->send_response(*h, busy);
          return;
        }
        pending_ = h;
        pending_since_ = steady_.now();
        frames_.clear();
      });

    // --- Pub / sub ---
    pick_pub_ = create_publisher<PoseStamped>("~/pick_pose", 10);
    poses_pub_ = create_publisher<PoseArray>("~/poses", 10);
    debug_pub_ = create_publisher<Image>("~/debug_image", rclcpp::SensorDataQoS().keep_last(1).reliable());
    const auto qos = rmw_qos_profile_sensor_data;
    color_.subscribe(this, "color/image_raw", qos);
    depth_.subscribe(this, "depth/image_raw", qos);
    cinfo_.subscribe(this, "color/camera_info", qos);
    dinfo_.subscribe(this, "depth/camera_info", qos);
    sync_ = std::make_shared<Sync>(Policy(10), color_, depth_, cinfo_, dinfo_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(declare_parameter("sync_slop_s", 0.03, ro)));
    sync_->registerCallback(std::bind(&PipelineNode::onFrame, this, std::placeholders::_1, std::placeholders::_2,
                                      std::placeholders::_3, std::placeholders::_4));
    RCLCPP_INFO(get_logger(), "roi [%d %d %d %d], outline %zu pts", c.roi.x, c.roi.y, c.roi.width, c.roi.height, c.roi_poly.size());
    RCLCPP_INFO(get_logger(), "%zu templates, model %zu pts, PPF %s, depth shift %d px, depth correction [%g %g %g], %s", templates.size(),
                model_.size(), ppf_ ? "on" : "off", depth_shift_px_, depth_correction_[0], depth_correction_[1], depth_correction_[2], continuous_ ? "continuous" : ("on ~/detect, median of " + std::to_string(detect_frames_) + " frames").c_str());
    if (tf_buffer_) {
      RCLCPP_INFO(get_logger(), "bin crop in %s: x [%.3f %.3f] y [%.3f %.3f] z [%.3f %.3f] m", crop_frame_.c_str(),
                  cfg_.crop_lo.x(), cfg_.crop_hi.x(), cfg_.crop_lo.y(), cfg_.crop_hi.y(), cfg_.crop_lo.z(), cfg_.crop_hi.z());
      if (std::isfinite(floor_z_)) {
        RCLCPP_INFO(get_logger(), "floor check: z %.3f m in %s, within %.1f deg / %.0f mm", floor_z_, crop_frame_.c_str(),
                    cfg_.depth.floor_check_deg, cfg_.depth.floor_check_m * 1000);
      }
    } else {
      RCLCPP_INFO(get_logger(), "bin crop off");
    }
  }

private:
  using Policy = message_filters::sync_policies::ApproximateTime<Image, Image, CameraInfo, CameraInfo>;
  using Sync = message_filters::Synchronizer<Policy>;

  void onFrame(const Image::ConstSharedPtr & cm, const Image::ConstSharedPtr & dm,
               const CameraInfo::ConstSharedPtr & ci, const CameraInfo::ConstSharedPtr & di) {
    try {
      cv::Mat color = cv_bridge::toCvShare(cm, "bgr8")->image;
      cv::Mat depth = cv_bridge::toCvCopy(dm)->image;  // correctDepth writes in place: never into the shared message
      if (dm->encoding == "32FC1") depth.convertTo(depth, CV_16UC1, 1000.0);  // m -> mm
      else if (depth.type() != CV_16UC1) throw std::runtime_error("unsupported depth encoding " + dm->encoding);
      const cv::Matx33d Kc(ci->k.data()), Kd(di->k.data());
      // With depth_registration the driver's depth camera_info K is NaN: remap depth/camera_info to the colour one.
      if (!std::isfinite(Kc(0, 0)) || !std::isfinite(Kd(0, 0))) throw std::runtime_error("camera_info K is not finite");
      if (color.size() != depth.size()) throw std::runtime_error("depth must be registered to colour (same size)");
      if (!continuous_) {
        if (!pending_) return;
        frames_.push_back(depth);  // own buffer already (toCvCopy / convertTo)
        if (static_cast<int64_t>(frames_.size()) < detect_frames_) return;
        depth = medianDepth(frames_);
        frames_.clear();
      }
      // Depth was registered to the raw colour grid: fix its offset there, then undistort both with the colour D.
      if (!bg_raw_.empty()) {  // same undistortion as the live colour, else background subtraction is misaligned
        cv::Mat none = cv::Mat::zeros(bg_raw_.size(), CV_16UC1);
        ap::alignFrames(bg_raw_, none, Kc, ci->d, 0);
        sift_->set_background(bg_raw_);
        bg_raw_.release();
      }
      ap::alignFrames(color, depth, Kc, ci->d, depth_shift_px_);
      ap::correctDepth(depth, Kc, depth_correction_);
      if (tf_buffer_) {  // a configured crop that cannot be applied fails the call rather than letting the rim back in
        geometry_msgs::msg::TransformStamped tf;
        try {
          tf = tf_buffer_->lookupTransform(crop_frame_, cm->header.frame_id, tf2::TimePointZero);
        } catch (const tf2::TransformException & e) {
          throw std::runtime_error("bin crop: no TF " + crop_frame_ + " <- " + cm->header.frame_id + ": " + e.what());
        }
        const auto & q = tf.transform.rotation;
        const auto & t = tf.transform.translation;
        cfg_.crop_from_cam = Eigen::Translation3f(t.x, t.y, t.z) * Eigen::Quaternionf(q.w, q.x, q.y, q.z);
        if (std::isfinite(floor_z_)) cfg_.depth.expected_floor = ap::floorInCamera(*cfg_.crop_from_cam, static_cast<float>(floor_z_));
      }
      const auto r = ap::runPipeline(color, depth, Kc, Kd, 0.001, z_range_, model_, *sift_, cfg_, ppf_.get());

      PoseArray all; all.header = cm->header;
      for (const auto & p : r.picks) {
        if (p.reject == "duplicate") continue;
        const auto & T = r.poses[p.candidate].pose;
        all.poses.push_back(toPose(T.topLeftCorner(3, 3), T.topRightCorner(3, 1)));
      }
      poses_pub_->publish(all);

      const auto best = std::find_if(r.picks.begin(), r.picks.end(), [](const ap::PickResult & p) { return p.reject.empty(); });
      std::string reply = "no pick";
      if (best != r.picks.end()) {
        // Quy ước: z = hướng tiếp cận (ngược normal mặt hộp), x = trục dài hộp chiếu lên mặt. Xác nhận lại ở issue 11.
        const Eigen::Matrix3f Rb = r.poses[best->candidate].pose.topLeftCorner(3, 3);
        const Eigen::Vector3f zt = -best->normal.normalized();
        Eigen::Vector3f xt = Rb.col(2) - Rb.col(2).dot(zt) * zt;
        if (xt.norm() < 1e-3f) xt = zt.unitOrthogonal();
        xt.normalize();
        Eigen::Matrix3f R;
        R << xt, zt.cross(xt), zt;
        PoseStamped ps; ps.header = cm->header; ps.pose = toPose(R, best->point);
        pick_pub_->publish(ps);
        char buf[96];
        std::snprintf(buf, sizeof buf, "pick %.4f %.4f %.4f (%s)", best->point.x(), best->point.y(), best->point.z(),
                      cm->header.frame_id.c_str());
        reply = buf;
      }
      std::string t;
      for (const auto & [n, ms] : r.timings_ms) t += n + " " + std::to_string(static_cast<int>(ms)) + " ms  ";
      std::string src;
      for (const auto & p : r.poses) {
        char buf[48];
        std::snprintf(buf, sizeof buf, " %s(%.2f,%.1fmm)", p.source.c_str(), p.fitness, p.rmse_m * 1000);
        src += buf;
      }
      for (const auto & line : ap::describePicks(r)) t += "\n  " + line;  // numbered as in ~/debug_image
      const auto pose_lines = ap::describePoses(r, cfg_.crop_from_cam, cfg_.crop_from_cam ? crop_frame_ : "cam");
      for (const auto & line : pose_lines) t += "\n  " + line;
      // Only the per-frame (continuous) mode needs throttling; every ~/detect call is logged.
      if (continuous_) RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%zu det, %zu poses:%s | %s", r.detections.size(), r.poses.size(), src.c_str(), t.c_str());
      else RCLCPP_INFO(get_logger(), "%zu det, %zu poses:%s | %s", r.detections.size(), r.poses.size(), src.c_str(), t.c_str());

      if (debug_pub_->get_subscription_count() > 0) {
        cv::Mat dbg = ap::drawPipelineDebug(color, Kc, r, cfg_.init.box_dims, pose_lines);
        const auto & sc = sift_->config();  // ROI (magenta): the bin outline, or the rectangle when no outline is set
        if (!sc.roi_poly.empty()) cv::polylines(dbg, std::vector<std::vector<cv::Point>>{sc.roi_poly}, true, cv::Scalar(255, 0, 255), 1, cv::LINE_AA);
        else cv::rectangle(dbg, sc.roi, cv::Scalar(255, 0, 255), 1);
        debug_pub_->publish(*cv_bridge::CvImage(cm->header, "bgr8", dbg).toImageMsg());
      }
      if (pending_) {
        Trigger::Response res;
        res.success = best != r.picks.end();
        res.message = reply + ", " + std::to_string(r.poses.size()) + " poses, " +
                      std::to_string(static_cast<int>(r.timings_ms.back().second)) + " ms";
        detect_srv_->send_response(*pending_, res);
        pending_.reset();
      }
    } catch (const std::exception & e) {
      // A failed ~/detect call is always logged; per-frame errors (bad K/encoding, also while idle) are throttled.
      if (pending_) RCLCPP_ERROR(get_logger(), "%s", e.what());
      else RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what());
      if (pending_) {  // never leave the caller hanging
        Trigger::Response res; res.success = false; res.message = e.what();
        detect_srv_->send_response(*pending_, res);
        pending_.reset();
        frames_.clear();
      }
    }
  }

  std::unique_ptr<ap::SiftDetector> sift_;
  std::unique_ptr<ap::PpfMatcher> ppf_;
  pcl::PointCloud<pcl::PointNormal> model_;
  ap::PipelineConfig cfg_;
  std::array<double, 2> z_range_{0.3, 1.2};
  message_filters::Subscriber<Image> color_, depth_;
  message_filters::Subscriber<CameraInfo> cinfo_, dinfo_;
  std::shared_ptr<Sync> sync_;
  rclcpp::Publisher<PoseStamped>::SharedPtr pick_pub_;
  rclcpp::Publisher<PoseArray>::SharedPtr poses_pub_;
  rclcpp::Publisher<Image>::SharedPtr debug_pub_;
  rclcpp::Service<Trigger>::SharedPtr detect_srv_;
  std::shared_ptr<rmw_request_id_t> pending_;  // open ~/detect request
  rclcpp::Clock steady_{RCL_STEADY_TIME};  // ~/detect timeout: also runs with use_sim_time and no /clock
  rclcpp::Time pending_since_{0, 0, RCL_STEADY_TIME};
  cv::Mat bg_raw_;  // background_path until the first frame undistorts it
  rclcpp::Duration detect_timeout_{0, 0};
  rclcpp::TimerBase::SharedPtr timeout_timer_;
  std::vector<cv::Mat> frames_;
  bool continuous_ = false;
  int64_t detect_frames_ = 5;
  int depth_shift_px_ = 0;
  std::array<double, 3> depth_correction_{0, 0, 0};
  std::string crop_frame_;
  double floor_z_ = std::numeric_limits<double>::quiet_NaN();
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;  // only with bin_crop_m
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<PipelineNode>()); }
  catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("ar4_pipeline"), "%s", e.what()); rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown();
  return 0;
}

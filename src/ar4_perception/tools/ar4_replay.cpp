// ar4_replay <dir> <model.ply>: replays recorded frames the way pipeline_node does (alignFrames + correctDepth with the
// node's parameters, bin crop + expected floor from TF). <dir> holds color.png (raw colour), depth_w*.png (raw depth,
// already the node's 5-frame median) and replay.json (node parameters + T_crop = crop frame <- colour optical frame,
// written by tools/replay_prep.py). Writes result_w*.json (poses in camera frame), debug_w*.png and aligned_w*.png
// (depth after alignFrames + correctDepth) next to them.
#include "ar4_core/depth_cloud.hpp"
#include "ar4_core/model_prep.hpp"
#include "ar4_core/pipeline.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/console/print.h>

#include <iostream>

using namespace ar4_perception;

namespace {
std::vector<double> nums(const cv::FileNode & n) {
  std::vector<double> v;
  for (const auto & x : n) v.push_back(static_cast<double>(x));
  return v;
}
}  // namespace

int main(int argc, char ** argv) {
  if (argc != 3) { std::cerr << "Usage: ar4_replay <dir> <model.ply>\n"; return 1; }
  const std::filesystem::path dir = argv[1];
  pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);
  try {
    cv::FileStorage fs((dir / "replay.json").string(), cv::FileStorage::READ);
    if (!fs.isOpened()) throw std::runtime_error("cannot read " + (dir / "replay.json").string());
    const auto k = nums(fs["K"]), dc = nums(fs["depth_correction"]), poly = nums(fs["roi_poly_px"]), z = nums(fs["z_range_m"]);
    const auto T = nums(fs["T_crop"]), lo = nums(fs["crop_lo"]), hi = nums(fs["crop_hi"]), fmi = nums(fs["face_min_inliers"]);
    const std::vector<double> D = nums(fs["D"]);
    if (k.size() != 9 || dc.size() != 3 || z.size() != 2 || T.size() != 16 || lo.size() != 3 || hi.size() != 3 || poly.size() < 6) {
      throw std::runtime_error("replay.json: bad K / depth_correction / z_range_m / T_crop / crop_lo/hi / roi_poly_px");
    }
    const cv::Matx33d K(k.data());

    SiftConfig c;  // as PipelineNode()
    std::vector<cv::Point> pts;
    for (size_t i = 0; i + 1 < poly.size(); i += 2) pts.emplace_back(static_cast<int>(poly[i]), static_cast<int>(poly[i + 1]));
    cv::convexHull(pts, c.roi_poly);
    c.roi = cv::boundingRect(c.roi_poly);
    c.ratio = fs["ratio"];
    c.min_inliers = fs["min_inliers"];
    c.ransac_px = fs["ransac_px"];
    c.clahe_clip = fs["clahe_clip"];
    c.upscale = fs["upscale"];
    c.bg_threshold = fs["bg_threshold"];
    c.bg_dilate_px = fs["bg_dilate_px"];
    c.shadow_min_ratio = fs["shadow_min_ratio"];
    c.shadow_max_ratio = fs["shadow_max_ratio"];
    c.shadow_max_ab = fs["shadow_max_ab"];
    c.min_area_px = fs["min_area_px"];
    c.max_objects = fs["max_objects"];
    std::vector<std::pair<std::string, cv::Mat>> templates;
    const std::string tdir = fs["template_dir"];
    int i = 0;
    for (const auto & f : fs["faces"]) {
      const std::string face = f;
      if (i < static_cast<int>(fmi.size())) c.face_min_inliers[face] = static_cast<int>(fmi[i++]);
      cv::Mat img = cv::imread(tdir + "/" + face + ".png");
      if (img.empty()) throw std::runtime_error("cannot read template " + tdir + "/" + face + ".png");
      templates.emplace_back(face, img);
    }
    const SiftDetector sift(templates, c);

    PipelineConfig cfg;
    cfg.pick.suction_diameter_m = fs["suction_diameter_m"];
    Eigen::Matrix4f M;
    for (int j = 0; j < 16; ++j) M(j / 4, j % 4) = static_cast<float>(T[j]);
    cfg.crop_from_cam = Eigen::Affine3f(M);
    cfg.crop_lo = Eigen::Vector3d(lo[0], lo[1], lo[2]).cast<float>();
    cfg.crop_hi = Eigen::Vector3d(hi[0], hi[1], hi[2]).cast<float>();
    cfg.depth.expected_floor = floorInCamera(*cfg.crop_from_cam, static_cast<float>(static_cast<double>(fs["bin_floor_z_m"])));
    cfg.check();
    const auto model = prepareModel(argv[2]);

    std::vector<std::filesystem::path> windows;
    for (const auto & e : std::filesystem::directory_iterator(dir)) {
      const auto n = e.path().filename().string();
      if (n.rfind("depth_w", 0) == 0 && e.path().extension() == ".png") windows.push_back(e.path());
    }
    std::sort(windows.begin(), windows.end());
    if (windows.empty()) throw std::runtime_error("no depth_w*.png in " + dir.string());
    for (const auto & w : windows) {
      cv::Mat color = cv::imread((dir / "color.png").string()), depth = cv::imread(w.string(), cv::IMREAD_UNCHANGED);
      if (color.empty() || depth.type() != CV_16UC1) throw std::runtime_error("bad color.png or " + w.string());
      alignFrames(color, depth, K, D, static_cast<int>(fs["depth_shift_px"]));
      correctDepth(depth, K, {dc[0], dc[1], dc[2]});
      const std::string tag = w.stem().string().substr(6);  // "w0"
      cv::imwrite((dir / ("aligned_" + tag + ".png")).string(), depth);  // depth as runPipeline sees it (for GT checks)
      const auto r = runPipeline(color, depth, K, K, 0.001, {z[0], z[1]}, model, sift, cfg);
      cv::FileStorage out((dir / ("result_" + tag + ".json")).string(), cv::FileStorage::WRITE);
      out << "poses" << "[";
      for (const auto & p : r.poses) {
        out << "{" << "source" << p.source << "fitness" << p.fitness << "rmse_m" << p.rmse_m << "pose" << "[";
        for (int j = 0; j < 16; ++j) out << static_cast<double>(p.pose(j / 4, j % 4));
        out << "]" << "}";
      }
      out << "]" << "picks" << "[";
      for (const auto & p : r.picks) out << "{" << "candidate" << p.candidate << "reject" << p.reject << "face" << p.face << "tilt_deg" << p.tilt_deg << "}";
      out << "]" << "detections" << "[";
      for (const auto & d : r.detections) out << "{" << "face" << d.face << "inliers" << d.inliers << "}";
      out << "]" << "floor" << "[" << r.floor[0] << r.floor[1] << r.floor[2] << r.floor[3] << "]";
      out << "total_ms" << r.timings_ms.back().second;
      out.release();
      cv::imwrite((dir / ("debug_" + tag + ".png")).string(), drawPipelineDebug(color, K, r, cfg.init.box_dims, describePoses(r, cfg.crop_from_cam, "world")));
      std::cout << tag << ": " << r.detections.size() << " det, " << r.poses.size() << " poses, " << static_cast<int>(r.timings_ms.back().second) << " ms (";
      for (const auto & [stage, ms] : r.timings_ms) std::cout << " " << stage << " " << static_cast<int>(ms);
      std::cout << ")\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}

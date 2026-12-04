// ar4_offline <sample_dir> <model.ply> [--out dir] [--templates dir]
#include "ar4_core/model_prep.hpp"
#include "ar4_core/pipeline.hpp"
#include "ar4_core/sample_io.hpp"

#include <opencv2/imgcodecs.hpp>

#include <iomanip>
#include <pcl/console/print.h>

#include <iostream>

#ifndef AR4_TEMPLATE_DIR
#define AR4_TEMPLATE_DIR ""
#endif

using namespace ar4_perception;

int main(int argc, char ** argv) {
  if (argc < 3) {
    std::cerr << "Usage: ar4_offline <sample_dir> <model.ply> [--out dir] [--templates dir]\n";
    return 1;
  }
  std::filesystem::path sample_dir = argv[1], model_ply = argv[2], out = sample_dir, templates = AR4_TEMPLATE_DIR;
  for (int i = 3; i < argc; i += 2) {
    const std::string k = argv[i];
    if (i + 1 >= argc) { std::cerr << "missing value for " << k << "\nUsage: ar4_offline <sample_dir> <model.ply> [--out dir] [--templates dir]\n"; return 1; }
    if (k == "--out") out = argv[i + 1];
    else if (k == "--templates") templates = argv[i + 1];
    else { std::cerr << "unknown option " << k << "\n"; return 1; }
  }
  pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);  // ICP "not enough correspondences" is a PCL_ERROR but routine here; L_ERROR does not hide it
  try {
    const auto s = loadSample(sample_dir);
    const auto model = prepareModel(model_ply);
    SiftConfig sc;
    sc.roi = s.roi;
    sc.max_objects = 8;
    SiftDetector sift(loadTemplates(templates), sc);
    if (std::filesystem::exists(sample_dir / "background.png")) sift.set_background(cv::imread((sample_dir / "background.png").string()));
    const PipelineConfig cfg;
    cfg.check();

    const auto r = runPipeline(s.color, s.depth, s.K, s.K, s.depth_scale, s.z_range, model, sift, cfg);

    std::cout << std::fixed << std::setprecision(1) << r.detections.size() << " SIFT detections, " << r.poses.size() << " poses\n";
    for (size_t i = 0; i < r.poses.size(); ++i) {
      const auto & p = r.poses[i];
      std::cout << "pose " << i << " [" << p.source << "] t(mm) = " << (p.pose.block<3, 1>(0, 3) * 1000).transpose()
                << "  fitness " << std::setprecision(2) << p.fitness << "  rmse " << p.rmse_m * 1000 << " mm" << std::setprecision(1) << "\n";
    }
    for (const auto & p : r.picks) {
      std::cout << "cand " << p.candidate << " " << (p.reject.empty() ? "valid" : p.reject) << "  face " << p.face
                << "  point(mm) " << (p.point * 1000).transpose() << "  tilt " << p.tilt_deg << "  score " << std::setprecision(2) << p.score << std::setprecision(1) << "\n";
    }
    for (const auto & [n, ms] : r.timings_ms) std::cout << n << " " << ms << " ms  ";
    std::cout << "\n";

    std::filesystem::create_directories(out);
    cv::FileStorage fs((out / "result.json").string(), cv::FileStorage::WRITE);
    fs << "poses" << "[";
    for (const auto & p : r.poses) {
      fs << "{" << "source" << p.source << "fitness" << p.fitness << "rmse_m" << p.rmse_m << "pose" << "[";
      for (int i = 0; i < 16; ++i) fs << static_cast<double>(p.pose(i / 4, i % 4));
      fs << "]" << "}";
    }
    fs << "]" << "picks" << "[";
    for (const auto & p : r.picks) {
      fs << "{" << "candidate" << p.candidate << "face" << p.face << "reject" << p.reject << "tilt_deg" << p.tilt_deg
         << "score" << p.score << "point" << "[" << p.point.x() << p.point.y() << p.point.z() << "]"
         << "normal" << "[" << p.normal.x() << p.normal.y() << p.normal.z() << "]" << "}";
    }
    fs << "]" << "timings_ms" << "{";
    for (const auto & [n, ms] : r.timings_ms) fs << n << ms;
    fs << "}";
    fs.release();
    cv::imwrite((out / "debug.png").string(), drawPipelineDebug(s.color, s.K, r, cfg.init.box_dims, describePoses(r, std::nullopt, "cam")));
    std::cout << "wrote " << (out / "result.json").string() << ", debug.png\n";
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}

// ar4_eval <dataset_dir> <model.ply> [--templates dir] [--out dir]
// Runs runPipeline on every sample_*/ with gt.json; prints metrics, writes eval.json and worst/*_debug.png.
#include "ar4_core/model_prep.hpp"
#include "ar4_core/pipeline.hpp"
#include "ar4_core/sample_io.hpp"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <iomanip>
#include <pcl/console/print.h>

#include <iostream>
#include <map>
#include <numeric>

#ifndef AR4_TEMPLATE_DIR
#define AR4_TEMPLATE_DIR ""
#endif

using namespace ar4_perception;

namespace {
struct GtBox {
  Eigen::Matrix4f pose;
  bool findable, pickable;
  Eigen::Vector3f point, normal;
};

std::vector<GtBox> loadGt(const std::filesystem::path & f) {
  cv::FileStorage fs(f.string(), cv::FileStorage::READ);
  std::vector<GtBox> v;
  for (const auto & b : fs["boxes"]) {
    GtBox g;
    for (int i = 0; i < 16; ++i) g.pose(i / 4, i % 4) = static_cast<float>(static_cast<double>(b["pose"][i]));
    g.findable = static_cast<int>(b["findable"]) != 0;
    g.pickable = static_cast<int>(b["pickable"]) != 0;
    for (int i = 0; i < 3; ++i) {
      g.point[i] = static_cast<float>(static_cast<double>(b["suction_point"][i]));
      g.normal[i] = static_cast<float>(static_cast<double>(b["suction_normal"][i]));
    }
    v.push_back(g);
  }
  return v;
}

// Rotation error to GT, min over the box symmetries (180 deg about each axis), degrees.
double rotErrDeg(const Eigen::Matrix4f & gt, const Eigen::Matrix4f & est) {
  double best = 1e9;
  for (int a = -1; a < 3; ++a) {
    Eigen::Matrix3f S = Eigen::Matrix3f::Identity();
    if (a >= 0) { S = -Eigen::Matrix3f::Identity(); S(a, a) = 1.f; }
    const Eigen::Matrix3f d = (gt.topLeftCorner(3, 3) * S).transpose() * est.topLeftCorner(3, 3);
    best = std::min(best, std::acos(std::clamp((d.trace() - 1.f) / 2.f, -1.f, 1.f)) * 180 / M_PI);
  }
  return best;
}

double pct(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1) + 0.5))];
}

struct Counts { int correct = 0, returned = 0; };

struct SceneRes {
  std::string name;
  bool counted = false, ok = false;
  double pick_err_mm = 1e9;  // sort key for the worst cases
  std::string why;
  PipelineResult r;
  cv::Mat color;
  cv::Matx33d K;
};
}  // namespace

int main(int argc, char ** argv) {
  const char * usage = "Usage: ar4_eval <dataset_dir> <model.ply> [--templates dir] [--out dir]\n";
  if (argc < 3) { std::cerr << usage; return 1; }
  const std::filesystem::path ds = argv[1], ply = argv[2];
  std::filesystem::path out = ds, templates = AR4_TEMPLATE_DIR;
  for (int i = 3; i < argc; i += 2) {
    const std::string k = argv[i];
    if (i + 1 >= argc || (k != "--out" && k != "--templates")) { std::cerr << "bad argument " << k << "\n" << usage; return 1; }
    (k == "--out" ? out : templates) = argv[i + 1];
  }
  pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);  // ICP "not enough correspondences" is a PCL_ERROR but routine here; L_ERROR does not hide it
  try {
    const auto model = prepareModel(ply);
    const auto tl = loadTemplates(templates);
    const PipelineConfig cfg;
    std::vector<std::filesystem::path> dirs;
    for (const auto & e : std::filesystem::directory_iterator(ds)) if (std::filesystem::exists(e.path() / "gt.json")) dirs.push_back(e.path());
    std::sort(dirs.begin(), dirs.end());
    if (dirs.empty()) throw std::runtime_error("no sample with gt.json in " + ds.string());

    std::vector<SceneRes> scenes;
    std::map<std::string, Counts> by_src;  // "all", "sift", "depth"
    struct Errs { std::vector<double> t, r, axis[3]; };  // matched poses: mm, deg, |error| along GT box x/y/z (mm)
    std::map<std::string, Errs> errs;
    int findable = 0, no_pickable = 0;
    std::map<std::string, std::vector<double>> times;
    for (const auto & d : dirs) {
      const auto s = loadSample(d);
      const auto gt = loadGt(d / "gt.json");
      SiftConfig sc;
      sc.roi = s.roi;
      sc.max_objects = 8;
      sc.upscale = 2.0;  // as config/sift_detection.yaml
      SiftDetector sift(tl, sc);
      if (std::filesystem::exists(d / "background.png")) sift.set_background(cv::imread((d / "background.png").string()));
      SceneRes sr;
      sr.name = d.filename().string();
      sr.r = runPipeline(s.color, s.depth, s.K, s.K, s.depth_scale, s.z_range, model, sift, cfg);
      sr.color = s.color;
      sr.K = s.K;
      const auto & r = sr.r;
      for (const auto & [n, ms] : r.timings_ms) times[n].push_back(ms);

      // Returned poses = candidates that are not duplicates; greedy match to GT by centre distance <= 30 mm.
      std::vector<bool> dup(r.poses.size(), false);
      for (const auto & p : r.picks) dup[p.candidate] = p.reject == "duplicate";
      struct Pair { double d; int pose, gt; };
      std::vector<Pair> pairs;
      for (size_t i = 0; i < r.poses.size(); ++i) {
        for (size_t j = 0; j < gt.size(); ++j) {
          const double dist = (r.poses[i].pose.topRightCorner(3, 1) - gt[j].pose.topRightCorner(3, 1)).norm();
          if (!dup[i] && dist <= 0.03) pairs.push_back({dist, static_cast<int>(i), static_cast<int>(j)});
        }
      }
      std::sort(pairs.begin(), pairs.end(), [](const Pair & a, const Pair & b) { return a.d < b.d; });
      std::vector<int> gt_of(r.poses.size(), -1);
      std::vector<bool> used(gt.size(), false);
      for (const auto & p : pairs) {
        if (gt_of[p.pose] >= 0 || used[p.gt]) continue;
        gt_of[p.pose] = p.gt;
        used[p.gt] = true;
      }
      auto correct = [&](int i) {
        const int j = gt_of[i];
        return j >= 0 && rotErrDeg(gt[j].pose, r.poses[i].pose) <= 5.0 && (r.poses[i].pose.topRightCorner(3, 1) - gt[j].pose.topRightCorner(3, 1)).norm() <= 0.005;
      };
      for (size_t i = 0; i < r.poses.size(); ++i) {
        if (dup[i]) continue;
        for (const char * k : {"all", r.poses[i].source.c_str()}) {
          ++by_src[k].returned;
          by_src[k].correct += correct(static_cast<int>(i));
        }
        if (gt_of[i] < 0) continue;
        const Eigen::Matrix4f & G = gt[gt_of[i]].pose;
        const Eigen::Vector3f e = G.topLeftCorner(3, 3).transpose() * (r.poses[i].pose.topRightCorner(3, 1) - G.topRightCorner(3, 1));
        for (const std::string k : {std::string("all"), r.poses[i].source}) {
          auto & es = errs[k];
          es.t.push_back(e.norm() * 1000);
          es.r.push_back(rotErrDeg(G, r.poses[i].pose));
          for (int a = 0; a < 3; ++a) es.axis[a].push_back(std::abs(e[a]) * 1000);
        }
      }
      for (const auto & g : gt) findable += g.findable;

      // Selection: first valid pick.
      const bool any_pickable = std::any_of(gt.begin(), gt.end(), [](const GtBox & g) { return g.pickable; });
      sr.counted = any_pickable;
      no_pickable += !any_pickable;
      if (any_pickable) {
        if (r.picks.empty() || !r.picks[0].reject.empty()) sr.why = "no_valid_pick";
        else {
          const auto & p = r.picks[0];
          const int j = gt_of[p.candidate];
          if (j < 0) sr.why = "no_gt_match";
          else {
            sr.pick_err_mm = (p.point - gt[j].point).norm() * 1000;
            if (!correct(p.candidate)) sr.why = "pose_wrong";
            else if (!gt[j].pickable) sr.why = "not_pickable";
            else if (sr.pick_err_mm > 5) sr.why = "point_off";
            else if (std::acos(std::clamp(p.normal.dot(gt[j].normal), -1.f, 1.f)) * 180 / M_PI > 5) sr.why = "normal_off";
            else sr.ok = true;
          }
        }
      }
      scenes.push_back(std::move(sr));
    }

    // Recall = correct / findable GT boxes (per source: the share of findable boxes that source got right).
    int counted = 0, ok = 0;
    for (const auto & s : scenes) { counted += s.counted; ok += s.ok; }
    std::cout << std::fixed << std::setprecision(1) << scenes.size() << " scenes, " << findable << " findable boxes, " << no_pickable
              << " scenes without a pickable box (excluded)\n";
    std::cout << "correct selection: " << ok << "/" << counted << " = " << (counted ? 100.0 * ok / counted : 0) << " %  (target >= 95 %)\n";
    for (const char * k : {"all", "sift", "depth"}) {
      const auto & c = by_src[k];
      std::cout << "pose " << k << ": correct " << c.correct << ", returned " << c.returned << ", recall " << 100.0 * c.correct / std::max(findable, 1)
                << " %, precision " << (c.returned ? 100.0 * c.correct / c.returned : 0) << " %\n";
    }
    for (const auto & [k, e] : errs) {
      const double mean_t = std::accumulate(e.t.begin(), e.t.end(), 0.0) / e.t.size(), mean_r = std::accumulate(e.r.begin(), e.r.end(), 0.0) / e.r.size();
      std::cout << std::setprecision(2) << "error " << k << " (" << e.t.size() << " matched): trans mm p50 " << pct(e.t, 0.5) << " mean " << mean_t
                << " p90 " << pct(e.t, 0.9) << " | rot deg p50 " << pct(e.r, 0.5) << " mean " << mean_r << " p90 " << pct(e.r, 0.9)
                << " | p50 |box x,y,z| mm " << pct(e.axis[0], 0.5) << " " << pct(e.axis[1], 0.5) << " " << pct(e.axis[2], 0.5) << "\n" << std::setprecision(1);
    }
    for (const auto & [n, v] : times) std::cout << "time " << n << " p50 " << pct(v, 0.5) << " ms, p95 " << pct(v, 0.95) << " ms\n";

    // eval.json
    std::filesystem::create_directories(out / "worst");
    cv::FileStorage fs((out / "eval.json").string(), cv::FileStorage::WRITE);
    fs << "scenes" << static_cast<int>(scenes.size()) << "findable_boxes" << findable << "scenes_without_pickable" << no_pickable
       << "selection_correct" << ok << "selection_counted" << counted << "selection_rate" << (counted ? static_cast<double>(ok) / counted : 0.0);
    fs << "pose" << "{";
    for (const auto & [k, c] : by_src) fs << k << "{" << "correct" << c.correct << "returned" << c.returned << "recall" << static_cast<double>(c.correct) / std::max(findable, 1)
                                          << "precision" << (c.returned ? static_cast<double>(c.correct) / c.returned : 0.0) << "}";
    fs << "}" << "time_ms" << "{";
    for (const auto & [n, v] : times) fs << n << "{" << "p50" << pct(v, 0.5) << "p95" << pct(v, 0.95) << "}";
    fs << "}" << "samples" << "[";
    for (const auto & s : scenes) fs << "{" << "name" << s.name << "counted" << static_cast<int>(s.counted) << "ok" << static_cast<int>(s.ok) << "why" << s.why << "}";
    fs << "]";
    fs.release();

    // Worst 5: wrong selections first, then by suction-point error.
    std::vector<const SceneRes *> bad;
    for (const auto & s : scenes) if (s.counted && !s.ok) bad.push_back(&s);
    std::sort(bad.begin(), bad.end(), [](const SceneRes * a, const SceneRes * b) { return a->pick_err_mm > b->pick_err_mm; });
    if (bad.size() < 5) {
      std::vector<const SceneRes *> okv;
      for (const auto & s : scenes) if (s.ok) okv.push_back(&s);
      std::sort(okv.begin(), okv.end(), [](const SceneRes * a, const SceneRes * b) { return a->pick_err_mm > b->pick_err_mm; });
      bad.insert(bad.end(), okv.begin(), okv.begin() + std::min<size_t>(okv.size(), 5 - bad.size()));
    }
    for (size_t i = 0; i < std::min<size_t>(5, bad.size()); ++i) {
      const auto & s = *bad[i];
      std::cout << "worst " << i + 1 << ": " << s.name << " " << (s.ok ? "ok" : s.why) << " pick err " << (s.pick_err_mm > 1e8 ? -1 : s.pick_err_mm) << " mm\n";
      cv::imwrite((out / "worst" / (s.name + "_debug.png")).string(), drawPipelineDebug(s.color, s.K, s.r, cfg.init.box_dims));
    }
    std::cout << "wrote " << (out / "eval.json").string() << "\n";
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}

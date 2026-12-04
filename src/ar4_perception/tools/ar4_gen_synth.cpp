// ar4_gen_synth <out_dir> <N> <seed> [--textures dir]
// N synthetic bin scenes sample_XXX/{color.png, depth.png, background.png, info.json, gt.json}; deterministic per seed.
#include "ar4_core/pipeline.hpp"
#include "synthetic_bin.hpp"

#include <opencv2/imgcodecs.hpp>

#include <pcl/console/print.h>

#include <iostream>

#ifndef AR4_TEMPLATE_DIR
#define AR4_TEMPLATE_DIR ""
#endif

using namespace ar4_perception;
using namespace synth;
using Poses = std::vector<Eigen::Matrix4f>;

namespace {
const Eigen::Vector3f kH(0.0225f, 0.015f, 0.06f);

// True when any 6 mm grid point of box `T` lies inside one of `others` (shrunk 5 %: stacked boxes touch).
bool collides(const Eigen::Matrix4f & T, const Poses & others) {
  for (float x = -kH[0]; x <= kH[0]; x += 0.006f) {
    for (float y = -kH[1]; y <= kH[1]; y += 0.006f) {
      for (float z = -kH[2]; z <= kH[2]; z += 0.006f) {
        const Eigen::Vector3f p = T.topLeftCorner(3, 3) * Eigen::Vector3f(x, y, z) + T.topRightCorner(3, 1);
        for (const auto & O : others) {
          const Eigen::Vector3f q = O.topLeftCorner(3, 3).transpose() * (p - O.topRightCorner(3, 1));
          if ((q.cwiseAbs().array() < kH.array() * 0.95f).all()) return true;
        }
      }
    }
  }
  return false;
}

// Corner extent of the box along camera x / y (bin walls at +-0.2 / +-0.15).
Eigen::Vector2f extentXY(const Eigen::Matrix4f & T) {
  Eigen::Vector2f e = Eigen::Vector2f::Zero();
  for (int i = 0; i < 8; ++i) {
    const Eigen::Vector3f c((i & 1 ? 1 : -1) * kH[0], (i & 2 ? 1 : -1) * kH[1], (i & 4 ? 1 : -1) * kH[2]);
    const Eigen::Vector3f w = T.topLeftCorner(3, 3) * c;
    e = e.cwiseMax(Eigen::Vector2f(std::abs(w.x()), std::abs(w.y())));
  }
  return e;
}

Poses makeScene(std::mt19937 & rng) {
  auto U = [&](float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); };
  const int n = std::uniform_int_distribution<int>(4, 12)(rng);
  Poses boxes;
  std::vector<bool> flat_free;  // lying and nothing on top
  for (int k = 0, tries = 0; static_cast<int>(boxes.size()) < n && tries < 50 * n; ++tries, ++k) {
    const float roll = U(0, 1), phi = U(0, 180);
    Eigen::Matrix4f T;
    int below = -1;
    if (roll < 0.2f) {  // stacked on a free lying box
      std::vector<int> free;
      for (size_t i = 0; i < boxes.size(); ++i) if (flat_free[i]) free.push_back(i);
      if (free.empty()) continue;
      below = free[std::uniform_int_distribution<int>(0, static_cast<int>(free.size()) - 1)(rng)];
      T = boxPose(boxes[below](0, 3) + U(-0.01f, 0.01f), boxes[below](1, 3) + U(-0.01f, 0.01f), dirOf(phi, 0));
      T(2, 3) = boxes[below](2, 3) - 0.030f;
    } else {
      const double tilt = roll < 0.7f ? 0 : roll < 0.9f ? U(15, 60) : 90;
      const Eigen::Matrix4f P = boxPose(0, 0, dirOf(phi, tilt));
      const Eigen::Vector2f e = extentXY(P);
      float x = U(-0.2f + e.x() + 0.003f, 0.2f - e.x() - 0.003f), y = U(-0.15f + e.y() + 0.003f, 0.15f - e.y() - 0.003f);
      if (U(0, 1) < 0.3f) {  // against a wall, gap <= 10 mm
        const float s = U(0, 1) < 0.5f ? -1.f : 1.f;
        if (U(0, 1) < 0.5f) x = s * (0.2f - e.x() - U(0.002f, 0.01f));
        else y = s * (0.15f - e.y() - U(0.002f, 0.01f));
      }
      T = boxPose(x, y, dirOf(phi, tilt));
    }
    if (collides(T, boxes)) continue;
    boxes.push_back(T);
    flat_free.push_back(below < 0 && std::abs(T(2, 1)) > 0.99f);  // lying: thickness axis (col 1) is vertical
    if (below >= 0) flat_free[below] = false;
  }
  return boxes;
}

// Edge holes like the Astra: a pixel whose neighbour is > 10 mm away is dropped with p = 0.5.
void addHoles(cv::Mat & depth, std::mt19937 & rng) {
  const cv::Mat src = depth.clone();
  for (int v = 1; v < depth.rows - 1; ++v) {
    for (int u = 1; u < depth.cols - 1; ++u) {
      const int z = src.at<uint16_t>(v, u);
      int d = 0;
      for (const auto & o : {std::pair<int, int>{0, 1}, {0, -1}, {1, 0}, {-1, 0}}) d = std::max(d, std::abs(z - src.at<uint16_t>(v + o.first, u + o.second)));
      if (d > 10 && (rng() & 1)) depth.at<uint16_t>(v, u) = 0;
    }
  }
}

struct Gt {
  bool findable, pickable;
  std::string reason;
  Eigen::Vector3f point, normal;
};

// Suction point/normal = most camera-facing face; pickable under the default PickConfig, checked on the clean depth.
Gt groundTruth(const Eigen::Matrix4f & T, const Poses & boxes, bool findable, const cv::Rect & roi, const PickConfig & pc) {
  const Eigen::Matrix3f R = T.topLeftCorner(3, 3);
  int ax = 0;
  float sgn = 1, best = 1e9f;
  for (int a = 0; a < 3; ++a) for (float s : {-1.f, 1.f}) if (s * R(2, a) < best) { best = s * R(2, a); ax = a; sgn = s; }
  Gt g{findable, false, "", T.topRightCorner(3, 1) + sgn * kH[ax] * R.col(ax), sgn * R.col(ax)};
  const double tilt = std::acos(std::clamp(-g.normal.z(), -1.f, 1.f)) * 180 / M_PI;
  const float shortest = 2 * std::min(kH[(ax + 1) % 3], kH[(ax + 2) % 3]);
  const Eigen::Vector3f a1 = g.normal.unitOrthogonal(), a2 = g.normal.cross(a1);
  const auto & c = g.point;
  const double u = kK(0, 0) * c.x() / c.z() + kK(0, 2), v = kK(1, 1) * c.y() / c.z() + kK(1, 2);
  const double wall = std::min({u - roi.x, roi.x + roi.width - u, v - roi.y, roi.y + roi.height - v}) * c.z() / kK(0, 0);
  bool covered = false;
  for (float r : {0.f, 0.5f, 1.f}) {
    for (int k = 0; k < (r == 0 ? 1 : 12); ++k) {
      const float a = k * 2 * static_cast<float>(M_PI) / 12;
      const Eigen::Vector3f p = c + static_cast<float>(pc.suction_diameter_m / 2) * r * (std::cos(a) * a1 + std::sin(a) * a2);
      const float z = rayDepth(boxes, p.x() / p.z(), p.y() / p.z(), 0.2f, 0.15f, static_cast<float>(kFloorZ));
      covered |= std::abs(z - p.z()) > 0.002f;
    }
  }
  if (tilt > pc.max_tilt_deg) g.reason = "tilt";
  else if (shortest < pc.suction_diameter_m) g.reason = "small_face";
  else if (covered) g.reason = "occluded";
  else if (wall < pc.wall_margin_m) g.reason = "wall";
  g.pickable = g.reason.empty();
  return g;
}

void writeVec(cv::FileStorage & fs, const char * key, const float * v, int n) {
  fs << key << "[";
  for (int i = 0; i < n; ++i) fs << static_cast<double>(v[i]);
  fs << "]";
}
}  // namespace

int main(int argc, char ** argv) {
  if (argc < 4) {
    std::cerr << "Usage: ar4_gen_synth <out_dir> <N> <seed> [--textures dir]\n";
    return 1;
  }
  const std::filesystem::path out = argv[1];
  const int N = std::atoi(argv[2]);
  const unsigned seed = static_cast<unsigned>(std::atoi(argv[3]));
  std::filesystem::path tdir = AR4_TEMPLATE_DIR;
  if (argc == 6 && std::string(argv[4]) == "--textures") tdir = argv[5];
  else if (argc != 4) { std::cerr << "bad arguments\nUsage: ar4_gen_synth <out_dir> <N> <seed> [--textures dir]\n"; return 1; }
  pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);  // ICP "not enough correspondences" is a PCL_ERROR but routine here; L_ERROR does not hide it
  try {
    const auto tl = loadTemplates(tdir);
    if (tl.empty()) throw std::runtime_error("no textures in " + tdir.string());
    const std::map<std::string, cv::Mat> tex(tl.begin(), tl.end());
    const cv::Rect roi = makeBin({}, 0).roi;
    const PickConfig pc;
    for (int i = 0; i < N; ++i) {
      std::mt19937 rng(seed * 100003u + i);
      const Poses boxes = makeScene(rng);
      const auto bin = makeBin(boxes, seed + i);
      auto frame = renderScene(boxes, tex, seed + i);
      addHoles(frame.depth, rng);
      char name[32];
      std::snprintf(name, sizeof name, "sample_%03d", i);
      const auto dir = out / name;
      std::filesystem::create_directories(dir);
      cv::imwrite((dir / "color.png").string(), frame.color);
      cv::imwrite((dir / "depth.png").string(), frame.depth);
      cv::imwrite((dir / "background.png").string(), renderScene({}, tex, seed + i + 7919).color);
      {
        cv::FileStorage fs((dir / "info.json").string(), cv::FileStorage::WRITE);
        fs << "K" << "[";
        for (int k = 0; k < 9; ++k) fs << kK.val[k];
        fs << "]" << "depth_unit" << "mm" << "roi_xywh" << "[" << roi.x << roi.y << roi.width << roi.height << "]"
           << "z_range_m" << "[" << 0.3 << 1.0 << "]" << "frame_id" << "camera_color_optical_frame";
      }
      cv::FileStorage fs((dir / "gt.json").string(), cv::FileStorage::WRITE);
      fs << "boxes" << "[";
      for (size_t b = 0; b < boxes.size(); ++b) {
        const Gt g = groundTruth(boxes[b], boxes, bin.findable[b], roi, pc);
        fs << "{" << "findable" << static_cast<int>(g.findable) << "pickable" << static_cast<int>(g.pickable) << "reason" << g.reason << "pose" << "[";
        for (int k = 0; k < 16; ++k) fs << static_cast<double>(boxes[b](k / 4, k % 4));
        fs << "]";
        writeVec(fs, "suction_point", g.point.data(), 3);
        writeVec(fs, "suction_normal", g.normal.data(), 3);
        fs << "}";
      }
      fs << "]";
    }
    std::cout << "wrote " << N << " samples to " << out.string() << "\n";
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}

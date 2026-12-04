#include "ar4_core/depth_cloud.hpp"
#include "ar4_core/depth_pose.hpp"
#include "ar4_core/icp_refine.hpp"
#include "ar4_core/init_pose.hpp"
#include "ar4_core/model_prep.hpp"
#include "ar4_core/sample_io.hpp"
#include "ar4_core/scene_crop.hpp"
#include "synthetic_bin.hpp"

#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <pcl/common/io.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <limits>
#include <random>

#ifndef AR4_SAMPLE_DIR
#define AR4_SAMPLE_DIR ""
#endif
#ifndef AR4_MODEL_PLY
#define AR4_MODEL_PLY ""
#endif

using namespace ar4_perception;
using Cloud = pcl::PointCloud<pcl::PointNormal>;
using CloudXYZ = pcl::PointCloud<pcl::PointXYZ>;
using namespace synth;

namespace {

bool haveModel() { return std::filesystem::exists(AR4_MODEL_PLY); }

const Cloud & model() {
  static const Cloud m = prepareModel(AR4_MODEL_PLY);
  return m;
}

Eigen::Matrix3f rot(const Eigen::Vector3f & axis, double deg) {
  return Eigen::AngleAxisf(static_cast<float>(deg * M_PI / 180.0), axis.normalized()).toRotationMatrix();
}

// Box symmetric under 180 deg about each model axis.
double rotErr(const Eigen::Matrix4f & est, const Eigen::Matrix4f & gt) {
  const Eigen::Matrix3f D = est.block<3, 3>(0, 0).transpose() * gt.block<3, 3>(0, 0);
  double best = 1e9;
  for (const auto & S : {Eigen::Matrix3f::Identity().eval(), rot(Eigen::Vector3f::UnitX(), 180).eval(),
                         rot(Eigen::Vector3f::UnitY(), 180).eval(), rot(Eigen::Vector3f::UnitZ(), 180).eval()}) {
    best = std::min(best, Eigen::AngleAxisf(D * S).angle() * 180.0 / M_PI);
  }
  return best;
}

double transErr(const Eigen::Matrix4f & a, const Eigen::Matrix4f & b) {
  return (a.block<3, 1>(0, 3) - b.block<3, 1>(0, 3)).norm();
}

std::vector<Eigen::Matrix4f> layout() {
  return {
    boxPose(-0.14f, -0.07f, dirOf(90, 0)),    // flat
    boxPose(-0.04f, -0.07f, dirOf(90, 30)),   // tilted 30 deg
    boxPose(0.06f, -0.07f, dirOf(75, 60)),    // tilted 60 deg
    boxPose(0.16f, -0.07f, dirOf(90, 90)),    // standing, small end up
    boxPose(-0.10f, 0.075f, dirOf(90, 0)),    // touching pair
    boxPose(-0.055f, 0.075f, dirOf(90, 0)),
    boxPose(0.15f, 0.075f, dirOf(0, 60)),    // leaning on the +x wall
  };
}

}  // namespace

TEST(DepthPose, SyntheticBin) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  int findable = 0, found = 0, fake = 0;
  for (unsigned seed = 1; seed <= 5; ++seed) {
    const auto bin = makeBin(layout(), seed);
    const auto poses = estimateDepthPoses(bin.cloud, kK, bin.roi, model());
    for (size_t i = 0; i < bin.gt.size(); ++i) {
      if (!bin.findable[i]) continue;
      ++findable;
      bool hit = false;
      for (const auto & p : poses) hit |= rotErr(p.pose, bin.gt[i]) <= 3.0 && transErr(p.pose, bin.gt[i]) <= 0.003;
      found += hit;
      if (!hit) {
        double br = 1e9, bt = 1e9;
        for (const auto & p : poses) {
          if (transErr(p.pose, bin.gt[i]) < bt) { bt = transErr(p.pose, bin.gt[i]); br = rotErr(p.pose, bin.gt[i]); }
        }
        std::cout << "[DepthPose] seed " << seed << " box " << i << " missed (nearest: " << br << " deg, " << bt * 1000 << " mm)\n";
      }
    }
    for (const auto & p : poses) {
      bool match = false;
      for (const auto & g : bin.gt) match |= rotErr(p.pose, g) <= 3.0 && transErr(p.pose, g) <= 0.003;
      if (!match) ++fake;
      EXPECT_NEAR(Eigen::Matrix3f(p.pose.topLeftCorner(3, 3)).determinant(), 1.0, 1e-4);
      EXPECT_EQ(p.source, "depth");
    }
  }
  std::cout << "[DepthPose] found " << found << "/" << findable << ", fake " << fake << std::endl;
  EXPECT_GE(found, static_cast<int>(std::ceil(0.9 * findable)));
  EXPECT_EQ(fake, 0);
}

// PPF only adds hypotheses: same scenes, recall must not drop and no fake poses may appear.
// Disabled: measured 2026-11-20 (Release) found 35 vs 35, fake 4, planes stage 27-69 s/scene -> PPF stays off.
// Run with --gtest_also_run_disabled_tests after changing ppf_pose.
TEST(DepthPose, DISABLED_SyntheticBinWithPpf) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const PpfMatcher ppf(AR4_MODEL_PLY);
  auto score = [&](const PpfMatcher * m, int & found, int & fake) {
    for (unsigned seed = 1; seed <= 5; ++seed) {
      const auto bin = makeBin(layout(), seed);
      const auto poses = estimateDepthPoses(bin.cloud, kK, bin.roi, model(), {}, {}, m);
      for (size_t i = 0; i < bin.gt.size(); ++i) {
        if (!bin.findable[i]) continue;
        bool hit = false;
        for (const auto & p : poses) hit |= rotErr(p.pose, bin.gt[i]) <= 3.0 && transErr(p.pose, bin.gt[i]) <= 0.003;
        found += hit;
      }
      for (const auto & p : poses) {
        bool match = false;
        for (const auto & g : bin.gt) match |= rotErr(p.pose, g) <= 3.0 && transErr(p.pose, g) <= 0.003;
        fake += !match;
        EXPECT_TRUE(p.source == "depth" || p.source == "ppf") << p.source;
      }
    }
  };
  int found0 = 0, fake0 = 0, found1 = 0, fake1 = 0;
  score(nullptr, found0, fake0);
  score(&ppf, found1, fake1);
  std::cout << "[DepthPose] without PPF found " << found0 << " fake " << fake0 << ", with PPF found " << found1
            << " fake " << fake1 << std::endl;
  EXPECT_GE(found1, found0);
  EXPECT_EQ(fake1, 0);
}

TEST(DepthPose, EmptyBin) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const auto bin = makeBin({}, 1, false);
  EXPECT_TRUE(estimateDepthPoses(bin.cloud, kK, bin.roi, model()).empty());
}

// The floor normal is handed out as "up" for the pick order; the synthetic camera looks straight down.
TEST(DepthPose, FloorNormal) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const auto bin = makeBin(layout(), 2);
  Eigen::Vector4f floor(1, 0, 0, 0);
  estimateDepthPoses(bin.cloud, kK, bin.roi, model(), {}, {}, nullptr, &floor);
  EXPECT_GT(floor.head<3>().dot(Eigen::Vector3f(0, 0, -1)), 0.999f) << floor.transpose();
  EXPECT_NEAR(floor[3], kFloorZ, 0.003);  // n.p + d = 0 at z = kFloorZ with n = -z
}

TEST(DepthPose, KnownSkip) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const auto bin = makeBin(layout(), 2);
  const auto all = estimateDepthPoses(bin.cloud, kK, bin.roi, model());
  const auto skipped = estimateDepthPoses(bin.cloud, kK, bin.roi, model(), {bin.gt[0]});
  auto has = [&](const std::vector<DepthPose> & v) {
    for (const auto & p : v) if (rotErr(p.pose, bin.gt[0]) <= 3.0 && transErr(p.pose, bin.gt[0]) <= 0.003) return true;
    return false;
  };
  EXPECT_TRUE(has(all));
  EXPECT_FALSE(has(skipped));
  EXPECT_GE(skipped.size() + 1, all.size());
}

TEST(DepthPose, BadConfig) {
  EXPECT_NO_THROW(DepthPoseConfig().check());
  DepthPoseConfig c;
  c.size_tol = 0;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = DepthPoseConfig();
  c.max_planes = 0;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = DepthPoseConfig();
  c.box_dims[1] = -1;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = DepthPoseConfig();
  c.icp.max_corr = {};
  EXPECT_THROW(c.check(), std::invalid_argument);
  if (haveModel()) {
    CloudXYZ empty;
    EXPECT_THROW(estimateDepthPoses(empty, kK, cv::Rect(0, 0, 10, 10), model(), {}, c), std::invalid_argument);
  }
}

TEST(DepthPose, Timing) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const auto bin = makeBin(layout(), 3);
  estimateDepthPoses(bin.cloud, kK, bin.roi, model());  // warm-up
  std::vector<double> ms;
  for (int i = 0; i < 5; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    estimateDepthPoses(bin.cloud, kK, bin.roi, model());
    ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
  }
  std::sort(ms.begin(), ms.end());
  std::cout << "[DepthPose] bin of " << bin.cloud.size() << " points, median " << ms[2] << " ms" << std::endl;
#ifdef NDEBUG
  EXPECT_LT(ms[2], 300.0);
#endif
}

TEST(DepthPose, Sample000) {
  const std::filesystem::path dir = AR4_SAMPLE_DIR;
  if (!haveModel() || !std::filesystem::exists(dir / "info.json")) GTEST_SKIP() << "Missing model or sample";
  const auto sample = loadSample(dir);
  const auto xyzrgb = depthToCloud(sample.depth, sample.K, sample.depth_scale, sample.z_range, cv::Mat(), sample.roi);
  CloudXYZ::Ptr xyz(new CloudXYZ), vox(new CloudXYZ), clean(new CloudXYZ);
  pcl::copyPointCloud(xyzrgb, *xyz);
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setInputCloud(xyz);
  vg.setLeafSize(0.003f, 0.003f, 0.003f);
  vg.filter(*vox);
  pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
  sor.setInputCloud(vox);
  sor.setMeanK(50);
  sor.setStddevMulThresh(2.0);
  sor.filter(*clean);

  const auto t0 = std::chrono::steady_clock::now();
  const auto poses = estimateDepthPoses(*clean, sample.K, sample.roi, model());
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::cout << "[DepthPose] sample_000: " << poses.size() << " poses in " << ms << " ms\n";
  for (const auto & p : poses) {
    std::cout << "  t = " << p.pose.block<3, 1>(0, 3).transpose() << ", fitness " << p.fitness << ", rmse "
              << p.rmse_m * 1000 << " mm, faces " << p.faces << "\n";
  }
  // The 4th box (bottom of the bin, px 280-390 x 262-310) has no valid depth (all zeros in depth.png): 3 are findable.
  EXPECT_EQ(poses.size(), 3u);

  // Same "Vinamilk 180" box through SIFT + ICP (as IcpRefine.Sample000).
  const std::array<cv::Point2f, 4> quad = {
    cv::Point2f(368, 222), cv::Point2f(468, 212), cv::Point2f(467, 262), cv::Point2f(365, 253)};
  Detection det;
  det.face = "front";
  det.corners = quad;  // landscape template: long edge TL->TR
  det.center = (quad[0] + quad[2]) * 0.5f;
  for (auto & p : det.corners) p = det.center + (p - det.center) * 0.88f;
  const auto scene = cropScene(quad, sample.depth, sample.K, sample.K, sample.depth_scale, sample.z_range);
  const auto init = estimateInitPose(det, sample.K, scene);
  ASSERT_TRUE(init.has_value());
  const auto ref = refinePose(init->pose, model(), scene);
  ASSERT_TRUE(ref.has_value());
  double bt = 1e9, br = 1e9;
  for (const auto & p : poses) {
    if (transErr(p.pose, ref->pose) < bt) { bt = transErr(p.pose, ref->pose); br = rotErr(p.pose, ref->pose); }
  }
  std::cout << "[DepthPose] vs SIFT+ICP: " << br << " deg, " << bt * 1000 << " mm\n";
  // No ground truth here: both are ICP poses, and ICP twists the SIFT quad 8-9 deg about the face normal on this sample.
  // 4.6 deg before IcpConfig::min_view_cos (2026-12-01), 5.5 after; synthetic GT (ar4_eval) had SIFT wrong poses 19 -> 7.
  EXPECT_LE(br, 6.0);
  EXPECT_LE(bt, 0.005);
}

// Bare floor as the live camera sees it (tilted 18.6 deg, 0.8 m away along its normal), sampled per pixel in an image
// ROI, 3 mm voxels: the far, wider part holds more points, so the floor centroid sits in front of the median depth
// (live 2026-11-26: 0.8553 vs 0.8576 m) and the median test keeps the floor. No noise: noise splits the near, denser
// pixels over more voxels and flips the skew.
CloudXYZ tiltedFloor(const Eigen::Vector4f & plane, const cv::Rect & roi) {
  CloudXYZ raw, out;
  for (int v = roi.y; v < roi.br().y; ++v) {
    for (int u = roi.x; u < roi.br().x; ++u) {
      const Eigen::Vector3f r((u - kK(0, 2)) / kK(0, 0), (v - kK(1, 2)) / kK(1, 1), 1.f);
      const float z = -plane[3] / plane.head<3>().dot(r);
      raw.emplace_back(r.x() * z, r.y() * z, z);
    }
  }
  pcl::VoxelGrid<pcl::PointXYZ> vg;
  vg.setInputCloud(raw.makeShared());
  vg.setLeafSize(0.003f, 0.003f, 0.003f);
  vg.filter(out);
  return out;
}

TEST(DepthPose, ExpectedFloorWhenFloorDominates) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const float th = 18.6f * static_cast<float>(M_PI) / 180.f;
  const Eigen::Vector4f truth(0.f, std::sin(th), -std::cos(th), 0.8f);  // n toward the camera, n.p + d = height
  const cv::Rect roi(170, 100, 300, 280);
  const auto cloud = tiltedFloor(truth, roi);
  auto floorWith = [&](const std::optional<Eigen::Vector4f> & expected) {
    DepthPoseConfig cfg;
    cfg.expected_floor = expected;
    Eigen::Vector4f floor = Eigen::Vector4f::Zero();
    estimateDepthPoses(cloud, kK, roi, model(), {}, cfg, nullptr, &floor);
    return floor;
  };
  // the median test alone misses it (as live); before the expected floor this was the only test
  EXPECT_LT(floorWith(std::nullopt).head<3>().norm(), 0.5f) << "scene no longer reproduces the median-test miss";
  const auto found = floorWith(truth);
  ASSERT_GT(found.head<3>().norm(), 0.5f) << "expected floor given, floor not found";
  EXPECT_GT(found.head<3>().dot(truth.head<3>()), std::cos(0.5f * static_cast<float>(M_PI) / 180.f)) << found.transpose();
  EXPECT_NEAR(found[3], truth[3], 0.002f);
  Eigen::Vector4f above = truth;  // the largest plane 30 mm above the expected floor: a layer of box tops
  above[3] += 0.03f;
  EXPECT_LT(floorWith(above).head<3>().norm(), 0.5f);
  const Eigen::Vector3f tilted = Eigen::AngleAxisf(10.f * static_cast<float>(M_PI) / 180.f, Eigen::Vector3f::UnitX()) * truth.head<3>();
  // most points on a plane 10 deg off the TF floor: camera moved / TF stale -> the frame fails, no guessed floor
  EXPECT_THROW(floorWith(Eigen::Vector4f(tilted.x(), tilted.y(), tilted.z(), truth[3])), std::runtime_error);
}

// Live 2026-12-04: of two flat boxes touching side by side (front up, 30 mm), the SIFT pose of one slid onto the other
// and masked a strip of it; the rest (~30 mm wide) was taken for a long_a face (45 mm thick), its box 7 mm under the
// floor. A face type whose box would sink into the found floor is not tried.
TEST(DepthPose, NoFaceThatSinksIntoTheFloor) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const std::vector<Eigen::Matrix4f> pair{boxPose(-0.0225f, 0.f, dirOf(90, 0)), boxPose(0.0225f, 0.f, dirOf(90, 0))};
  const auto bin = makeBin(pair, 3);
  Eigen::Matrix4f slid = bin.gt[0];
  slid(0, 3) += 0.008f;  // toward the twin
  auto sinks = [&](double max_sink) {  // any pose with the 45 mm (model X) axis vertical (camera z)
    DepthPoseConfig cfg;
    cfg.max_floor_sink = max_sink;
    cfg.explain_dist = 0.008;  // the old cut: with the slide it leaves the twin ~30 mm wide, like long_a
    for (const auto & p : estimateDepthPoses(bin.cloud, kK, bin.roi, model(), {slid}, cfg)) {
      if (std::abs(p.pose(2, 0)) > 0.9f) return true;
    }
    return false;
  };
  EXPECT_TRUE(sinks(1.0)) << "scene no longer reproduces the long_a-up pose";
  EXPECT_FALSE(sinks(DepthPoseConfig{}.max_floor_sink));
}

// Live 2026-12-04: two flat boxes side by side read as a 115 x 90 mm patch (depth loses ~2.5 mm at each edge), off the
// two-box tiling by 5 mm along the long side; carving then fit one 120 mm box diagonally across both.
TEST(DepthPose, TouchingPairWithErodedEdges) {
  if (!haveModel()) GTEST_SKIP() << "Model PLY not found: " << AR4_MODEL_PLY;
  const std::vector<Eigen::Matrix4f> pair{boxPose(-0.0225f, 0.f, dirOf(90, 0)), boxPose(0.0225f, 0.f, dirOf(90, 0))};
  auto bin = makeBin(pair, 4);
  CloudXYZ kept;  // drop box-top points within 3 mm of the pair's outline (long axis = camera y)
  for (const auto & p : bin.cloud) {
    if (p.z < kFloorZ - 0.01 && (std::abs(p.x) > 0.042f || std::abs(p.y) > 0.057f)) continue;
    kept.push_back(p);
  }
  const auto poses = estimateDepthPoses(kept, kK, bin.roi, model());
  for (const auto & gt : pair) {
    bool found = false;
    for (const auto & p : poses) found |= rotErr(p.pose, gt) <= 3.0 && transErr(p.pose, gt) <= 0.005;
    EXPECT_TRUE(found) << "box at x " << gt(0, 3) << " missing";
  }
  for (const auto & p : poses) EXPECT_LE(rotErr(p.pose, pair[0]), 10.0) << "box across the pair";
}

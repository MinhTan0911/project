#include "ar4_core/depth_cloud.hpp"
#include "ar4_core/depth_pose.hpp"
#include "ar4_core/icp_refine.hpp"
#include "ar4_core/init_pose.hpp"
#include "ar4_core/model_prep.hpp"
#include "ar4_core/pick_select.hpp"
#include "ar4_core/sample_io.hpp"
#include "ar4_core/scene_crop.hpp"
#include "synthetic_bin.hpp"

#include <gtest/gtest.h>
#include <pcl/common/io.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>

#include <chrono>
#include <filesystem>
#include <iostream>

#ifndef AR4_SAMPLE_DIR
#define AR4_SAMPLE_DIR ""
#endif
#ifndef AR4_MODEL_PLY
#define AR4_MODEL_PLY ""
#endif

using namespace ar4_perception;
using namespace synth;

namespace {

// Ground truth: centre and outward normal of the face looking most towards the camera.
void gtFace(const Eigen::Matrix4f & T, Eigen::Vector3f & c, Eigen::Vector3f & n) {
  const float h[3] = {0.0225f, 0.015f, 0.06f};
  float best = 1e9f;
  for (int a = 0; a < 3; ++a) {
    for (float s : {-1.f, 1.f}) {
      const Eigen::Vector3f d = s * T.block<3, 1>(0, a);
      if (d.z() < best) { best = d.z(); n = d; c = T.block<3, 1>(0, 3) + h[a] * d; }
    }
  }
}

// Candidate = GT pose off by 1 mm and 1 deg.
PickCandidate cand(const Eigen::Matrix4f & gt, double fitness = 0.9, const char * src = "depth", float dx = 0.001f) {
  Eigen::Matrix4f T = gt;
  T.topLeftCorner(3, 3) = Eigen::AngleAxisf(static_cast<float>(M_PI / 180), Eigen::Vector3f::UnitX()) * gt.topLeftCorner(3, 3);
  T(0, 3) += dx;
  return {T, fitness, 0.002, src};
}

std::vector<PickCandidate> cands(const std::vector<Eigen::Matrix4f> & gt) {
  std::vector<PickCandidate> v;
  for (const auto & g : gt) v.push_back(cand(g));
  return v;
}

const PickResult & of(const std::vector<PickResult> & r, int candidate) {
  for (const auto & x : r) if (x.candidate == candidate) return x;
  throw std::runtime_error("candidate missing");
}

void expectAccurate(const std::vector<PickResult> & r, const std::vector<Eigen::Matrix4f> & gt) {
  for (const auto & x : r) {
    if (x.reject == "duplicate") continue;
    Eigen::Vector3f c, n;
    gtFace(gt[x.candidate], c, n);
    EXPECT_LE((x.point - c).norm(), 0.003) << "candidate " << x.candidate;
    EXPECT_LE(std::acos(std::min(1.f, x.normal.dot(n))) * 180 / M_PI, 3.0) << "candidate " << x.candidate;
    EXPECT_NEAR(x.normal.norm(), 1.0, 1e-4);
  }
}

void expectDeterministic(const std::vector<PickCandidate> & c, const Bin & bin, const PickConfig & cfg,
                         const std::vector<PickResult> & first) {
  const auto again = selectPicks(c, bin.cloud, kK, bin.roi, cfg);
  ASSERT_EQ(again.size(), first.size());
  for (size_t i = 0; i < first.size(); ++i) EXPECT_EQ(again[i].candidate, first[i].candidate);
  for (const auto & x : first) if (x.reject.empty()) EXPECT_GT(x.score, 0);
}

Eigen::Matrix4f lifted(Eigen::Matrix4f T, float dz) {
  T(2, 3) += dz;
  return T;
}

// Box with orientation R resting on the floor (farthest corner at kFloorZ), as boxPose does.
Eigen::Matrix4f seated(const Eigen::Matrix3f & R, float x, float y) {
  float zmax = -1e9f;
  for (int i = 0; i < 8; ++i) {
    zmax = std::max(zmax, (R * Eigen::Vector3f((i & 1 ? 1 : -1) * 0.0225f, (i & 2 ? 1 : -1) * 0.015f,
                                               (i & 4 ? 1 : -1) * 0.06f)).z());
  }
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  T.topLeftCorner(3, 3) = R;
  T.topRightCorner(3, 1) = Eigen::Vector3f(x, y, static_cast<float>(kFloorZ) - zmax);
  return T;
}

}  // namespace

TEST(PickSelect, Stacked) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 0)), lifted(boxPose(0, 0, dirOf(90, 0)), -0.030f)};
  const auto bin = makeBin(gt, 1);
  const auto c = cands(gt);
  const auto r = selectPicks(c, bin.cloud, kK, bin.roi);
  ASSERT_EQ(r.size(), 2u);
  EXPECT_EQ(r[0].candidate, 1);
  EXPECT_TRUE(r[0].reject.empty());
  EXPECT_EQ(of(r, 0).reject, "occluded");
  expectAccurate(r, gt);
  expectDeterministic(c, bin, {}, r);
}

TEST(PickSelect, SmallEndUp) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 90))};
  const auto bin = makeBin(gt, 1);
  auto r = selectPicks(cands(gt), bin.cloud, kK, bin.roi);
  ASSERT_EQ(r.size(), 1u);
  EXPECT_TRUE(r[0].reject.empty()) << r[0].reject;
  expectAccurate(r, gt);
  PickConfig cfg;
  cfg.suction_diameter_m = 0.040;
  r = selectPicks(cands(gt), bin.cloud, kK, bin.roi, cfg);
  EXPECT_EQ(r[0].reject, "small_face");
}

TEST(PickSelect, Tilted70) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 70))};
  const auto bin = makeBin(gt, 1);
  auto r = selectPicks(cands(gt), bin.cloud, kK, bin.roi);
  EXPECT_TRUE(r[0].reject.empty()) << r[0].reject;
  EXPECT_NEAR(r[0].tilt_deg, 20.0, 1.5);  // end face, not a side face
  expectAccurate(r, gt);
  PickConfig cfg;
  cfg.max_tilt_deg = 15;
  EXPECT_EQ(selectPicks(cands(gt), bin.cloud, kK, bin.roi, cfg)[0].reject, "tilt");
}

TEST(PickSelect, NearWall) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 0)), boxPose(0.17f, 0, dirOf(90, 0))};
  const auto bin = makeBin(gt, 1);
  const auto c = cands(gt);
  auto r = selectPicks(c, bin.cloud, kK, bin.roi);
  EXPECT_EQ(r[0].candidate, 0);
  EXPECT_LT(of(r, 1).wall_dist_m, of(r, 0).wall_dist_m);
  EXPECT_TRUE(of(r, 1).reject.empty() ? of(r, 1).score < r[0].score : true);
  expectAccurate(r, gt);
  PickConfig cfg;
  cfg.wall_margin_m = 0.05;
  r = selectPicks(c, bin.cloud, kK, bin.roi, cfg);
  EXPECT_EQ(r[0].candidate, 0);
  EXPECT_EQ(of(r, 1).reject, "wall");
}

TEST(PickSelect, Dedup) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 0))};
  const auto bin = makeBin(gt, 1);
  const std::vector<PickCandidate> c = {cand(gt[0], 0.7, "sift", 0.f), cand(gt[0], 0.9, "depth", 0.005f)};
  const auto r = selectPicks(c, bin.cloud, kK, bin.roi);
  ASSERT_EQ(r.size(), 2u);
  EXPECT_EQ(r[0].candidate, 1);
  EXPECT_TRUE(r[0].reject.empty());
  EXPECT_EQ(r[1].reject, "duplicate");
}

TEST(PickSelect, BadConfig) {
  EXPECT_NO_THROW(PickConfig().check());
  PickConfig c;
  c.suction_diameter_m = 0;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = PickConfig();
  c.max_tilt_deg = 91;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = PickConfig();
  c.w_wall = -1;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = PickConfig();
  c.overhang_frac = 1.5;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = PickConfig();
  c.height_tol = -0.001;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = PickConfig();
  c.score_tol = -0.1;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = PickConfig();
  c.cover_frac = 1.5;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = PickConfig();
  c.max_below_floor = -0.001;
  EXPECT_THROW(c.check(), std::invalid_argument);
  c = PickConfig();
  c.box_dims[2] = 0;
  EXPECT_THROW(c.check(), std::invalid_argument);
  EXPECT_THROW(selectPicks({}, CloudXYZ(), kK, cv::Rect(0, 0, 10, 10), c), std::invalid_argument);
}

// Pose slid 40 mm along the box: the cup is still on the box, but a third of the face hangs over the floor.
TEST(PickSelect, OverhangingPoseRejected) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 0))};
  const auto bin = makeBin(gt, 1);
  Eigen::Matrix4f slid = gt[0];
  slid.block<3, 1>(0, 3) += 0.04f * gt[0].block<3, 1>(0, 2);
  const auto r = selectPicks({cand(gt[0]), cand(slid)}, bin.cloud, kK, bin.roi);
  EXPECT_TRUE(of(r, 0).reject.empty());
  EXPECT_EQ(of(r, 1).reject, "overhang");
}

// User 2026-11-26 (live: a box tilted 20 deg was rejected in 2 of 3 calls): along its normal, a tilted face also
// reaches the floor seen past its raised end. Only what the camera sees through the face may count; a pose slid
// 40 mm along the tilted box must still be caught.
TEST(PickSelect, TiltedBoxNotOverhang) {
  for (const double tilt : {15.0, 25.0}) {
    for (const double phi : {0.0, 90.0, 180.0, 270.0}) {
      for (const float x : {-0.08f, 0.0f, 0.08f}) {
        SCOPED_TRACE("tilt " + std::to_string(tilt) + " phi " + std::to_string(phi) + " x " + std::to_string(x));
        const std::vector<Eigen::Matrix4f> gt = {boxPose(x, 0, dirOf(phi, tilt))};
        const auto bin = makeBin(gt, 3);
        EXPECT_NE(of(selectPicks({cand(gt[0])}, bin.cloud, kK, bin.roi), 0).reject, "overhang");
        Eigen::Matrix4f slid = gt[0];
        slid.block<3, 1>(0, 3) += 0.04f * gt[0].block<3, 1>(0, 2);
        EXPECT_EQ(of(selectPicks({cand(slid)}, bin.cloud, kK, bin.roi), 0).reject, "overhang");
      }
    }
  }
}

// User 2026-11-25: a box on its side (long_a/b up, top 45 mm) and a leaning one (front/back up, 15 deg) have their
// face centres at the same height, but the leaning box reaches 60 mm: highest box first, then the suction point.
TEST(PickSelect, HighestCornerFirst) {
  const Eigen::Matrix3f side = boxPose(0, 0, dirOf(90, 0)).topLeftCorner<3, 3>() *
                               Eigen::AngleAxisf(static_cast<float>(M_PI / 2), Eigen::Vector3f::UnitZ()).toRotationMatrix();
  const std::vector<Eigen::Matrix4f> gt = {seated(side, -0.06f, 0), boxPose(0.06f, 0, dirOf(90, 15))};
  const auto bin = makeBin(gt, 1);
  const auto c = cands(gt);
  const auto r = selectPicks(c, bin.cloud, kK, bin.roi);
  ASSERT_TRUE(of(r, 0).reject.empty()) << of(r, 0).reject;
  ASSERT_TRUE(of(r, 1).reject.empty()) << of(r, 1).reject;
  EXPECT_NEAR(of(r, 0).point.z(), of(r, 1).point.z(), 0.003);  // face centres tie (camera looks straight down)
  EXPECT_LT(of(r, 0).tilt_deg + 10, of(r, 1).tilt_deg);         // the flat box has the better suction point
  EXPECT_EQ(r[0].candidate, 1);                                  // but the leaning box is higher
  expectAccurate(r, gt);
  expectDeterministic(c, bin, {}, r);
}

// Floor plane n.p + d = 0 through the synthetic floor point (0, 0, kFloorZ).
Eigen::Vector4f floorThrough(const Eigen::Vector3f & n) {
  return {n.x(), n.y(), n.z(), -n.dot(Eigen::Vector3f(0, 0, static_cast<float>(kFloorZ)))};
}

// "Higher" is along the floor normal, not the camera axis: tilting it by 8 deg lifts one box by 17 mm.
TEST(PickSelect, UpDirection) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(-0.06f, 0, dirOf(90, 0)), boxPose(0.06f, 0, dirOf(90, 0))};
  const auto bin = makeBin(gt, 1);
  const auto c = cands(gt);
  const float s = static_cast<float>(std::sin(8 * M_PI / 180)), k = static_cast<float>(std::cos(8 * M_PI / 180));
  EXPECT_EQ(selectPicks(c, bin.cloud, kK, bin.roi, {}, floorThrough({s, 0, -k}))[0].candidate, 1);
  EXPECT_EQ(selectPicks(c, bin.cloud, kK, bin.roi, {}, floorThrough({-s, 0, -k}))[0].candidate, 0);
}

// Tilt is measured from the floor normal: a box flat to the camera on a floor tilted 20 deg (camera ~20 deg off
// vertical, live 2026-11-26) leans 20 deg. No floor: camera -z, as before.
TEST(PickSelect, TiltFromFloor) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 0))};
  const auto bin = makeBin(gt, 1);
  const float s = static_cast<float>(std::sin(20 * M_PI / 180)), k = static_cast<float>(std::cos(20 * M_PI / 180));
  const auto fl = floorThrough({s, 0, -k});
  EXPECT_NEAR(selectPicks(cands(gt), bin.cloud, kK, bin.roi)[0].tilt_deg, 0.0, 1.0);
  const auto r = selectPicks(cands(gt), bin.cloud, kK, bin.roi, {}, fl);
  EXPECT_NEAR(r[0].tilt_deg, 20.0, 1.0);
  EXPECT_TRUE(r[0].reject.empty()) << r[0].reject;
  PickConfig cfg;
  cfg.max_tilt_deg = 15;
  EXPECT_EQ(selectPicks(cands(gt), bin.cloud, kK, bin.roi, cfg, fl)[0].reject, "tilt");
}

// Two equally good boxes at one height: ICP fitness noise (live 0.76-0.91 for one box) must not decide. Scores within
// score_tol tie and the position order picks: smaller camera x, or smaller y in one column. A real gap still wins.
TEST(PickSelect, TieBreakByPosition) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(-0.05f, 0, dirOf(90, 0)), boxPose(0.05f, 0, dirOf(90, 0))};
  const auto bin = makeBin(gt, 1);
  auto first = [&](const std::vector<PickCandidate> & c, const PickConfig & cfg = {}) {
    const auto r = selectPicks(c, bin.cloud, kK, bin.roi, cfg);
    EXPECT_TRUE(r[0].reject.empty()) << r[0].reject;
    EXPECT_TRUE(r[1].reject.empty()) << r[1].reject;
    return r[0].point.x();
  };
  EXPECT_LT(first({cand(gt[0], 0.85), cand(gt[1], 0.90)}), 0);  // fitness swapped, input order swapped: same box
  EXPECT_LT(first({cand(gt[0], 0.90), cand(gt[1], 0.85)}), 0);
  EXPECT_LT(first({cand(gt[1], 0.90), cand(gt[0], 0.85)}), 0);
  EXPECT_LT(first({cand(gt[1], 0.85), cand(gt[0], 0.90)}), 0);
  EXPECT_GT(first({cand(gt[0], 0.50), cand(gt[1], 0.90)}), 0);  // score gap 0.2 > score_tol: the better box
  PickConfig exact;
  exact.score_tol = 0;
  EXPECT_GT(first({cand(gt[0], 0.85), cand(gt[1], 0.90)}, exact), 0);  // no tolerance: higher fitness, as before

  const std::vector<Eigen::Matrix4f> col = {boxPose(0, 0.05f, dirOf(0, 0)), boxPose(0, -0.05f, dirOf(0, 0))};
  const auto bin2 = makeBin(col, 1);
  for (const auto & c : {std::vector<PickCandidate>{cand(col[0], 0.90), cand(col[1], 0.85)},
                         std::vector<PickCandidate>{cand(col[0], 0.85), cand(col[1], 0.90)}}) {
    const auto r = selectPicks(c, bin2.cloud, kK, bin2.roi);
    ASSERT_TRUE(r[0].reject.empty()) << r[0].reject;
    EXPECT_LT(r[0].point.y(), 0);  // same column: smaller y
  }
}

// A box lying across one end of another (live 2026-11-25): the cup at the centre is free, the face is not.
TEST(PickSelect, Covered) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 0)), lifted(boxPose(0, 0.045f, dirOf(0, 0)), -0.030f)};
  const auto bin = makeBin(gt, 1);
  const auto r = selectPicks(cands(gt), bin.cloud, kK, bin.roi, {}, floorThrough({0, 0, -1}));
  EXPECT_EQ(of(r, 0).reject, "covered");
  PickConfig cfg;
  cfg.cover_frac = 1;  // gate off: the cup check alone lets the pinned box through
  EXPECT_TRUE(of(selectPicks(cands(gt), bin.cloud, kK, bin.roi, cfg, floorThrough({0, 0, -1})), 0).reject.empty());
}

// Standing box sunk 9 cm under the floor whose end face sits on a real top face (live 2026-11-25: bot -87..-92 mm).
TEST(PickSelect, BelowFloor) {
  const std::vector<Eigen::Matrix4f> gt = {boxPose(0, 0, dirOf(90, 0))};
  const auto bin = makeBin(gt, 1);
  Eigen::Matrix4f sunk = Eigen::Matrix4f::Identity();  // model Z (long axis) along camera z: end face up
  sunk.block<3, 1>(0, 3) = Eigen::Vector3f(0, 0, static_cast<float>(kFloorZ) - 0.030f + 0.060f);
  const std::vector<PickCandidate> c = {cand(gt[0]), {sunk, 0.95, 0.002, "depth"}};
  const auto r = selectPicks(c, bin.cloud, kK, bin.roi, {}, floorThrough({0, 0, -1}));
  EXPECT_TRUE(of(r, 0).reject.empty()) << of(r, 0).reject;
  EXPECT_EQ(of(r, 1).reject, "below_floor");
  EXPECT_NE(of(selectPicks(c, bin.cloud, kK, bin.roi), 1).reject, "below_floor");  // no floor known: no check
}

TEST(PickSelect, Timing) {
  const auto bin = makeBin({boxPose(-0.14f, -0.07f, dirOf(90, 0)), boxPose(-0.04f, -0.07f, dirOf(90, 30))}, 3);
  std::vector<PickCandidate> c;
  for (int i = 0; c.size() < 20; ++i) c.push_back(cand(boxPose(-0.17f + 0.034f * (i % 11), -0.1f + 0.1f * (i / 11), dirOf(90, 0))));
  selectPicks(c, bin.cloud, kK, bin.roi);  // warm-up
  const auto t0 = std::chrono::steady_clock::now();
  const auto r = selectPicks(c, bin.cloud, kK, bin.roi);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::cout << "[PickSelect] " << c.size() << " candidates, bin of " << bin.cloud.size() << " points: " << ms << " ms" << std::endl;
  EXPECT_EQ(r.size(), 20u);
#ifdef NDEBUG
  EXPECT_LT(ms, 50.0);
#endif
}

TEST(PickSelect, Sample000) {
  const std::filesystem::path dir = AR4_SAMPLE_DIR;
  if (!std::filesystem::exists(AR4_MODEL_PLY) || !std::filesystem::exists(dir / "info.json")) GTEST_SKIP() << "Missing model or sample";
  const auto model = prepareModel(AR4_MODEL_PLY);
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

  std::vector<PickCandidate> c;
  for (const auto & p : estimateDepthPoses(*clean, sample.K, sample.roi, model)) c.push_back({p.pose, p.fitness, p.rmse_m, "depth"});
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
  const auto ref = refinePose(init->pose, model, scene);
  ASSERT_TRUE(ref.has_value());
  c.push_back({ref->pose, ref->fitness, ref->rmse_m, "sift"});

  const auto r = selectPicks(c, *clean, sample.K, sample.roi);
  for (const auto & x : r) {
    std::cout << "[PickSelect] cand " << x.candidate << " (" << c[x.candidate].source << ") face " << x.face << " point "
              << x.point.transpose() << " n " << x.normal.transpose() << " tilt " << x.tilt_deg << " wall " << x.wall_dist_m
              << " score " << x.score << " reject '" << x.reject << "'\n";
  }
  ASSERT_FALSE(r.empty());
  ASSERT_TRUE(r[0].reject.empty()) << r[0].reject;
  float d2 = 1e9f;
  for (const auto & p : *clean) d2 = std::min(d2, (p.getVector3fMap() - r[0].point).squaredNorm());
  std::cout << "[PickSelect] suction point to cloud: " << std::sqrt(d2) * 1000 << " mm" << std::endl;
  EXPECT_LT(std::sqrt(d2), 0.003f);
}

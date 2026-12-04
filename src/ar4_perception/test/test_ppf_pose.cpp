#include "ar4_core/icp_refine.hpp"
#include "ar4_core/model_prep.hpp"
#include "ar4_core/ppf_pose.hpp"
#include "synthetic_bin.hpp"

#include <gtest/gtest.h>
#include <pcl/common/io.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>

#ifndef AR4_MODEL_PLY
#define AR4_MODEL_PLY ""
#endif

using namespace ar4_perception;

namespace {
double rotErr(const Eigen::Matrix4f & est, const Eigen::Matrix4f & gt) {  // hộp đối xứng 180° quanh mỗi trục
  const Eigen::Matrix3f D = est.block<3, 3>(0, 0).transpose() * gt.block<3, 3>(0, 0);
  double best = 1e9;
  for (int k = 0; k < 4; ++k) {
    Eigen::Matrix3f S = Eigen::Matrix3f::Identity();
    if (k) S = Eigen::AngleAxisf(static_cast<float>(M_PI), Eigen::Vector3f::Unit(k - 1)).toRotationMatrix();
    best = std::min(best, Eigen::AngleAxisf(D * S).angle() * 180.0 / M_PI);
  }
  return best;
}
}  // namespace

TEST(Ppf, TiltedBoxAlone) {
  if (!std::filesystem::exists(AR4_MODEL_PLY)) GTEST_SKIP() << "Model PLY not found";
  const Eigen::Matrix4f gt = synth::boxPose(0.f, 0.f, synth::dirOf(75, 60));  // nghiêng 60°: 2-3 mặt, face-fit yếu
  const auto bin = synth::makeBin({gt}, 1);
  pcl::PointCloud<pcl::PointXYZ>::Ptr obj(new pcl::PointCloud<pcl::PointXYZ>);
  for (const auto & p : bin.cloud) {
    if (p.z < synth::kFloorZ - 0.006 && std::hypot(p.x, p.y) < 0.1) obj->push_back(p);  // bỏ sàn + vách
  }
  pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
  ne.setInputCloud(obj);
  ne.setSearchMethod(pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>));
  ne.setRadiusSearch(0.009);
  ne.setViewPoint(0, 0, 0);
  pcl::PointCloud<pcl::Normal> n;
  ne.compute(n);
  pcl::PointCloud<pcl::PointNormal> scene;
  pcl::concatenateFields(*obj, n, scene);

  const PpfMatcher ppf(AR4_MODEL_PLY);
  const auto hyp = ppf.match(scene);
  ASSERT_FALSE(hyp.empty());
  const auto model = prepareModel(AR4_MODEL_PLY);
  bool hit = false;
  for (const auto & T : hyp) {
    const auto r = refinePose(T, model, scene);
    hit |= r && rotErr(r->pose, gt) <= 3.0 && (r->pose.block<3, 1>(0, 3) - gt.block<3, 1>(0, 3)).norm() <= 0.003;
  }
  EXPECT_TRUE(hit);
}

TEST(Ppf, BadConfig) {
  PpfConfig c;
  EXPECT_NO_THROW(c.check());
  c.dist_step = 0;
  EXPECT_THROW(c.check(), std::invalid_argument);
}

#include "ar4_core/model_prep.hpp"

#include <gtest/gtest.h>
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <vector>

#ifndef AR4_MODEL_PLY
#define AR4_MODEL_PLY ""
#endif

TEST(ModelPrep, BboxMatchesBox) {
  const std::filesystem::path ply_path = AR4_MODEL_PLY;
  if (!std::filesystem::exists(ply_path)) {
    GTEST_SKIP() << "Model PLY not found: " << ply_path;
  }

  const auto model = ar4_perception::prepareModel(ply_path);
  pcl::PointNormal min_pt, max_pt;
  pcl::getMinMax3D(model, min_pt, max_pt);

  const double dx = max_pt.x - min_pt.x;
  const double dy = max_pt.y - min_pt.y;
  const double dz = max_pt.z - min_pt.z;

  EXPECT_NEAR(dx, 0.045, 0.002);
  EXPECT_NEAR(dy, 0.030, 0.002);
  EXPECT_NEAR(dz, 0.120, 0.002);
}

TEST(ModelPrep, VoxelSpacing) {
  const std::filesystem::path ply_path = AR4_MODEL_PLY;
  if (!std::filesystem::exists(ply_path)) {
    GTEST_SKIP() << "Model PLY not found: " << ply_path;
  }

  const auto start = std::chrono::steady_clock::now();
  const auto model = ar4_perception::prepareModel(ply_path);
  const auto elapsed_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

  EXPECT_GE(model.size(), 1500u);
  EXPECT_LE(model.size(), 4000u);

  pcl::KdTreeFLANN<pcl::PointNormal> kdtree;
  kdtree.setInputCloud(model.makeShared());

  double total_dist = 0.0;
  std::vector<int> indices(2);
  std::vector<float> dists_sq(2);
  for (size_t i = 0; i < model.size(); ++i) {
    if (kdtree.nearestKSearch(model.points[i], 2, indices, dists_sq) > 1) {
      total_dist += std::sqrt(dists_sq[1]);
    }
  }

  const double avg_spacing = total_dist / static_cast<double>(model.size());
  std::cout << "[ModelPrep] Points: " << model.size()
            << ", Avg Spacing: " << (avg_spacing * 1000.0) << " mm"
            << ", Time: " << elapsed_ms << " ms" << std::endl;

  EXPECT_GE(avg_spacing, 0.002);
  EXPECT_LE(avg_spacing, 0.004);
}

TEST(ModelPrep, NormalsOutward) {
  const std::filesystem::path ply_path = AR4_MODEL_PLY;
  if (!std::filesystem::exists(ply_path)) {
    GTEST_SKIP() << "Model PLY not found: " << ply_path;
  }

  const auto model = ar4_perception::prepareModel(ply_path);
  ASSERT_FALSE(model.empty());

  Eigen::Vector4f centroid;
  pcl::compute3DCentroid(model, centroid);

  int outward_count = 0;
  for (const auto & pt : model.points) {
    EXPECT_TRUE(std::isfinite(pt.normal_x));
    EXPECT_TRUE(std::isfinite(pt.normal_y));
    EXPECT_TRUE(std::isfinite(pt.normal_z));

    const double norm_len = std::sqrt(pt.normal_x * pt.normal_x +
                                      pt.normal_y * pt.normal_y +
                                      pt.normal_z * pt.normal_z);
    EXPECT_NEAR(norm_len, 1.0, 1e-3);

    const double dot = pt.normal_x * (pt.x - centroid[0]) +
                       pt.normal_y * (pt.y - centroid[1]) +
                       pt.normal_z * (pt.z - centroid[2]);
    if (dot > 0.0) {
      ++outward_count;
    }
  }

  const double outward_ratio = static_cast<double>(outward_count) / static_cast<double>(model.size());
  EXPECT_GE(outward_ratio, 0.95);
}

TEST(ModelPrep, MissingFileThrows) {
  EXPECT_THROW(ar4_perception::prepareModel("non_existent_model_file.ply"), std::runtime_error);

  const std::filesystem::path ply_path = AR4_MODEL_PLY;
  if (std::filesystem::exists(ply_path)) {
    ar4_perception::ModelConfig bad_cfg;
    bad_cfg.leaf = -0.003;
    EXPECT_THROW(ar4_perception::prepareModel(ply_path, bad_cfg), std::runtime_error);
  }
}

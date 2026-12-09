// Guards the single-geometry rule: the IK plugin geometry loaded from config/kinematics.yaml
// must reproduce the FK of the URDF that robot_state_publisher/MoveIt actually use
// (ar4_hardware/urdf/ar4_mks.urdf.xacro -> annin_ar4_description, mk3). The old project
// shipped d4 = 222.64 (0.30 mm off) and an MDH J6 of 84 mm (43 mm off) without any test noticing.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>
#include <urdf/model.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>

#include "ar4_custom_ik_plugin/ar4_custom_ik_solver.hpp"

using ar4_custom_ik_plugin::AR4CustomIKSolver;
using ar4_custom_ik_plugin::JointArray;
using ar4_custom_ik_plugin::SolverConfig;

namespace
{
std::string run(const std::string& cmd)
{
  std::string out;
  std::unique_ptr<FILE, int (*)(FILE*)> p(popen(cmd.c_str(), "r"), pclose);
  if (!p) return out;
  char buf[4096];
  size_t n;
  while ((n = fread(buf, 1, sizeof buf, p.get())) > 0) out.append(buf, n);
  return out;
}

Eigen::Isometry3d pose(const urdf::Pose& p)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() << p.position.x, p.position.y, p.position.z;
  t.linear() = Eigen::Quaterniond(p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z).toRotationMatrix();
  return t;
}

struct Fixture
{
  urdf::Model model;
  SolverConfig cfg;
  JointArray lo{}, hi{};

  Fixture(double override_d4_mm = 0.0)
  {
    const std::string xacro = ament_index_cpp::get_package_share_directory("ar4_hardware") +
                              "/urdf/ar4_mks.urdf.xacro";
    const std::string xml = run("xacro '" + xacro + "' ar_model:=mk3");
    if (!model.initString(xml)) throw std::runtime_error("URDF parse failed");
    const YAML::Node k = YAML::LoadFile(ament_index_cpp::get_package_share_directory("annin_ar4_moveit_config") +
                                        "/config/kinematics.yaml")["ar_manipulator"];
    auto& g = cfg.geometry;
    g.d1_mm = k["d1_mm"].as<double>();
    g.d3_mm = k["d3_mm"].as<double>();
    g.d4_mm = override_d4_mm != 0.0 ? override_d4_mm : k["d4_mm"].as<double>();
    g.a1_mm = k["a1_mm"].as<double>();
    g.a2_mm = k["a2_mm"].as<double>();
    g.tool_z_mm = k["tool_z_mm"].as<double>();
    for (int i = 0; i < 6; ++i) {
      auto j = model.getJoint("joint_" + std::to_string(i + 1));
      lo[i] = j->limits->lower;
      hi[i] = j->limits->upper;
    }
    cfg.joint_limits.lower = lo;
    cfg.joint_limits.upper = hi;
  }

  // base_link -> ee_link from the URDF joint origins/axes.
  Eigen::Isometry3d urdfFk(const JointArray& q) const
  {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    for (auto link = model.getLink("ee_link"); link->name != "base_link"; link = model.getLink(link->getParent()->name)) {
      const auto& j = link->parent_joint;
      Eigen::Isometry3d m = pose(j->parent_to_joint_origin_transform);
      if (j->type == urdf::Joint::REVOLUTE) {
        const int i = std::stoi(j->name.substr(6)) - 1;
        m.rotate(Eigen::AngleAxisd(q[i], Eigen::Vector3d(j->axis.x, j->axis.y, j->axis.z)));
      }
      t = m * t;
    }
    return t;
  }

  double maxPosErrMm(int n) const
  {
    AR4CustomIKSolver s(cfg);
    std::mt19937 rng(7);
    double worst = 0.0;
    for (int k = 0; k < n; ++k) {
      JointArray q;
      for (int i = 0; i < 6; ++i) q[i] = std::uniform_real_distribution<double>(lo[i], hi[i])(rng);
      worst = std::max(worst, (s.forwardKinematicsT07Meters(q).translation() - urdfFk(q).translation()).norm());
    }
    return worst * 1e3;
  }
};
}  // namespace

TEST(UrdfConsistency, KinematicsYamlMatchesUrdfFk)
{
  Fixture f;
  // l6_length (mk3.yaml) is the only J6 source; the plugin tool_z must equal it.
  EXPECT_NEAR(f.model.getJoint("joint_6")->parent_to_joint_origin_transform.position.z * 1e3,
              f.cfg.geometry.tool_z_mm, 1e-6);
  AR4CustomIKSolver s(f.cfg);
  std::mt19937 rng(1);
  double worst_p = 0.0, worst_r = 0.0;
  for (int k = 0; k < 500; ++k) {
    JointArray q;
    for (int i = 0; i < 6; ++i) q[i] = std::uniform_real_distribution<double>(f.lo[i], f.hi[i])(rng);
    const auto a = s.forwardKinematicsT07Meters(q), b = f.urdfFk(q);
    worst_p = std::max(worst_p, (a.translation() - b.translation()).norm());
    worst_r = std::max(worst_r, Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle());
  }
  EXPECT_LT(worst_p * 1e3, 0.01) << "plugin FK vs URDF position (mm)";
  EXPECT_LT(worst_r * 180.0 / M_PI, 0.01) << "plugin FK vs URDF rotation (deg)";
}

TEST(UrdfConsistency, OldD4WouldBeCaught)
{
  // The old project's live value; proves the threshold above actually bites.
  EXPECT_GT(Fixture(222.64).maxPosErrMm(200), 0.2);
}

TEST(UrdfConsistency, IkRoundTripOnUrdfPoses)
{
  Fixture f;
  AR4CustomIKSolver s(f.cfg);
  std::mt19937 rng(3);
  int ok = 0;
  const int n = 500;
  for (int k = 0; k < n; ++k) {
    JointArray q;
    for (int i = 0; i < 6; ++i)
      q[i] = std::uniform_real_distribution<double>(f.lo[i] + 0.05, f.hi[i] - 0.05)(rng);
    const auto target = f.urdfFk(q);
    for (const auto& sol : s.solveAll(target, q)) {
      if (!sol.valid) continue;
      const auto b = f.urdfFk(sol.q);
      if ((b.translation() - target.translation()).norm() < 1e-4 &&
          Eigen::AngleAxisd(b.linear().transpose() * target.linear()).angle() < 1e-3) {
        ++ok;
        break;
      }
    }
  }
  EXPECT_GE(ok, 0.95 * n) << ok << "/" << n << " URDF poses solved";
}

TEST(UrdfConsistency, WristLimitFromKinematicsYamlLosesNoPose)
{
  // kinematics.yaml joint_limit_lower/upper narrow the URDF limits the same way the plugin does
  // (J4 in [-90, 90]). Every pose of the full URDF range must still have a solution.
  Fixture f;
  const YAML::Node k = YAML::LoadFile(ament_index_cpp::get_package_share_directory("annin_ar4_moveit_config") +
                                      "/config/kinematics.yaml")["ar_manipulator"];
  SolverConfig narrow = f.cfg;
  for (int i = 0; i < 6; ++i) {
    narrow.joint_limits.lower[i] = std::max(f.lo[i], k["joint_limit_lower"][i].as<double>());
    narrow.joint_limits.upper[i] = std::min(f.hi[i], k["joint_limit_upper"][i].as<double>());
  }
  ASSERT_LT(narrow.joint_limits.upper[3], f.hi[3]) << "J4 not narrowed by kinematics.yaml";
  AR4CustomIKSolver full(f.cfg), wrist(narrow);
  std::mt19937 rng(5);
  int ok_full = 0, ok_wrist = 0, flipped = 0;
  const int n = 500;
  auto solved = [&](const AR4CustomIKSolver& s, const Eigen::Isometry3d& target, const JointArray& seed) {
    for (const auto& sol : s.solveAll(target, seed)) {
      if (!sol.valid) continue;
      EXPECT_GE(sol.q[3], s.getConfig().joint_limits.lower[3] - 1e-9);
      EXPECT_LE(sol.q[3], s.getConfig().joint_limits.upper[3] + 1e-9);
      const auto b = f.urdfFk(sol.q);
      if ((b.translation() - target.translation()).norm() < 1e-4 &&
          Eigen::AngleAxisd(b.linear().transpose() * target.linear()).angle() < 1e-3)
        return true;
    }
    return false;
  };
  for (int j = 0; j < n; ++j) {
    JointArray q;
    for (int i = 0; i < 6; ++i)
      q[i] = std::uniform_real_distribution<double>(f.lo[i] + 0.05, f.hi[i] - 0.05)(rng);
    const auto target = f.urdfFk(q);
    flipped += std::abs(q[3]) > M_PI / 2;
    ok_full += solved(full, target, q);
    ok_wrist += solved(wrist, target, q);
  }
  EXPECT_GT(flipped, n / 4) << "the sample must include J4 beyond +-90";
  EXPECT_GE(ok_wrist, ok_full) << ok_wrist << " vs " << ok_full << "/" << n;
}

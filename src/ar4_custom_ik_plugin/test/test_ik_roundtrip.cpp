// Standalone round-trip test for the AR4 custom analytic IK solver.
// Strategy: sample random valid joint configs -> FK -> solveAll -> check that
// at least one returned solution reproduces the target pose (and ideally the seed).
// No MoveIt / ROS needed; the solver only depends on Eigen.

#include "ar4_custom_ik_plugin/ar4_custom_ik_solver.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace ar4_custom_ik_plugin;

static double poseTransError(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b)
{
  return (a.translation() - b.translation()).norm();
}

static double poseRotError(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b)
{
  Eigen::AngleAxisd aa(a.rotation().transpose() * b.rotation());
  return std::abs(aa.angle());
}

int main()
{
  SolverConfig cfg;  // defaults: 8-branch analytic, internal FK validation, numerical fallback on
  AR4CustomIKSolver solver(cfg);

  // Sample within slightly-inside-limit ranges to avoid edge degeneracy.
  std::mt19937 rng(12345);
  auto sample = [&](int j) {
    double lo = cfg.joint_limits.lower[j] + 0.05;
    double hi = cfg.joint_limits.upper[j] - 0.05;
    std::uniform_real_distribution<double> d(lo, hi);
    return d(rng);
  };

  const int N = 2000;
  const double pos_tol = 1e-3;   // 1 mm
  const double rot_tol = 1e-2;   // ~0.57 deg

  int fk_ik_ok = 0;          // some solution reproduces the target pose
  int recover_seed = 0;      // some solution matches the original joints
  int no_solution = 0;
  int analytic_only = 0;
  double worst_pos = 0.0, worst_rot = 0.0;

  for (int i = 0; i < N; ++i)
  {
    JointArray q_true;
    for (int j = 0; j < 6; ++j) q_true[j] = sample(j);

    Eigen::Isometry3d target = solver.forwardKinematicsT07Meters(q_true);

    // Seed away from truth so selection logic is actually exercised.
    JointArray seed = q_true;
    for (int j = 0; j < 6; ++j) seed[j] += 0.3 * std::sin(1.7 * i + j);

    auto sols = solver.solveAll(target, seed);

    if (sols.empty()) { ++no_solution; continue; }

    bool pose_match = false, seed_match = false, all_analytic = true;
    for (const auto& s : sols)
    {
      if (!s.valid) continue;
      Eigen::Isometry3d fk = solver.forwardKinematicsT07Meters(s.q);
      double pe = poseTransError(fk, target);
      double re = poseRotError(fk, target);
      if (pe <= pos_tol && re <= rot_tol)
      {
        pose_match = true;
        worst_pos = std::max(worst_pos, pe);
        worst_rot = std::max(worst_rot, re);
      }
      double dq = 0.0;
      for (int j = 0; j < 6; ++j)
        dq = std::max(dq, std::abs(AR4CustomIKSolver::shortestAngularDistance(s.q[j], q_true[j])));
      if (dq <= 1e-3) seed_match = true;
      if (s.source != SolutionSource::ANALYTIC) all_analytic = false;
    }

    if (pose_match) ++fk_ik_ok;
    if (seed_match) ++recover_seed;
    if (all_analytic) ++analytic_only;
  }

  std::printf("=== AR4 custom IK round-trip test ===\n");
  std::printf("samples                : %d\n", N);
  std::printf("FK->IK pose reproduced : %d/%d (%.1f%%)\n", fk_ik_ok, N, 100.0 * fk_ik_ok / N);
  std::printf("original joints found  : %d/%d (%.1f%%)\n", recover_seed, N, 100.0 * recover_seed / N);
  std::printf("no solution at all     : %d/%d (%.1f%%)\n", no_solution, N, 100.0 * no_solution / N);
  std::printf("worst pos err (matched): %.3e m\n", worst_pos);
  std::printf("worst rot err (matched): %.3e rad\n", worst_rot);

  // Pass criteria: the analytic solver should reproduce the commanded pose for
  // the overwhelming majority of reachable random configs.
  bool pass = (fk_ik_ok >= 0.95 * N);
  std::printf("\nRESULT: %s\n", pass ? "PASS" : "FAIL");
  return pass ? 0 : 1;
}

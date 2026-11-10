#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <string>
#include <vector>

namespace ar4_custom_ik_plugin
{

using JointArray = std::array<double, 6>;

enum class SolutionSource
{
  ANALYTIC,
  NUMERICAL_FALLBACK
};

struct SolverGeometry
{
  // Canonical standard-DH of the AR4 mk4, derived directly from the URDF (mk4 2026-06-18)
  // so that FK/IK live in the real base_link/ee_link frame (the old MATLAB MDH table
  // was structurally wrong for this URDF — twist pattern shifted, joint1∥joint2).
  // FK(q) = Rx(pi) * PROD_i mdh(d_i, q_i + off_i, a_i, alpha_i) * Tz(tool_z),  units mm.
  // By construction d2 = d5 = d6 = 0 and a3..a6 = 0; the per-joint offsets off_i and
  // twists alpha_i are structural constants baked into forwardKinematicsT07Meters and
  // solveAnalyticBranch:  off  = [ +90, -90, +180, +180, 0, -90 ] deg  (off6 -90 for mk4)
  //                       alpha = [ +90,   0,  +90,  +90, -90,  0 ] deg.
  // Defaults RE-DERIVED 2026-06-18 for mk4 (Annin-Robotics main URDF, mesh_dir ar4_mk5).
  // kinematics.yaml normally overrides these; they are the no-param fallback only.
  double d1_mm = -169.78;   // joint1 offset along base z (base 92 + 77.78; base is Rx(pi))
  double d3_mm = 0.0;       // official joint_3 has NO 7 mm lateral offset (was -7.0 on fork)
  double d4_mm = 222.94;    // forearm length / wrist reach (joint_5 origin z = -0.22294)
  double a1_mm = 64.15;     // shoulder horizontal offset (joint_2 origin y = 0.06415)
  double a2_mm = 305.0;     // upper-arm length
  double tool_z_mm = 41.0;  // ee_link offset along the joint6 axis (= l6_length on mk4)
};

struct JointLimits
{
  bool enabled = true;
  JointArray lower = { -3.14159265358979323846, -3.14159265358979323846, -3.14159265358979323846,
                       -3.14159265358979323846, -3.14159265358979323846, -3.14159265358979323846 };
  JointArray upper = {  3.14159265358979323846,  3.14159265358979323846,  3.14159265358979323846,
                        3.14159265358979323846,  3.14159265358979323846,  3.14159265358979323846 };
  double margin_rad = 1.0e-9;
};

struct SolverConfig
{
  SolverGeometry geometry;
  JointLimits joint_limits;

  bool validate_with_internal_fk = true;
  double position_tolerance_m = 1.0e-4;
  double orientation_tolerance_rad = 1.0e-3;

  // Singular analytic branches are rejected; this optional internal numerical fallback solves from seed/nearby branches.
  bool enable_numerical_fallback = true;
  int numerical_max_iterations = 80;
  double numerical_fd_step_rad = 1.0e-6;
  double numerical_damping = 1.0e-2;
  double numerical_max_step_rad = 0.20;
  double numerical_position_tolerance_m = 5.0e-5;
  double numerical_orientation_tolerance_rad = 5.0e-4;

  double singular_epsilon = 1.0e-5;
  double duplicate_joint_tolerance_rad = 1.0e-5;

  // Cost used only for selecting among already valid candidates.
  JointArray seed_distance_weights = { 1.0, 1.0, 1.0, 0.35, 0.35, 0.20 };
  double residual_weight = 1.0e-3;
  double numerical_solution_penalty = 1.0e-4;
};

struct IKSolution
{
  JointArray q{};
  int branch = 0;  // 1..8 for analytic; 0 for numerical fallback.
  bool valid = false;
  bool near_singularity = false;
  double score = 0.0;
  double position_error_m = 0.0;
  double orientation_error_rad = 0.0;
  SolutionSource source = SolutionSource::ANALYTIC;
};

class AR4CustomIKSolver
{
public:
  AR4CustomIKSolver() = default;
  explicit AR4CustomIKSolver(const SolverConfig& config);

  void setConfig(const SolverConfig& config);
  const SolverConfig& getConfig() const;

  Eigen::Isometry3d forwardKinematicsT07Meters(const JointArray& q) const;

  std::vector<IKSolution> solveAll(const Eigen::Isometry3d& target_T07_m, const JointArray& seed_q) const;

  static double wrapToPi(double angle);
  static double shortestAngularDistance(double from, double to);

private:
  bool solveAnalyticBranch(const Eigen::Isometry3d& target_T07_m,
                           int branch,
                           JointArray& q_out,
                           bool& near_singularity) const;

  bool refineNumerically(const Eigen::Isometry3d& target_T07_m,
                         const JointArray& start_q,
                         JointArray& refined_q,
                         double& position_error_m,
                         double& orientation_error_rad) const;

  bool isFinite(const JointArray& q) const;
  bool withinJointLimits(const JointArray& q) const;
  JointArray clampToJointLimits(const JointArray& q) const;
  JointArray normalizeJointArray(const JointArray& q) const;

  void evaluateCandidate(const Eigen::Isometry3d& target_T07_m,
                         const JointArray& seed_q,
                         IKSolution& solution) const;

  bool isDuplicate(const std::vector<IKSolution>& solutions, const JointArray& q) const;

  SolverConfig config_;
};

}  // namespace ar4_custom_ik_plugin

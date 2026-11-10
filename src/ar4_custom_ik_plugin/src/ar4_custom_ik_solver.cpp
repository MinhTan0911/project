#include "ar4_custom_ik_plugin/ar4_custom_ik_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace ar4_custom_ik_plugin
{
namespace
{
constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kMmPerMeter = 1000.0;
constexpr double kMeterPerMm = 0.001;
constexpr double kTiny = 1.0e-12;

Eigen::Matrix4d mdh(double d_mm, double theta_rad, double a_mm, double alpha_rad)
{
  // MDH(d, theta, a, alpha) = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
  const double ct = std::cos(theta_rad);
  const double st = std::sin(theta_rad);
  const double ca = std::cos(alpha_rad);
  const double sa = std::sin(alpha_rad);

  Eigen::Matrix4d T;
  T << ct, -st * ca,  st * sa, a_mm * ct,
       st,  ct * ca, -ct * sa, a_mm * st,
      0.0,       sa,       ca,       d_mm,
      0.0,      0.0,      0.0,        1.0;
  return T;
}

double clampValue(double value, double low, double high)
{
  return std::max(low, std::min(high, value));
}

Eigen::Vector3d orientationErrorVector(const Eigen::Matrix3d& target_R, const Eigen::Matrix3d& current_R)
{
  Eigen::Matrix3d R_err = target_R * current_R.transpose();
  Eigen::AngleAxisd aa(R_err);
  double angle = aa.angle();

  if (!std::isfinite(angle))
  {
    return Eigen::Vector3d::Zero();
  }

  // Eigen returns angle in [0, pi]. Axis can be arbitrary when angle is close to zero.
  if (angle < 1.0e-12)
  {
    return Eigen::Vector3d::Zero();
  }

  return aa.axis() * angle;
}

double orientationErrorAngle(const Eigen::Matrix3d& target_R, const Eigen::Matrix3d& current_R)
{
  return orientationErrorVector(target_R, current_R).norm();
}

bool lexicographicByScore(const IKSolution& a, const IKSolution& b)
{
  if (a.score != b.score)
  {
    return a.score < b.score;
  }
  return a.branch < b.branch;
}

}  // namespace

AR4CustomIKSolver::AR4CustomIKSolver(const SolverConfig& config) : config_(config)
{
}

void AR4CustomIKSolver::setConfig(const SolverConfig& config)
{
  config_ = config;
}

const SolverConfig& AR4CustomIKSolver::getConfig() const
{
  return config_;
}

double AR4CustomIKSolver::wrapToPi(double angle)
{
  if (!std::isfinite(angle))
  {
    return angle;
  }

  angle = std::fmod(angle + kPi, 2.0 * kPi);
  if (angle < 0.0)
  {
    angle += 2.0 * kPi;
  }
  return angle - kPi;
}

double AR4CustomIKSolver::shortestAngularDistance(double from, double to)
{
  return wrapToPi(to - from);
}

Eigen::Isometry3d AR4CustomIKSolver::forwardKinematicsT07Meters(const JointArray& q) const
{
  const SolverGeometry& g = config_.geometry;
  constexpr double kHalfPi = kPi / 2.0;

  // base A = Rx(pi): frame0 z points down like URDF z1.
  Eigen::Matrix4d A = Eigen::Matrix4d::Identity();
  A(1, 1) = -1.0;
  A(2, 2) = -1.0;

  // Corrected canonical standard-DH chain (theta = q_i + offset_i).
  const Eigen::Matrix4d T1 = mdh(g.d1_mm, q[0] + kHalfPi, g.a1_mm, kHalfPi);
  const Eigen::Matrix4d T2 = mdh(0.0, q[1] - kHalfPi, g.a2_mm, 0.0);
  const Eigen::Matrix4d T3 = mdh(g.d3_mm, q[2] + kPi, 0.0, kHalfPi);
  const Eigen::Matrix4d T4 = mdh(g.d4_mm, q[3] + kPi, 0.0, kHalfPi);
  const Eigen::Matrix4d T5 = mdh(0.0, q[4], 0.0, -kHalfPi);
  const Eigen::Matrix4d T6 = mdh(0.0, q[5] - kHalfPi, 0.0, 0.0);  // mk4: official joint_6 origin rpy 0 -> off6 = -pi/2 (was +pi/2 for the mk3 fork's rpy 3.1416)

  // tool B = Tz(tool_z): ee_link offset along the joint6 axis.
  Eigen::Matrix4d B = Eigen::Matrix4d::Identity();
  B(2, 3) = g.tool_z_mm;

  Eigen::Matrix4d T_mm = A * T1 * T2 * T3 * T4 * T5 * T6 * B;
  T_mm.block<3, 1>(0, 3) *= kMeterPerMm;

  Eigen::Isometry3d T_m = Eigen::Isometry3d::Identity();
  T_m.matrix() = T_mm;

  // Numerical safety: keep the rotational block orthonormal if tiny accumulated drift appears.
  Eigen::Quaterniond q_rot(T_m.linear());
  q_rot.normalize();
  T_m.linear() = q_rot.toRotationMatrix();
  return T_m;
}

bool AR4CustomIKSolver::solveAnalyticBranch(const Eigen::Isometry3d& target_T07_m,
                                            int branch,
                                            JointArray& q_out,
                                            bool& near_singularity) const
{
  near_singularity = false;
  if (branch < 1 || branch > 8)
  {
    return false;
  }

  const SolverGeometry& g = config_.geometry;
  constexpr double kHalfPi = kPi / 2.0;

  // Map the URDF target (base_link -> ee_link) into the DH chain frame (frame0 -> frame6):
  //   Tdh = A^-1 * target * B^-1,  A = Rx(pi),  B = Tz(tool_z).
  Eigen::Isometry3d A = Eigen::Isometry3d::Identity();
  A.linear() = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();  // Rx(pi)
  Eigen::Isometry3d B = Eigen::Isometry3d::Identity();
  B.translation().z() = g.tool_z_mm * kMeterPerMm;
  const Eigen::Isometry3d Tdh = A.inverse() * target_T07_m * B.inverse();

  const Eigen::Matrix3d R = Tdh.linear();
  const Eigen::Vector3d p_mm = Tdh.translation() * kMmPerMeter;

  // Wrist centre = frame6 origin (d6 = 0 on the canonical table).
  const double wx = p_mm.x();
  const double wy = p_mm.y();
  const double wz = p_mm.z();
  const double rho = std::sqrt(wx * wx + wy * wy);
  if (rho < kTiny)
  {
    return false;
  }

  // theta1 (DH angle) from the offset constraint  wx*sin(th1) - wy*cos(th1) = d2 + d3.
  const double off23 = g.d3_mm;  // d2 = 0 on the canonical table
  const double asin_arg = clampValue(off23 / rho, -1.0, 1.0);
  const double base1 = std::atan2(wy, wx);
  const double the1 = (branch >= 1 && branch <= 4) ? base1 + std::asin(asin_arg)
                                                   : base1 + kPi - std::asin(asin_arg);

  // Planar 2-link (a2, d4) for theta2, theta3.
  const double x1 = (wx * std::cos(the1) + wy * std::sin(the1)) - g.a1_mm;
  const double y1 = wz - g.d1_mm;
  const double r2 = x1 * x1 + y1 * y1;
  const double rr = std::sqrt(r2);
  if (rr < kTiny)
  {
    return false;
  }
  const double K = (r2 + g.a2_mm * g.a2_mm - g.d4_mm * g.d4_mm) / (2.0 * g.a2_mm);
  double cc = K / rr;
  if (std::abs(cc) > 1.0 + 1.0e-9)
  {
    return false;  // wrist centre outside the planar reach
  }
  cc = clampValue(cc, -1.0, 1.0);
  const double elbow = (branch == 1 || branch == 2 || branch == 5 || branch == 6) ? 1.0 : -1.0;
  const double the2 = std::atan2(y1, x1) + elbow * std::acos(cc);
  const double sv = (x1 - g.a2_mm * std::cos(the2)) / g.d4_mm;
  const double cv = -(y1 - g.a2_mm * std::sin(the2)) / g.d4_mm;
  const double the3 = std::atan2(sv, cv) - the2;

  // Wrist: R36 = R03^T * R = Rz(th4) * Ry(-th5) * Rz(th6)  (ZYZ Euler).
  const Eigen::Matrix4d M1 = mdh(g.d1_mm, the1, g.a1_mm, kHalfPi);
  const Eigen::Matrix4d M2 = mdh(0.0, the2, g.a2_mm, 0.0);
  const Eigen::Matrix4d M3 = mdh(g.d3_mm, the3, 0.0, kHalfPi);
  const Eigen::Matrix3d R03 = (M1 * M2 * M3).block<3, 3>(0, 0);
  const Eigen::Matrix3d R36 = R03.transpose() * R;

  const double wrist = (branch == 1 || branch == 3 || branch == 5 || branch == 7) ? 1.0 : -1.0;
  const double beta = std::atan2(wrist * std::hypot(R36(0, 2), R36(1, 2)), R36(2, 2));
  if (std::abs(std::sin(beta)) < config_.singular_epsilon)
  {
    // Wrist singularity: leave q4/q6 to the internal DLS fallback.
    near_singularity = true;
    return false;
  }
  double the4;
  double the6;
  if (wrist > 0.0)
  {
    the4 = std::atan2(R36(1, 2), R36(0, 2));
    the6 = std::atan2(R36(2, 1), -R36(2, 0));
  }
  else
  {
    the4 = std::atan2(-R36(1, 2), -R36(0, 2));
    the6 = std::atan2(-R36(2, 1), R36(2, 0));
  }
  const double the5 = -beta;

  // Joint values are the DH angles minus the structural offsets:
  //   off = [ +pi/2, -pi/2, +pi, +pi, 0, -pi/2 ]  (mk4: official joint_6 origin rpy 0).
  q_out = normalizeJointArray({
    the1 - kHalfPi,
    the2 + kHalfPi,
    the3 - kPi,
    the4 - kPi,
    the5,
    the6 + kHalfPi
  });

  return isFinite(q_out) && withinJointLimits(q_out);
}

std::vector<IKSolution> AR4CustomIKSolver::solveAll(const Eigen::Isometry3d& target_T07_m, const JointArray& seed_q) const
{
  std::vector<IKSolution> solutions;

  for (int branch = 1; branch <= 8; ++branch)
  {
    JointArray q{};
    bool near_singularity = false;
    if (!solveAnalyticBranch(target_T07_m, branch, q, near_singularity))
    {
      continue;
    }

    if (isDuplicate(solutions, q))
    {
      continue;
    }

    IKSolution solution;
    solution.q = q;
    solution.branch = branch;
    solution.near_singularity = near_singularity;
    solution.source = SolutionSource::ANALYTIC;
    evaluateCandidate(target_T07_m, seed_q, solution);

    if (solution.valid)
    {
      solutions.push_back(solution);
    }
  }

  if (config_.enable_numerical_fallback)
  {
    std::vector<JointArray> numerical_starts;
    numerical_starts.push_back(normalizeJointArray(seed_q));

    // Also try analytic branches as starts, even if they were rejected by FK validation or duplicated.
    for (int branch = 1; branch <= 8; ++branch)
    {
      JointArray analytic_q{};
      bool near_singularity = false;
      if (solveAnalyticBranch(target_T07_m, branch, analytic_q, near_singularity))
      {
        numerical_starts.push_back(analytic_q);
      }
    }

    std::sort(numerical_starts.begin(), numerical_starts.end(), [this, &seed_q](const JointArray& a, const JointArray& b) {
      double score_a = 0.0;
      double score_b = 0.0;
      for (std::size_t i = 0; i < a.size(); ++i)
      {
        const double da = shortestAngularDistance(seed_q[i], a[i]);
        const double db = shortestAngularDistance(seed_q[i], b[i]);
        score_a += config_.seed_distance_weights[i] * da * da;
        score_b += config_.seed_distance_weights[i] * db * db;
      }
      return score_a < score_b;
    });

    for (const JointArray& start_q : numerical_starts)
    {
      JointArray refined_q{};
      double pos_err = std::numeric_limits<double>::infinity();
      double ori_err = std::numeric_limits<double>::infinity();
      if (!refineNumerically(target_T07_m, start_q, refined_q, pos_err, ori_err))
      {
        continue;
      }

      if (isDuplicate(solutions, refined_q))
      {
        continue;
      }

      IKSolution solution;
      solution.q = refined_q;
      solution.branch = 0;
      solution.source = SolutionSource::NUMERICAL_FALLBACK;
      solution.position_error_m = pos_err;
      solution.orientation_error_rad = ori_err;
      evaluateCandidate(target_T07_m, seed_q, solution);
      solution.score += config_.numerical_solution_penalty;

      if (solution.valid)
      {
        solutions.push_back(solution);
      }
    }
  }

  std::sort(solutions.begin(), solutions.end(), lexicographicByScore);
  return solutions;
}

bool AR4CustomIKSolver::refineNumerically(const Eigen::Isometry3d& target_T07_m,
                                          const JointArray& start_q,
                                          JointArray& refined_q,
                                          double& position_error_m,
                                          double& orientation_error_rad) const
{
  JointArray q = clampToJointLimits(normalizeJointArray(start_q));
  const double fd_step = std::max(config_.numerical_fd_step_rad, 1.0e-8);
  const double damping = std::max(config_.numerical_damping, 1.0e-8);

  for (int iter = 0; iter < config_.numerical_max_iterations; ++iter)
  {
    const Eigen::Isometry3d current_T = forwardKinematicsT07Meters(q);
    const Eigen::Vector3d position_error = target_T07_m.translation() - current_T.translation();
    const Eigen::Vector3d orientation_error = orientationErrorVector(target_T07_m.linear(), current_T.linear());

    position_error_m = position_error.norm();
    orientation_error_rad = orientation_error.norm();

    if (position_error_m <= config_.numerical_position_tolerance_m &&
        orientation_error_rad <= config_.numerical_orientation_tolerance_rad && withinJointLimits(q))
    {
      refined_q = normalizeJointArray(q);
      return true;
    }

    Eigen::Matrix<double, 6, 1> error;
    error.template block<3, 1>(0, 0) = position_error;
    error.template block<3, 1>(3, 0) = orientation_error;

    Eigen::Matrix<double, 6, 6> J;
    J.setZero();

    for (std::size_t j = 0; j < q.size(); ++j)
    {
      JointArray q_eps = q;
      q_eps[j] = wrapToPi(q_eps[j] + fd_step);
      q_eps = clampToJointLimits(q_eps);

      const Eigen::Isometry3d eps_T = forwardKinematicsT07Meters(q_eps);
      J.template block<3, 1>(0, static_cast<int>(j)) = (eps_T.translation() - current_T.translation()) / fd_step;
      J.template block<3, 1>(3, static_cast<int>(j)) =
          orientationErrorVector(eps_T.linear(), current_T.linear()) / fd_step;
    }

    const Eigen::Matrix<double, 6, 6> A = J.transpose() * J + damping * damping * Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::Matrix<double, 6, 1> b = J.transpose() * error;
    Eigen::Matrix<double, 6, 1> dq = A.ldlt().solve(b);

    if (!dq.allFinite())
    {
      return false;
    }

    const double step_norm = dq.norm();
    if (step_norm > config_.numerical_max_step_rad && step_norm > kTiny)
    {
      dq *= (config_.numerical_max_step_rad / step_norm);
    }

    for (std::size_t j = 0; j < q.size(); ++j)
    {
      q[j] = wrapToPi(q[j] + dq(static_cast<int>(j)));
    }
    q = clampToJointLimits(q);
  }

  const Eigen::Isometry3d final_T = forwardKinematicsT07Meters(q);
  position_error_m = (target_T07_m.translation() - final_T.translation()).norm();
  orientation_error_rad = orientationErrorAngle(target_T07_m.linear(), final_T.linear());

  if (position_error_m <= config_.position_tolerance_m && orientation_error_rad <= config_.orientation_tolerance_rad &&
      withinJointLimits(q))
  {
    refined_q = normalizeJointArray(q);
    return true;
  }

  return false;
}

bool AR4CustomIKSolver::isFinite(const JointArray& q) const
{
  for (const double value : q)
  {
    if (!std::isfinite(value))
    {
      return false;
    }
  }
  return true;
}

bool AR4CustomIKSolver::withinJointLimits(const JointArray& q) const
{
  if (!config_.joint_limits.enabled)
  {
    return true;
  }

  for (std::size_t i = 0; i < q.size(); ++i)
  {
    if (q[i] < config_.joint_limits.lower[i] - config_.joint_limits.margin_rad ||
        q[i] > config_.joint_limits.upper[i] + config_.joint_limits.margin_rad)
    {
      return false;
    }
  }
  return true;
}

JointArray AR4CustomIKSolver::clampToJointLimits(const JointArray& q) const
{
  JointArray out = q;
  if (!config_.joint_limits.enabled)
  {
    return out;
  }

  for (std::size_t i = 0; i < out.size(); ++i)
  {
    out[i] = clampValue(out[i], config_.joint_limits.lower[i], config_.joint_limits.upper[i]);
  }
  return out;
}

JointArray AR4CustomIKSolver::normalizeJointArray(const JointArray& q) const
{
  JointArray out = q;
  for (double& value : out)
  {
    value = wrapToPi(value);
  }
  return out;
}

void AR4CustomIKSolver::evaluateCandidate(const Eigen::Isometry3d& target_T07_m,
                                          const JointArray& seed_q,
                                          IKSolution& solution) const
{
  solution.q = normalizeJointArray(solution.q);
  solution.valid = isFinite(solution.q) && withinJointLimits(solution.q);

  const Eigen::Isometry3d fk_T = forwardKinematicsT07Meters(solution.q);
  solution.position_error_m = (target_T07_m.translation() - fk_T.translation()).norm();
  solution.orientation_error_rad = orientationErrorAngle(target_T07_m.linear(), fk_T.linear());

  if (config_.validate_with_internal_fk)
  {
    solution.valid = solution.valid &&
                     (solution.position_error_m <= config_.position_tolerance_m) &&
                     (solution.orientation_error_rad <= config_.orientation_tolerance_rad);
  }

  double joint_score = 0.0;
  for (std::size_t i = 0; i < solution.q.size(); ++i)
  {
    const double diff = shortestAngularDistance(seed_q[i], solution.q[i]);
    joint_score += config_.seed_distance_weights[i] * diff * diff;
  }

  const double pos_norm = solution.position_error_m / std::max(config_.position_tolerance_m, 1.0e-12);
  const double ori_norm = solution.orientation_error_rad / std::max(config_.orientation_tolerance_rad, 1.0e-12);
  solution.score = joint_score + config_.residual_weight * (pos_norm * pos_norm + ori_norm * ori_norm);
}

bool AR4CustomIKSolver::isDuplicate(const std::vector<IKSolution>& solutions, const JointArray& q) const
{
  for (const auto& solution : solutions)
  {
    double max_diff = 0.0;
    for (std::size_t i = 0; i < q.size(); ++i)
    {
      max_diff = std::max(max_diff, std::abs(shortestAngularDistance(solution.q[i], q[i])));
    }
    if (max_diff <= config_.duplicate_joint_tolerance_rad)
    {
      return true;
    }
  }
  return false;
}

}  // namespace ar4_custom_ik_plugin

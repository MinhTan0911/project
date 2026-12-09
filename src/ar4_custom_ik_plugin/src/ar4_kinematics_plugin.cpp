#include "ar4_custom_ik_plugin/ar4_kinematics_plugin.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <string>
#include <stdexcept>

namespace ar4_custom_ik_plugin
{
namespace
{
constexpr double kPi = 3.1415926535897932384626433832795;

Eigen::Isometry3d poseMsgToEigen(const geometry_msgs::msg::Pose& pose)
{
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  if (q.norm() < 1.0e-12 || !std::isfinite(q.norm()))
  {
    q = Eigen::Quaterniond::Identity();
  }
  else
  {
    q.normalize();
  }

  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = q.toRotationMatrix();
  T.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  return T;
}

geometry_msgs::msg::Pose eigenToPoseMsg(const Eigen::Isometry3d& T)
{
  Eigen::Quaterniond q(T.linear());
  q.normalize();

  geometry_msgs::msg::Pose pose;
  pose.position.x = T.translation().x();
  pose.position.y = T.translation().y();
  pose.position.z = T.translation().z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

bool readArray6(const std::vector<double>& input, JointArray& output)
{
  if (input.size() != output.size())
  {
    return false;
  }

  for (std::size_t i = 0; i < output.size(); ++i)
  {
    output[i] = input[i];
  }
  return true;
}

std::vector<double> jointArrayToVector(const JointArray& q)
{
  return std::vector<double>(q.begin(), q.end());
}

}  // namespace

bool AR4KinematicsPlugin::initialize(const rclcpp::Node::SharedPtr& node,
                                     const moveit::core::RobotModel& robot_model,
                                     const std::string& group_name,
                                     const std::string& base_frame,
                                     const std::vector<std::string>& tip_frames,
                                     double search_discretization)
{
  logger_ = node->get_logger();

  if (tip_frames.size() != 1)
  {
    RCLCPP_ERROR(logger_, "AR4 custom IK supports exactly one tip frame; got %zu", tip_frames.size());
    return false;
  }

  storeValues(robot_model, group_name, base_frame, tip_frames, search_discretization);

  const moveit::core::JointModelGroup* joint_model_group = robot_model.getJointModelGroup(group_name);
  if (joint_model_group == nullptr)
  {
    RCLCPP_ERROR(logger_, "JointModelGroup '%s' was not found", group_name.c_str());
    return false;
  }

  joint_names_ = joint_model_group->getActiveJointModelNames();
  if (joint_names_.size() != 6)
  {
    RCLCPP_ERROR(logger_, "AR4 custom IK expects exactly 6 active joints; group '%s' has %zu", group_name.c_str(),
                 joint_names_.size());
    return false;
  }

  link_names_.clear();
  link_names_.push_back(tip_frames[0]);

  SolverConfig config;
  try
  {
    config = readSolverConfig(node, robot_model, joint_model_group);
    solver_.setConfig(config);
  }
  catch (const std::exception& ex)
  {
    RCLCPP_ERROR(logger_, "Invalid AR4 kinematics parameters: %s", ex.what());
    return false;
  }

  RCLCPP_INFO(logger_,
              "AR4 custom IK initialized: group='%s', base='%s', tip='%s', FK validation=%s, numerical fallback=%s",
              group_name.c_str(), base_frame.c_str(), tip_frames[0].c_str(),
              config.validate_with_internal_fk ? "true" : "false",
              config.enable_numerical_fallback ? "true" : "false");
  RCLCPP_INFO(logger_, "AR4 DH [mm]: d1=%.4f d3=%.4f d4=%.4f a1=%.4f a2=%.4f tool_z=%.4f",
              config.geometry.d1_mm, config.geometry.d3_mm, config.geometry.d4_mm, config.geometry.a1_mm,
              config.geometry.a2_mm, config.geometry.tool_z_mm);

  return true;
}

SolverConfig AR4KinematicsPlugin::readSolverConfig(const rclcpp::Node::SharedPtr& node,
                                                   const moveit::core::RobotModel& robot_model,
                                                   const moveit::core::JointModelGroup* /*joint_model_group*/) const
{
  SolverConfig config;

  // Jazzy removed KinematicsBase::lookupParam. Match MoveIt's per-group namespace
  // and declare missing parameters so launch overrides are applied by rclcpp.
  const auto read_parameter = [this, &node](const std::string& name, auto& value,
                                           const auto& default_value) {
    const std::string key = "robot_description_kinematics." + getGroupName() + "." + name;
    if (!node->has_parameter(key))
      node->declare_parameter(key, rclcpp::ParameterValue(default_value));
    if (!node->get_parameter(key, value))
      throw std::runtime_error("Missing kinematics parameter: " + key);
  };

  read_parameter("d1_mm", config.geometry.d1_mm, config.geometry.d1_mm);
  read_parameter("d3_mm", config.geometry.d3_mm, config.geometry.d3_mm);
  read_parameter("d4_mm", config.geometry.d4_mm, config.geometry.d4_mm);
  read_parameter("a1_mm", config.geometry.a1_mm, config.geometry.a1_mm);
  read_parameter("a2_mm", config.geometry.a2_mm, config.geometry.a2_mm);
  read_parameter("tool_z_mm", config.geometry.tool_z_mm, config.geometry.tool_z_mm);

  read_parameter("validate_with_internal_fk", config.validate_with_internal_fk, config.validate_with_internal_fk);
  read_parameter("position_tolerance_m", config.position_tolerance_m, config.position_tolerance_m);
  read_parameter("orientation_tolerance_rad", config.orientation_tolerance_rad, config.orientation_tolerance_rad);
  read_parameter("singular_epsilon", config.singular_epsilon, config.singular_epsilon);
  read_parameter("duplicate_joint_tolerance_rad", config.duplicate_joint_tolerance_rad,
              config.duplicate_joint_tolerance_rad);

  read_parameter("enable_numerical_fallback", config.enable_numerical_fallback, config.enable_numerical_fallback);
  read_parameter("numerical_max_iterations", config.numerical_max_iterations, config.numerical_max_iterations);
  read_parameter("numerical_fd_step_rad", config.numerical_fd_step_rad, config.numerical_fd_step_rad);
  read_parameter("numerical_damping", config.numerical_damping, config.numerical_damping);
  read_parameter("numerical_max_step_rad", config.numerical_max_step_rad, config.numerical_max_step_rad);
  read_parameter("numerical_position_tolerance_m", config.numerical_position_tolerance_m,
              config.numerical_position_tolerance_m);
  read_parameter("numerical_orientation_tolerance_rad", config.numerical_orientation_tolerance_rad,
              config.numerical_orientation_tolerance_rad);

  read_parameter("residual_weight", config.residual_weight, config.residual_weight);
  read_parameter("numerical_solution_penalty", config.numerical_solution_penalty, config.numerical_solution_penalty);

  std::vector<double> weights;
  read_parameter("seed_distance_weights", weights, weights);
  if (!weights.empty() && !readArray6(weights, config.seed_distance_weights))
  {
    RCLCPP_WARN(logger_, "Parameter seed_distance_weights must contain exactly 6 numbers; using default weights");
  }

  bool enforce_joint_limits = true;
  bool use_moveit_joint_limits = true;
  read_parameter("enforce_joint_limits", enforce_joint_limits, enforce_joint_limits);
  read_parameter("use_moveit_joint_limits", use_moveit_joint_limits, use_moveit_joint_limits);
  read_parameter("joint_limit_margin_rad", config.joint_limits.margin_rad, config.joint_limits.margin_rad);
  config.joint_limits.enabled = enforce_joint_limits;

  if (enforce_joint_limits && use_moveit_joint_limits)
  {
    for (std::size_t i = 0; i < joint_names_.size(); ++i)
    {
      try
      {
        const auto& bounds = robot_model.getVariableBounds(joint_names_[i]);
        if (bounds.position_bounded_)
        {
          config.joint_limits.lower[i] = bounds.min_position_;
          config.joint_limits.upper[i] = bounds.max_position_;
        }
        else
        {
          config.joint_limits.lower[i] = -kPi;
          config.joint_limits.upper[i] = kPi;
        }
      }
      catch (const std::exception& ex)
      {
        RCLCPP_WARN(logger_, "Could not read MoveIt bounds for joint '%s': %s. Falling back to [-pi, pi].",
                    joint_names_[i].c_str(), ex.what());
        config.joint_limits.lower[i] = -kPi;
        config.joint_limits.upper[i] = kPi;
      }
    }
  }

  std::vector<double> lower_override;
  std::vector<double> upper_override;
  read_parameter("joint_limit_lower", lower_override, lower_override);
  read_parameter("joint_limit_upper", upper_override, upper_override);
  if (!lower_override.empty() || !upper_override.empty())
  {
    JointArray lower = config.joint_limits.lower;
    JointArray upper = config.joint_limits.upper;
    const bool lower_ok = readArray6(lower_override, lower);
    const bool upper_ok = readArray6(upper_override, upper);
    if (lower_ok && upper_ok)
    {
      // Overrides only narrow the limits set above (MoveIt model bounds), never widen them.
      for (std::size_t i = 0; i < lower.size(); ++i)
      {
        config.joint_limits.lower[i] = std::max(config.joint_limits.lower[i], lower[i]);
        config.joint_limits.upper[i] = std::min(config.joint_limits.upper[i], upper[i]);
      }
      config.joint_limits.enabled = true;
    }
    else
    {
      RCLCPP_WARN(logger_, "joint_limit_lower and joint_limit_upper must both contain exactly 6 numbers; ignoring overrides");
    }
  }

  return config;
}

bool AR4KinematicsPlugin::getPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                        const std::vector<double>& ik_seed_state,
                                        std::vector<double>& solution,
                                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                                        const kinematics::KinematicsQueryOptions& options) const
{
  (void)options;
  return solve(ik_pose, ik_seed_state, {}, solution, IKCallbackFn(), error_code);
}

bool AR4KinematicsPlugin::searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                           const std::vector<double>& ik_seed_state,
                                           double timeout,
                                           std::vector<double>& solution,
                                           moveit_msgs::msg::MoveItErrorCodes& error_code,
                                           const kinematics::KinematicsQueryOptions& options) const
{
  (void)timeout;
  (void)options;
  return solve(ik_pose, ik_seed_state, {}, solution, IKCallbackFn(), error_code);
}

bool AR4KinematicsPlugin::searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                           const std::vector<double>& ik_seed_state,
                                           double timeout,
                                           const std::vector<double>& consistency_limits,
                                           std::vector<double>& solution,
                                           moveit_msgs::msg::MoveItErrorCodes& error_code,
                                           const kinematics::KinematicsQueryOptions& options) const
{
  (void)timeout;
  (void)options;
  return solve(ik_pose, ik_seed_state, consistency_limits, solution, IKCallbackFn(), error_code);
}

bool AR4KinematicsPlugin::searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                           const std::vector<double>& ik_seed_state,
                                           double timeout,
                                           std::vector<double>& solution,
                                           const IKCallbackFn& solution_callback,
                                           moveit_msgs::msg::MoveItErrorCodes& error_code,
                                           const kinematics::KinematicsQueryOptions& options) const
{
  (void)timeout;
  (void)options;
  return solve(ik_pose, ik_seed_state, {}, solution, solution_callback, error_code);
}

bool AR4KinematicsPlugin::searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                                           const std::vector<double>& ik_seed_state,
                                           double timeout,
                                           const std::vector<double>& consistency_limits,
                                           std::vector<double>& solution,
                                           const IKCallbackFn& solution_callback,
                                           moveit_msgs::msg::MoveItErrorCodes& error_code,
                                           const kinematics::KinematicsQueryOptions& options) const
{
  (void)timeout;
  (void)options;
  return solve(ik_pose, ik_seed_state, consistency_limits, solution, solution_callback, error_code);
}

bool AR4KinematicsPlugin::solve(const geometry_msgs::msg::Pose& ik_pose,
                                const std::vector<double>& ik_seed_state,
                                const std::vector<double>& consistency_limits,
                                std::vector<double>& solution,
                                const IKCallbackFn& solution_callback,
                                moveit_msgs::msg::MoveItErrorCodes& error_code) const
{
  error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
  solution.clear();

  JointArray seed_q{};
  if (!vectorToJointArray(ik_seed_state, seed_q))
  {
    RCLCPP_DEBUG(logger_, "IK seed state must contain at least 6 joint values; got %zu", ik_seed_state.size());
    return false;
  }

  const Eigen::Isometry3d target_T07_m = poseMsgToEigen(ik_pose);
  const std::vector<IKSolution> candidates = solver_.solveAll(target_T07_m, seed_q);
  if (candidates.empty())
  {
    RCLCPP_DEBUG(logger_, "AR4 custom IK found no candidate solution");
    return false;
  }

  for (const IKSolution& candidate : candidates)
  {
    if (!passesConsistency(candidate.q, ik_seed_state, consistency_limits))
    {
      continue;
    }

    std::vector<double> candidate_solution = jointArrayToVector(candidate.q);

    if (solution_callback)
    {
      moveit_msgs::msg::MoveItErrorCodes callback_error;
      callback_error.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
      solution_callback(ik_pose, candidate_solution, callback_error);
      if (callback_error.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
      {
        continue;
      }
    }

    solution = candidate_solution;
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
    RCLCPP_DEBUG(logger_, "AR4 custom IK accepted %s solution: branch=%d pos_err=%.9f ori_err=%.9f score=%.9f",
                 candidate.source == SolutionSource::ANALYTIC ? "analytic" : "numerical", candidate.branch,
                 candidate.position_error_m, candidate.orientation_error_rad, candidate.score);
    return true;
  }

  return false;
}

bool AR4KinematicsPlugin::getPositionFK(const std::vector<std::string>& link_names,
                                        const std::vector<double>& joint_angles,
                                        std::vector<geometry_msgs::msg::Pose>& poses) const
{
  JointArray q{};
  if (!vectorToJointArray(joint_angles, q))
  {
    return false;
  }

  if (link_names.empty())
  {
    poses.clear();
    return true;
  }

  const std::string& supported_tip = link_names_.front();
  for (const std::string& link_name : link_names)
  {
    if (link_name != supported_tip)
    {
      RCLCPP_DEBUG(logger_, "AR4 custom FK only supports tip link '%s'; requested '%s'", supported_tip.c_str(),
                   link_name.c_str());
      return false;
    }
  }

  const geometry_msgs::msg::Pose pose = eigenToPoseMsg(solver_.forwardKinematicsT07Meters(q));
  poses.assign(link_names.size(), pose);
  return true;
}

const std::vector<std::string>& AR4KinematicsPlugin::getJointNames() const
{
  return joint_names_;
}

const std::vector<std::string>& AR4KinematicsPlugin::getLinkNames() const
{
  return link_names_;
}

bool AR4KinematicsPlugin::passesConsistency(const JointArray& candidate,
                                            const std::vector<double>& seed,
                                            const std::vector<double>& consistency_limits) const
{
  if (consistency_limits.empty())
  {
    return true;
  }

  if (seed.size() < candidate.size() || consistency_limits.size() < candidate.size())
  {
    return false;
  }

  for (std::size_t i = 0; i < candidate.size(); ++i)
  {
    const double diff = std::abs(AR4CustomIKSolver::shortestAngularDistance(seed[i], candidate[i]));
    if (diff > consistency_limits[i])
    {
      return false;
    }
  }

  return true;
}

bool AR4KinematicsPlugin::vectorToJointArray(const std::vector<double>& input, JointArray& output) const
{
  if (input.size() < output.size())
  {
    return false;
  }

  for (std::size_t i = 0; i < output.size(); ++i)
  {
    output[i] = input[i];
  }
  return true;
}

}  // namespace ar4_custom_ik_plugin

PLUGINLIB_EXPORT_CLASS(ar4_custom_ik_plugin::AR4KinematicsPlugin, kinematics::KinematicsBase)

#pragma once

#include "ar4_custom_ik_plugin/ar4_custom_ik_solver.hpp"

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <rclcpp/rclcpp.hpp>

#include <array>
#include <string>
#include <vector>

namespace ar4_custom_ik_plugin
{

class AR4KinematicsPlugin : public kinematics::KinematicsBase
{
public:
  AR4KinematicsPlugin() = default;
  ~AR4KinematicsPlugin() override = default;

  bool initialize(const rclcpp::Node::SharedPtr& node,
                  const moveit::core::RobotModel& robot_model,
                  const std::string& group_name,
                  const std::string& base_frame,
                  const std::vector<std::string>& tip_frames,
                  double search_discretization) override;

  bool getPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                     const std::vector<double>& ik_seed_state,
                     std::vector<double>& solution,
                     moveit_msgs::msg::MoveItErrorCodes& error_code,
                     const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                        const std::vector<double>& ik_seed_state,
                        double timeout,
                        std::vector<double>& solution,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                        const std::vector<double>& ik_seed_state,
                        double timeout,
                        const std::vector<double>& consistency_limits,
                        std::vector<double>& solution,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                        const std::vector<double>& ik_seed_state,
                        double timeout,
                        std::vector<double>& solution,
                        const IKCallbackFn& solution_callback,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose,
                        const std::vector<double>& ik_seed_state,
                        double timeout,
                        const std::vector<double>& consistency_limits,
                        std::vector<double>& solution,
                        const IKCallbackFn& solution_callback,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options = kinematics::KinematicsQueryOptions()) const override;

  bool getPositionFK(const std::vector<std::string>& link_names,
                     const std::vector<double>& joint_angles,
                     std::vector<geometry_msgs::msg::Pose>& poses) const override;

  const std::vector<std::string>& getJointNames() const override;
  const std::vector<std::string>& getLinkNames() const override;

private:
  bool solve(const geometry_msgs::msg::Pose& ik_pose,
             const std::vector<double>& ik_seed_state,
             const std::vector<double>& consistency_limits,
             std::vector<double>& solution,
             const IKCallbackFn& solution_callback,
             moveit_msgs::msg::MoveItErrorCodes& error_code) const;

  SolverConfig readSolverConfig(const rclcpp::Node::SharedPtr& node,
                                const moveit::core::RobotModel& robot_model,
                                const moveit::core::JointModelGroup* joint_model_group) const;

  bool passesConsistency(const JointArray& candidate,
                         const std::vector<double>& seed,
                         const std::vector<double>& consistency_limits) const;

  bool vectorToJointArray(const std::vector<double>& input, JointArray& output) const;

  AR4CustomIKSolver solver_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> link_names_;
  rclcpp::Logger logger_{ rclcpp::get_logger("ar4_custom_ik_plugin") };
};

}  // namespace ar4_custom_ik_plugin

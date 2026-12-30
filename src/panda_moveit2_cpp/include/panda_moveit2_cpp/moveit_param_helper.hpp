#pragma once

#include <chrono>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>

namespace panda_moveit2_cpp
{

/**
 * Fetch MoveIt robot description and kinematics parameters from /move_group
 * when the C++ node is launched directly via `ros2 run` without a launch parameter file.
 * Must be called BEFORE adding `node` to an executor.
 */
inline bool loadMoveItParameters(
  const rclcpp::Node::SharedPtr & node,
  const rclcpp::Logger & logger,
  const std::string & remote_node = "/move_group")
{
  if (node->has_parameter("robot_description") &&
      node->has_parameter("robot_description_semantic"))
  {
    return true;
  }

  auto param_client = std::make_shared<rclcpp::SyncParametersClient>(node, remote_node);
  if (!param_client->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(
      logger,
      "Could not reach '%s' parameter service. Launch panda_demo.launch.py first.",
      remote_node.c_str());
    return false;
  }

  const std::vector<std::string> param_names = {
    "robot_description",
    "robot_description_semantic",
    "robot_description_kinematics.panda_arm.kinematics_solver",
    "robot_description_kinematics.panda_arm.kinematics_solver_search_resolution",
    "robot_description_kinematics.panda_arm.kinematics_solver_timeout",
  };

  auto params = param_client->get_parameters(param_names);
  for (const auto & param : params) {
    if (param.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      continue;
    }
    if (!node->has_parameter(param.get_name())) {
      node->declare_parameter(param.get_name(), param.get_parameter_value());
    } else {
      node->set_parameter(param);
    }
  }

  if (!node->has_parameter("robot_description_semantic")) {
    RCLCPP_ERROR(
      logger,
      "Parameter 'robot_description_semantic' was not available on '%s'.",
      remote_node.c_str());
    return false;
  }

  return true;
}

}  // namespace panda_moveit2_cpp

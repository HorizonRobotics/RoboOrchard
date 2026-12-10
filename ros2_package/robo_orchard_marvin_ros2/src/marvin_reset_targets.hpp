// Project RoboOrchard
//
// Copyright (c) 2026 Horizon Robotics. All Rights Reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//       http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
// implied. See the License for the specific language governing
// permissions and limitations under the License.

#ifndef MARVIN_RESET_TARGETS_HPP_
#define MARVIN_RESET_TARGETS_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>

namespace robo_orchard_marvin_ros2
{

inline constexpr std::size_t kMarvinArmCount = 2;
inline constexpr std::size_t kMarvinJointCount = 7;

using MarvinResetJointArray = std::array<double, kMarvinJointCount>;

inline constexpr MarvinResetJointArray kMarvinLowerLimitsRad{
  -2.96705972839, -2.09439510239, -2.96705972839, -2.53072741539,
  -2.96705972839, -1.0471975512, -1.57079632679};

inline constexpr MarvinResetJointArray kMarvinUpperLimitsRad{
  2.96705972839, 2.09439510239, 2.96705972839, 1.0471975512,
  2.96705972839, 1.0471975512, 1.57079632679};

inline constexpr MarvinResetJointArray kDefaultLeftResetJointPosition{
  -1.040426397546044, 1.2204749291001127, 1.3772794572389973,
  -2.1170258463883616, 1.6675827913433194, -0.11657486664641793,
  0.04081839070213138};

inline constexpr MarvinResetJointArray kDefaultRightResetJointPosition{
  1.040426397546044, 1.2204749291001127, -1.3772794572389973,
  -2.1170258463883616, -1.6675827913433194, -0.11657486664641793,
  -0.04081839070213138};

inline std::optional<MarvinResetJointArray> parse_joint_array(
  const std::vector<double> & values, const std::string & parameter_name,
  std::string * reason = nullptr)
{
  if (values.size() != kMarvinJointCount) {
    if (reason != nullptr) {
      *reason = parameter_name + " must contain seven values";
    }
    return std::nullopt;
  }
  MarvinResetJointArray result{};
  for (std::size_t index = 0; index < kMarvinJointCount; ++index) {
    if (!std::isfinite(values[index])) {
      if (reason != nullptr) {
        *reason = parameter_name + " must contain finite values";
      }
      return std::nullopt;
    }
    if (
      values[index] < kMarvinLowerLimitsRad[index] ||
      values[index] > kMarvinUpperLimitsRad[index])
    {
      if (reason != nullptr) {
        *reason =
          parameter_name + " joint " + std::to_string(index + 1) +
          " is outside URDF limits";
      }
      return std::nullopt;
    }
    result[index] = values[index];
  }
  return result;
}

inline MarvinResetJointArray vector_to_joint_array_or_throw(
  const std::vector<double> & values, const std::string & parameter_name)
{
  std::string reason;
  const auto parsed = parse_joint_array(values, parameter_name, &reason);
  if (!parsed.has_value()) {
    throw std::invalid_argument(reason);
  }
  return *parsed;
}

inline std::array<MarvinResetJointArray, kMarvinArmCount>
declare_reset_joint_positions(rclcpp::Node & node)
{
  return {
    vector_to_joint_array_or_throw(
      node.declare_parameter<std::vector<double>>(
        "left_reset_joint_position",
        std::vector<double>(
          kDefaultLeftResetJointPosition.begin(),
          kDefaultLeftResetJointPosition.end())),
      "left_reset_joint_position"),
    vector_to_joint_array_or_throw(
      node.declare_parameter<std::vector<double>>(
        "right_reset_joint_position",
        std::vector<double>(
          kDefaultRightResetJointPosition.begin(),
          kDefaultRightResetJointPosition.end())),
      "right_reset_joint_position"),
  };
}

inline rcl_interfaces::msg::SetParametersResult apply_reset_parameter_updates(
  const std::vector<rclcpp::Parameter> & parameters,
  const std::function<bool(std::size_t)> & is_arm_resetting,
  std::array<MarvinResetJointArray, kMarvinArmCount> & reset_targets)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;

  std::array<std::optional<MarvinResetJointArray>, kMarvinArmCount> staged{};
  for (const auto & parameter : parameters) {
    std::size_t arm_index = 0;
    if (parameter.get_name() == "left_reset_joint_position") {
      arm_index = 0;
    } else if (parameter.get_name() == "right_reset_joint_position") {
      arm_index = 1;
    } else {
      result.reason =
        "Only left_reset_joint_position and right_reset_joint_position can be "
        "updated at runtime";
      return result;
    }

    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
      result.reason = parameter.get_name() + " must be a double array";
      return result;
    }

    staged[arm_index] = parse_joint_array(
      parameter.as_double_array(), parameter.get_name(), &result.reason);
    if (!staged[arm_index].has_value()) {
      return result;
    }
  }

  for (std::size_t arm_index = 0; arm_index < kMarvinArmCount; ++arm_index) {
    if (staged[arm_index].has_value() && is_arm_resetting(arm_index)) {
      const std::string side = arm_index == 0 ? "left" : "right";
      result.reason =
        "Cannot update " + side +
        "_reset_joint_position while " + side + " arm reset is in progress";
      return result;
    }
  }

  for (std::size_t arm_index = 0; arm_index < kMarvinArmCount; ++arm_index) {
    if (staged[arm_index].has_value()) {
      reset_targets[arm_index] = *staged[arm_index];
    }
  }
  result.successful = true;
  return result;
}

}  // namespace robo_orchard_marvin_ros2

#endif  // MARVIN_RESET_TARGETS_HPP_

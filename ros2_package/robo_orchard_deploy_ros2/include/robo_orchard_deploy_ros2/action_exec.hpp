// Project RoboOrchard
//
// Copyright (c) 2024-2026 Horizon Robotics. All Rights Reserved.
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

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "robo_orchard_deploy_ros2/command_limiter.hpp"
#include "robo_orchard_deploy_ros2/config.hpp"
#include "robo_orchard_deploy_ros2/model_request.hpp"
#include "robo_orchard_deploy_ros2/obs_manager.hpp"

namespace robo_orchard_deploy_ros2 {

bool ValidatePoseRow(const std::vector<double>& row);

class ActionExecutor {
 public:
  ActionExecutor(rclcpp::Node* node, const DeployConfig& config);

  void ResetLimiter();
  int ActionStepCount(const ActionChunk& action) const;
  int ValidatedStepCount(const ActionChunk& action) const;

  std::unordered_map<std::string, EncodedBinaryPart> RemainingActions(
      const ActionChunk& action, int after_index) const;

  void SendAction(
      const ActionChunk& action,
      int action_index,
      std::optional<std::pair<int32_t, uint32_t>> observation_stamp = std::nullopt);

 private:
  struct OutputChannel {
    ActionChannelConfig config;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
  };

  void SendJointAction(
      const OutputChannel& out, const std::vector<double>& positions);
  void SendPoseAction(
      const OutputChannel& out,
      const std::vector<double>& row,
      int action_index,
      std::optional<std::pair<int32_t, uint32_t>> observation_stamp);

  rclcpp::Node* node_;
  DeployConfig config_;
  std::vector<OutputChannel> outputs_;
  CommandLimiter limiter_;
};

}  // namespace robo_orchard_deploy_ros2

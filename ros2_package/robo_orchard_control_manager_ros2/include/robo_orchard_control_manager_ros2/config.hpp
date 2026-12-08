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

#include <optional>
#include <string>
#include <vector>

namespace robo_orchard_control_manager_ros2 {

struct CommandChannelConfig {
  std::string name;
  std::string kind = "joint_command";
  std::string msg_type = "sensor_msgs/msg/JointState";
  std::optional<std::string> autonomous_topic;
  std::optional<std::string> override_topic;
  std::string output_topic;
};

struct ControlManagerConfig {
  std::vector<CommandChannelConfig> channels;
  std::vector<std::string> enable_services;
  std::vector<std::string> reset_services;
  std::vector<std::string> inference_disable_services;
  std::vector<std::string> inference_node_candidates;
  double replay_time_s = 2.0;
  double status_publish_rate_hz = 1.0;
  double service_wait_timeout_s = 5.0;
  double service_response_timeout_s = 60.0;
};

ControlManagerConfig LoadControlManagerConfig(const std::string& config_file);

}  // namespace robo_orchard_control_manager_ros2

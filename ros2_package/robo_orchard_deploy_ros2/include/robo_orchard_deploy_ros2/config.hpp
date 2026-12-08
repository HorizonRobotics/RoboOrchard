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
#include <vector>

namespace robo_orchard_deploy_ros2 {

struct QosProfileConfig {
  int depth = 10;
  int reliability = 1;  // RMW_QOS_POLICY_RELIABILITY_RELIABLE
  int durability = 2;   // RMW_QOS_POLICY_DURABILITY_VOLATILE
  int history = 1;      // RMW_QOS_POLICY_HISTORY_KEEP_LAST
};

enum class ObsChannelKind {
  kImage,
  kCameraInfo,
  kJointState,
};

enum class ImageTransportEncoding {
  kNpy,
  kJpeg,
};

struct ObsChannelConfig {
  ObsChannelKind kind = ObsChannelKind::kImage;
  std::string server_input_key;
  std::string topic;
  std::string msg_type;
  QosProfileConfig qos_profile;
  // Image-specific
  std::string encoding = "bgr8";
  ImageTransportEncoding transport_encoding = ImageTransportEncoding::kNpy;
  int jpeg_quality = 95;
  // JointState-specific
  std::optional<std::vector<std::string>> joint_names;
};

struct ObservationConfig {
  std::vector<ObsChannelConfig> channels;
  double sync_slop = 0.1;
  int sync_queue_size = 1;
  std::optional<std::string> timestamp_channel;
};

enum class ActionChannelKind {
  kJointCommand,
  kPoseCommand,
};

struct ActionChannelConfig {
  ActionChannelKind kind = ActionChannelKind::kJointCommand;
  std::string server_output_key;
  std::string topic;
  std::string msg_type;
  // JointCommand-specific
  std::optional<std::string> server_remaining_key;
  std::vector<std::string> joint_names;
  std::optional<std::vector<double>> velocities;
  std::optional<std::vector<double>> efforts;
  // PoseCommand-specific
  std::string frame_id = "base_link";
};

struct ControlConfig {
  std::vector<ActionChannelConfig> channels;
  double control_frequency = 25.0;
};

struct TrajectoryStitchConfig {
  double max_velocity = 0.0;
  double max_acceleration = 0.0;
  double max_jerk = 0.0;
  double solver_dt = 0.02;
  int horizon_quantum = 16;
  double track_weight = 1.0;
  double terminal_track_weight = 10.0;
  double acceleration_weight = 1e-6;
  double jerk_weight = 2e-6;
  double terminal_velocity_weight = 0.05;
  double terminal_acceleration_weight = 0.05;
};

struct DeployConfig {
  std::string server_url = "http://localhost:2000/holobrain";
  ObservationConfig observation_config;
  ControlConfig control_config;
  double infer_frequency = 1.0;
  int delay_horizon = 10;
  std::optional<int> max_delay_horizon;
  std::optional<double> max_command_velocity;
  std::optional<TrajectoryStitchConfig> trajectory_stitch;
};

DeployConfig LoadDeployConfigFromJsonFile(const std::string& path);
DeployConfig ParseDeployConfigJson(const std::string& json_text);

}  // namespace robo_orchard_deploy_ros2

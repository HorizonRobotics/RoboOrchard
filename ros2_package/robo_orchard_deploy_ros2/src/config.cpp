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

#include "robo_orchard_deploy_ros2/config.hpp"

#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

namespace robo_orchard_deploy_ros2 {
namespace {

using nlohmann::json;

void CheckAllowedKeys(
    const json& obj,
    const std::set<std::string>& allowed,
    const std::string& context) {
  if (!obj.is_object()) {
    throw std::invalid_argument(context + " must be a JSON object");
  }
  for (auto it = obj.begin(); it != obj.end(); ++it) {
    if (allowed.count(it.key()) == 0) {
      throw std::invalid_argument(
          "Unknown field '" + it.key() + "' in " + context);
    }
  }
}

void CheckPositiveFinite(double value, const std::string& name) {
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(name + " must be finite and > 0");
  }
}

void CheckNonNegativeFinite(double value, const std::string& name) {
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument(name + " must be finite and >= 0");
  }
}

void ValidateUniqueNonEmptyNames(
    const std::vector<std::string>& names, const std::string& context) {
  if (names.empty()) {
    throw std::invalid_argument(context + " must not be empty");
  }
  std::set<std::string> seen;
  for (const auto& name : names) {
    if (name.empty()) {
      throw std::invalid_argument(context + " entries must not be empty");
    }
    if (!seen.insert(name).second) {
      throw std::invalid_argument(
          "Duplicated joint name '" + name + "' in " + context);
    }
  }
}

QosProfileConfig ParseQos(const json& j) {
  CheckAllowedKeys(
      j, {"depth", "reliability", "durability", "history"}, "qos_profile");
  QosProfileConfig qos;
  if (j.contains("depth") && !j["depth"].is_null()) {
    qos.depth = j["depth"].get<int>();
  }
  if (j.contains("reliability") && !j["reliability"].is_null()) {
    qos.reliability = j["reliability"].get<int>();
  }
  if (j.contains("durability") && !j["durability"].is_null()) {
    qos.durability = j["durability"].get<int>();
  }
  if (j.contains("history") && !j["history"].is_null()) {
    qos.history = j["history"].get<int>();
  }
  return qos;
}

ObsChannelConfig ParseObsChannel(const json& j) {
  if (!j.is_object()) {
    throw std::invalid_argument("observation channel must be a JSON object");
  }
  ObsChannelConfig ch;
  const std::string kind = j.at("kind").get<std::string>();
  ch.server_input_key = j.at("server_input_key").get<std::string>();
  ch.topic = j.at("topic").get<std::string>();
  if (j.contains("qos_profile") && !j["qos_profile"].is_null()) {
    ch.qos_profile = ParseQos(j["qos_profile"]);
  }

  if (kind == "image") {
    CheckAllowedKeys(
        j,
        {"kind",
         "server_input_key",
         "topic",
         "msg_type",
         "qos_profile",
         "encoding",
         "transport_encoding",
         "jpeg_quality"},
        "image observation channel");
    ch.kind = ObsChannelKind::kImage;
    ch.msg_type = j.value("msg_type", "sensor_msgs/msg/Image");
    if (ch.msg_type != "sensor_msgs/msg/Image" &&
        ch.msg_type != "sensor_msgs/msg/CompressedImage") {
      throw std::invalid_argument(
          "Unsupported msg_type for image channel: " + ch.msg_type);
    }
    ch.encoding = j.value("encoding", "bgr8");
    const std::string transport = j.value("transport_encoding", "npy");
    if (transport == "npy") {
      ch.transport_encoding = ImageTransportEncoding::kNpy;
    } else if (transport == "jpeg") {
      ch.transport_encoding = ImageTransportEncoding::kJpeg;
    } else {
      throw std::invalid_argument("Unsupported transport_encoding: " + transport);
    }
    ch.jpeg_quality = j.value("jpeg_quality", 95);
    if (ch.jpeg_quality < 1 || ch.jpeg_quality > 100) {
      throw std::invalid_argument("jpeg_quality must be in [1, 100]");
    }
  } else if (kind == "camera_info") {
    CheckAllowedKeys(
        j,
        {"kind", "server_input_key", "topic", "msg_type", "qos_profile"},
        "camera_info observation channel");
    ch.kind = ObsChannelKind::kCameraInfo;
    ch.msg_type = j.value("msg_type", "sensor_msgs/msg/CameraInfo");
    if (ch.msg_type != "sensor_msgs/msg/CameraInfo") {
      throw std::invalid_argument(
          "Unsupported msg_type for camera_info channel: " + ch.msg_type);
    }
  } else if (kind == "joint_state") {
    CheckAllowedKeys(
        j,
        {"kind",
         "server_input_key",
         "topic",
         "msg_type",
         "qos_profile",
         "joint_names"},
        "joint_state observation channel");
    ch.kind = ObsChannelKind::kJointState;
    ch.msg_type = j.value("msg_type", "sensor_msgs/msg/JointState");
    if (ch.msg_type != "sensor_msgs/msg/JointState") {
      throw std::invalid_argument(
          "Unsupported msg_type for joint_state channel: " + ch.msg_type);
    }
    if (j.contains("joint_names") && !j["joint_names"].is_null()) {
      ch.joint_names = j["joint_names"].get<std::vector<std::string>>();
      ValidateUniqueNonEmptyNames(*ch.joint_names, "joint_state.joint_names");
    }
  } else {
    throw std::invalid_argument("Unknown observation channel kind: " + kind);
  }
  return ch;
}

ActionChannelConfig ParseActionChannel(const json& j) {
  if (!j.is_object()) {
    throw std::invalid_argument("action channel must be a JSON object");
  }
  ActionChannelConfig ch;
  const std::string kind = j.at("kind").get<std::string>();
  ch.server_output_key = j.at("server_output_key").get<std::string>();
  ch.topic = j.at("topic").get<std::string>();

  if (kind == "joint_command") {
    CheckAllowedKeys(
        j,
        {"kind",
         "server_output_key",
         "topic",
         "msg_type",
         "server_remaining_key",
         "joint_names",
         "velocities",
         "efforts"},
        "joint_command action channel");
    ch.kind = ActionChannelKind::kJointCommand;
    ch.msg_type = j.value("msg_type", "sensor_msgs/msg/JointState");
    if (ch.msg_type != "sensor_msgs/msg/JointState") {
      throw std::invalid_argument(
          "Unsupported msg_type for joint_command channel: " + ch.msg_type);
    }
    if (j.contains("server_remaining_key") && !j["server_remaining_key"].is_null()) {
      ch.server_remaining_key = j["server_remaining_key"].get<std::string>();
    }
    ch.joint_names = j.at("joint_names").get<std::vector<std::string>>();
    ValidateUniqueNonEmptyNames(ch.joint_names, "joint_command.joint_names");
    if (j.contains("velocities") && !j["velocities"].is_null()) {
      ch.velocities = j["velocities"].get<std::vector<double>>();
      if (ch.velocities->size() != ch.joint_names.size()) {
        throw std::invalid_argument("velocities length must match joint_names");
      }
    }
    if (j.contains("efforts") && !j["efforts"].is_null()) {
      ch.efforts = j["efforts"].get<std::vector<double>>();
      if (ch.efforts->size() != ch.joint_names.size()) {
        throw std::invalid_argument("efforts length must match joint_names");
      }
    }
  } else if (kind == "pose_command") {
    CheckAllowedKeys(
        j,
        {"kind", "server_output_key", "topic", "msg_type", "frame_id"},
        "pose_command action channel");
    ch.kind = ActionChannelKind::kPoseCommand;
    ch.msg_type = j.value("msg_type", "nav_msgs/msg/Path");
    if (ch.msg_type != "nav_msgs/msg/Path") {
      throw std::invalid_argument(
          "Unsupported msg_type for pose_command channel: " + ch.msg_type);
    }
    ch.frame_id = j.value("frame_id", "base_link");
    if (ch.frame_id.empty()) {
      throw std::invalid_argument("pose_command.frame_id must not be empty");
    }
  } else {
    throw std::invalid_argument("Unknown action channel kind: " + kind);
  }
  return ch;
}

}  // namespace

DeployConfig ParseDeployConfigJson(const std::string& json_text) {
  const json root = json::parse(json_text);
  CheckAllowedKeys(
      root,
      {"server_url",
       "observation_config",
       "control_config",
       "infer_frequency",
       "delay_horizon",
       "max_delay_horizon",
       "max_command_velocity",
       "trajectory_stitch"},
      "DeployConfig");

  DeployConfig cfg;
  if (root.contains("server_url") && !root["server_url"].is_null()) {
    cfg.server_url = root["server_url"].get<std::string>();
  }

  const auto& obs_j = root.at("observation_config");
  CheckAllowedKeys(
      obs_j,
      {"channels", "sync_slop", "sync_queue_size", "timestamp_channel"},
      "observation_config");
  cfg.observation_config.sync_slop = obs_j.value("sync_slop", 0.1);
  CheckNonNegativeFinite(cfg.observation_config.sync_slop, "sync_slop");
  cfg.observation_config.sync_queue_size = obs_j.value("sync_queue_size", 1);
  if (cfg.observation_config.sync_queue_size <= 0) {
    throw std::invalid_argument("sync_queue_size must be > 0");
  }
  if (obs_j.contains("timestamp_channel") && !obs_j["timestamp_channel"].is_null()) {
    cfg.observation_config.timestamp_channel =
        obs_j["timestamp_channel"].get<std::string>();
  }

  std::set<std::string> obs_keys;
  static const std::set<std::string> kReservedKeys = {
      "instruction", "delay_horizon", "timestamp_ns"};
  for (const auto& ch_j : obs_j.at("channels")) {
    ObsChannelConfig ch = ParseObsChannel(ch_j);
    if (kReservedKeys.count(ch.server_input_key) > 0) {
      throw std::invalid_argument(
          "Observation key conflicts with reserved field: " + ch.server_input_key);
    }
    if (!obs_keys.insert(ch.server_input_key).second) {
      throw std::invalid_argument(
          "Duplicated server_input_key: " + ch.server_input_key);
    }
    cfg.observation_config.channels.push_back(std::move(ch));
  }
  if (cfg.observation_config.channels.empty()) {
    throw std::invalid_argument("observation_config.channels must not be empty");
  }
  if (cfg.observation_config.timestamp_channel.has_value() &&
      obs_keys.count(*cfg.observation_config.timestamp_channel) == 0) {
    throw std::invalid_argument(
        "timestamp_channel does not match any configured channel key");
  }

  const auto& ctrl_j = root.at("control_config");
  CheckAllowedKeys(ctrl_j, {"channels", "control_frequency"}, "control_config");
  cfg.control_config.control_frequency = ctrl_j.value("control_frequency", 25.0);
  CheckPositiveFinite(cfg.control_config.control_frequency, "control_frequency");

  std::set<std::string> output_keys;
  std::set<std::string> request_keys = obs_keys;
  request_keys.insert(kReservedKeys.begin(), kReservedKeys.end());
  for (const auto& ch_j : ctrl_j.at("channels")) {
    ActionChannelConfig ch = ParseActionChannel(ch_j);
    if (!output_keys.insert(ch.server_output_key).second) {
      throw std::invalid_argument(
          "Duplicated server_output_key: " + ch.server_output_key);
    }
    if (ch.server_remaining_key.has_value()) {
      if (!request_keys.insert(*ch.server_remaining_key).second) {
        throw std::invalid_argument(
            "server_remaining_key conflicts with request key: " +
            *ch.server_remaining_key);
      }
    }
    cfg.control_config.channels.push_back(std::move(ch));
  }
  if (cfg.control_config.channels.empty()) {
    throw std::invalid_argument("control_config.channels must not be empty");
  }

  cfg.infer_frequency = root.value("infer_frequency", 1.0);
  CheckPositiveFinite(cfg.infer_frequency, "infer_frequency");

  if (root.contains("delay_horizon") && !root["delay_horizon"].is_null()) {
    cfg.delay_horizon = root["delay_horizon"].get<int>();
  }
  if (root.contains("max_delay_horizon") && !root["max_delay_horizon"].is_null()) {
    const int mdh = root["max_delay_horizon"].get<int>();
    if (mdh < 0) {
      throw std::invalid_argument("max_delay_horizon must be >= 0");
    }
    cfg.max_delay_horizon = mdh;
  }
  if (root.contains("max_command_velocity") && !root["max_command_velocity"].is_null()) {
    const double mcv = root["max_command_velocity"].get<double>();
    CheckPositiveFinite(mcv, "max_command_velocity");
    cfg.max_command_velocity = mcv;
  }
  if (root.contains("trajectory_stitch") && !root["trajectory_stitch"].is_null()) {
    const auto& sj = root.at("trajectory_stitch");
    CheckAllowedKeys(
        sj,
        {"max_velocity",
         "max_acceleration",
         "max_jerk",
         "solver_dt",
         "horizon_quantum",
         "track_weight",
         "terminal_track_weight",
         "acceleration_weight",
         "jerk_weight",
         "terminal_velocity_weight",
         "terminal_acceleration_weight"},
        "trajectory_stitch");
    TrajectoryStitchConfig ts;
    ts.max_velocity = sj.at("max_velocity").get<double>();
    ts.max_acceleration = sj.at("max_acceleration").get<double>();
    ts.max_jerk = sj.at("max_jerk").get<double>();
    ts.solver_dt = sj.value("solver_dt", 0.02);
    ts.horizon_quantum = sj.value("horizon_quantum", 16);
    ts.track_weight = sj.value("track_weight", 1.0);
    ts.terminal_track_weight = sj.value("terminal_track_weight", 10.0);
    ts.acceleration_weight = sj.value("acceleration_weight", 1e-6);
    ts.jerk_weight = sj.value("jerk_weight", 2e-6);
    ts.terminal_velocity_weight = sj.value("terminal_velocity_weight", 0.05);
    ts.terminal_acceleration_weight = sj.value("terminal_acceleration_weight", 0.05);
    CheckPositiveFinite(ts.max_velocity, "trajectory_stitch.max_velocity");
    CheckPositiveFinite(ts.max_acceleration, "trajectory_stitch.max_acceleration");
    CheckPositiveFinite(ts.max_jerk, "trajectory_stitch.max_jerk");
    CheckPositiveFinite(ts.solver_dt, "trajectory_stitch.solver_dt");
    if (ts.horizon_quantum <= 0) {
      throw std::invalid_argument("trajectory_stitch.horizon_quantum must be > 0");
    }
    CheckNonNegativeFinite(ts.track_weight, "trajectory_stitch.track_weight");
    CheckNonNegativeFinite(
        ts.terminal_track_weight, "trajectory_stitch.terminal_track_weight");
    CheckNonNegativeFinite(
        ts.acceleration_weight, "trajectory_stitch.acceleration_weight");
    CheckNonNegativeFinite(ts.jerk_weight, "trajectory_stitch.jerk_weight");
    CheckNonNegativeFinite(
        ts.terminal_velocity_weight,
        "trajectory_stitch.terminal_velocity_weight");
    CheckNonNegativeFinite(
        ts.terminal_acceleration_weight,
        "trajectory_stitch.terminal_acceleration_weight");
    cfg.trajectory_stitch = ts;
  }
  return cfg;
}

DeployConfig LoadDeployConfigFromJsonFile(const std::string& path) {
  std::ifstream in(path);
  if (!in.is_open()) {
    throw std::runtime_error("Failed to open deploy config file: " + path);
  }
  std::ostringstream oss;
  oss << in.rdbuf();
  return ParseDeployConfigJson(oss.str());
}

}  // namespace robo_orchard_deploy_ros2

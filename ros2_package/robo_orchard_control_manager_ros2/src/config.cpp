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

#include "robo_orchard_control_manager_ros2/config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace robo_orchard_control_manager_ros2 {
namespace {

std::string Trim(const std::string& value) {
  auto begin = std::find_if_not(
      value.begin(), value.end(), [](unsigned char ch) { return std::isspace(ch); });
  auto end = std::find_if_not(
      value.rbegin(), value.rend(), [](unsigned char ch) { return std::isspace(ch); })
                 .base();
  if (begin >= end) {
    return "";
  }
  return std::string(begin, end);
}

std::string RequireNonEmptyString(const YAML::Node& node, const std::string& field) {
  if (!node || !node.IsScalar()) {
    throw std::invalid_argument("Field '" + field + "' must be a non-empty string.");
  }
  const std::string trimmed = Trim(node.as<std::string>());
  if (trimmed.empty()) {
    throw std::invalid_argument("Field '" + field + "' must not be empty.");
  }
  return trimmed;
}

std::optional<std::string> OptionalNonEmptyString(
    const YAML::Node& node, const std::string& field) {
  if (!node || node.IsNull()) {
    return std::nullopt;
  }
  return RequireNonEmptyString(node, field);
}

std::vector<std::string> ReadStringList(
    const YAML::Node& parent, const std::string& field) {
  std::vector<std::string> result;
  const YAML::Node node = parent[field];
  if (!node || node.IsNull()) {
    return result;
  }
  if (!node.IsSequence()) {
    throw std::invalid_argument("Field '" + field + "' must be a list.");
  }
  result.reserve(node.size());
  for (std::size_t i = 0; i < node.size(); ++i) {
    result.push_back(RequireNonEmptyString(node[i], field + "[" + std::to_string(i) + "]"));
  }
  return result;
}

void RejectUnknownKeys(
    const YAML::Node& mapping,
    const std::set<std::string>& allowed,
    const std::string& context) {
  for (const auto& entry : mapping) {
    const std::string key = entry.first.as<std::string>();
    if (allowed.find(key) == allowed.end()) {
      throw std::invalid_argument("Unknown key '" + key + "' in " + context + ".");
    }
  }
}

double ReadFiniteDouble(
    const YAML::Node& parent, const std::string& field, double default_value) {
  const YAML::Node node = parent[field];
  if (!node || node.IsNull()) {
    return default_value;
  }
  const double value = node.as<double>();
  if (!std::isfinite(value)) {
    throw std::invalid_argument("Field '" + field + "' must be finite.");
  }
  return value;
}

CommandChannelConfig ParseChannel(const YAML::Node& node) {
  if (!node.IsMap()) {
    throw std::invalid_argument("Each entry in 'channels' must be a mapping.");
  }
  static const std::set<std::string> kAllowed = {
      "name", "kind", "msg_type", "autonomous_topic", "override_topic", "output_topic"};
  RejectUnknownKeys(node, kAllowed, "CommandChannel");

  CommandChannelConfig ch;
  ch.name = RequireNonEmptyString(node["name"], "channels[].name");
  if (node["kind"] && !node["kind"].IsNull()) {
    ch.kind = RequireNonEmptyString(node["kind"], "channels[].kind");
  }
  if (ch.kind != "joint_command") {
    throw std::invalid_argument("Unsupported channel kind: '" + ch.kind + "'.");
  }
  if (node["msg_type"] && !node["msg_type"].IsNull()) {
    ch.msg_type = RequireNonEmptyString(node["msg_type"], "channels[].msg_type");
  }
  ch.autonomous_topic =
      OptionalNonEmptyString(node["autonomous_topic"], "channels[].autonomous_topic");
  ch.override_topic =
      OptionalNonEmptyString(node["override_topic"], "channels[].override_topic");
  ch.output_topic = RequireNonEmptyString(node["output_topic"], "channels[].output_topic");

  if (!ch.autonomous_topic.has_value() && !ch.override_topic.has_value()) {
    throw std::invalid_argument(
        "At least one autonomous_topic or override_topic is required.");
  }
  return ch;
}

}  // namespace

ControlManagerConfig LoadControlManagerConfig(const std::string& config_file) {
  if (!std::filesystem::is_regular_file(config_file)) {
    throw std::runtime_error(
        "Control Manager config file does not exist: " + config_file);
  }

  YAML::Node root;
  try {
    root = YAML::LoadFile(config_file);
  } catch (const YAML::Exception& exc) {
    throw std::invalid_argument(
        "Failed to parse Control Manager config '" + config_file + "': " + exc.what());
  }

  if (!root || !root.IsMap()) {
    throw std::invalid_argument("Control Manager config root must be a mapping.");
  }

  static const std::set<std::string> kAllowedRoot = {
      "channels",
      "enable_services",
      "reset_services",
      "inference_disable_services",
      "inference_node_candidates",
      "replay_time_s",
      "status_publish_rate_hz",
      "service_wait_timeout_s",
      "service_response_timeout_s",
  };
  RejectUnknownKeys(root, kAllowedRoot, "ControlManagerConfig");

  ControlManagerConfig cfg;
  const YAML::Node channels_node = root["channels"];
  if (!channels_node || !channels_node.IsSequence() || channels_node.size() == 0) {
    throw std::invalid_argument("Field 'channels' must be a non-empty list.");
  }
  cfg.channels.reserve(channels_node.size());
  std::set<std::string> seen_names;
  std::set<std::string> seen_outputs;
  for (const auto& entry : channels_node) {
    CommandChannelConfig ch = ParseChannel(entry);
    if (!seen_names.insert(ch.name).second) {
      throw std::invalid_argument("Duplicate channel name: '" + ch.name + "'.");
    }
    if (!seen_outputs.insert(ch.output_topic).second) {
      throw std::invalid_argument("Duplicate output topic: '" + ch.output_topic + "'.");
    }
    cfg.channels.push_back(std::move(ch));
  }

  cfg.enable_services = ReadStringList(root, "enable_services");
  cfg.reset_services = ReadStringList(root, "reset_services");
  cfg.inference_disable_services = ReadStringList(root, "inference_disable_services");
  cfg.inference_node_candidates = ReadStringList(root, "inference_node_candidates");

  static const std::regex kFullNodeName(R"(^(/[A-Za-z_][A-Za-z0-9_]*)+$)");
  for (const auto& candidate : cfg.inference_node_candidates) {
    if (!std::regex_match(candidate, kFullNodeName)) {
      throw std::invalid_argument(
          "Invalid fully qualified node name in inference_node_candidates: '" +
          candidate + "'.");
    }
  }
  if (!cfg.inference_node_candidates.empty() && cfg.inference_disable_services.empty()) {
    throw std::invalid_argument(
        "inference_node_candidates requires inference_disable_services.");
  }

  cfg.replay_time_s = ReadFiniteDouble(root, "replay_time_s", 2.0);
  if (cfg.replay_time_s < 0.0) {
    throw std::invalid_argument("Field 'replay_time_s' must be >= 0.");
  }
  cfg.status_publish_rate_hz = ReadFiniteDouble(root, "status_publish_rate_hz", 1.0);
  if (cfg.status_publish_rate_hz <= 0.0) {
    throw std::invalid_argument("Field 'status_publish_rate_hz' must be > 0.");
  }
  cfg.service_wait_timeout_s = ReadFiniteDouble(root, "service_wait_timeout_s", 5.0);
  if (cfg.service_wait_timeout_s <= 0.0) {
    throw std::invalid_argument("Field 'service_wait_timeout_s' must be > 0.");
  }
  cfg.service_response_timeout_s =
      ReadFiniteDouble(root, "service_response_timeout_s", 60.0);
  if (cfg.service_response_timeout_s <= 0.0) {
    throw std::invalid_argument("Field 'service_response_timeout_s' must be > 0.");
  }

  return cfg;
}

}  // namespace robo_orchard_control_manager_ros2

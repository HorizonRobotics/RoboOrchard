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

#include "robo_orchard_deploy_ros2/action_exec.hpp"

#include <algorithm>
#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "robo_orchard_deploy_ros2/npy_codec.hpp"

namespace robo_orchard_deploy_ros2 {

bool ValidatePoseRow(const std::vector<double>& row) {
  if (row.size() != 7) {
    return false;
  }
  for (double v : row) {
    if (!std::isfinite(v)) {
      return false;
    }
  }
  const double qmax = std::max(
      {std::abs(row[3]), std::abs(row[4]), std::abs(row[5]), std::abs(row[6])});
  return qmax > 0.0;
}

ActionExecutor::ActionExecutor(rclcpp::Node* node, const DeployConfig& config)
    : node_(node),
      config_(config),
      limiter_(config.max_command_velocity, config.control_config.control_frequency) {
  outputs_.reserve(config_.control_config.channels.size());
  for (const auto& ch : config_.control_config.channels) {
    OutputChannel out;
    out.config = ch;
    if (ch.kind == ActionChannelKind::kJointCommand) {
      out.joint_pub =
          node_->create_publisher<sensor_msgs::msg::JointState>(ch.topic, rclcpp::QoS(1));
    } else if (ch.kind == ActionChannelKind::kPoseCommand) {
      out.path_pub = node_->create_publisher<nav_msgs::msg::Path>(ch.topic, rclcpp::QoS(1));
    }
    outputs_.push_back(std::move(out));
  }
}

void ActionExecutor::ResetLimiter() { limiter_.Reset(); }

int ActionExecutor::ActionStepCount(const ActionChunk& action) const {
  if (outputs_.empty()) {
    return 0;
  }
  int common = -1;
  for (const auto& out : outputs_) {
    const auto it = action.find(out.config.server_output_key);
    const int len = (it == action.end()) ? 0 : static_cast<int>(it->second.size());
    if (common < 0) {
      common = len;
    } else if (len != common) {
      RCLCPP_ERROR_THROTTLE(
          node_->get_logger(),
          *node_->get_clock(),
          1000,
          "Action channels returned different step counts, refusing response.");
      return 0;
    }
  }
  return std::max(0, common);
}

int ActionExecutor::ValidatedStepCount(const ActionChunk& action) const {
  const int steps = ActionStepCount(action);
  if (steps == 0) {
    return 0;
  }
  for (const auto& out : outputs_) {
    if (out.config.kind != ActionChannelKind::kPoseCommand) {
      continue;
    }
    const auto& rows = action.at(out.config.server_output_key);
    for (std::size_t i = 0; i < rows.size(); ++i) {
      if (!ValidatePoseRow(rows[i])) {
        RCLCPP_ERROR_THROTTLE(
            node_->get_logger(),
            *node_->get_clock(),
            1000,
            "Channel '%s' has invalid pose at row %zu; refusing response.",
            out.config.server_output_key.c_str(),
            i);
        return 0;
      }
    }
  }
  return steps;
}

std::unordered_map<std::string, EncodedBinaryPart> ActionExecutor::RemainingActions(
    const ActionChunk& action, int after_index) const {
  std::unordered_map<std::string, EncodedBinaryPart> remaining;
  for (const auto& out : outputs_) {
    if (out.config.kind != ActionChannelKind::kJointCommand ||
        !out.config.server_remaining_key.has_value()) {
      continue;
    }
    const auto it = action.find(out.config.server_output_key);
    if (it == action.end()) {
      continue;
    }
    const auto& seq = it->second;
    const std::size_t start = static_cast<std::size_t>(std::max(0, after_index + 1));
    if (start >= seq.size()) {
      continue;
    }
    const std::size_t rows = seq.size() - start;
    const std::size_t cols = seq[start].size();
    std::vector<float> flat;
    flat.reserve(rows * cols);
    for (std::size_t r = start; r < seq.size(); ++r) {
      for (double v : seq[r]) {
        flat.push_back(static_cast<float>(v));
      }
    }
    const std::string& rkey = *out.config.server_remaining_key;
    auto npy = EncodeNpy(
        flat.data(), flat.size() * sizeof(float), "<f4", {rows, cols});
    remaining[rkey] = {rkey + ".bin", "application/octet-stream", std::move(npy)};
  }
  return remaining;
}

void ActionExecutor::SendJointAction(
    const OutputChannel& out, const std::vector<double>& positions) {
  if (positions.size() != out.config.joint_names.size()) {
    RCLCPP_ERROR(
        node_->get_logger(),
        "Channel '%s' expects %zu joints but got %zu, skipping.",
        out.config.server_output_key.c_str(),
        out.config.joint_names.size(),
        positions.size());
    return;
  }
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = node_->get_clock()->now();
  msg.name = out.config.joint_names;
  const std::size_t prev_clamped = limiter_.n_clamped();
  msg.position = limiter_.Apply(positions, out.config.server_output_key);
  if (limiter_.n_clamped() > prev_clamped) {
    RCLCPP_ERROR_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        1000,
        "CommandLimiter clamped joint command for '%s' (total_clamped=%zu, worst_step=%.4f rad).",
        out.config.server_output_key.c_str(),
        limiter_.n_clamped(),
        limiter_.worst_step());
  }
  if (out.config.velocities.has_value()) {
    msg.velocity = *out.config.velocities;
  }
  if (out.config.efforts.has_value()) {
    msg.effort = *out.config.efforts;
  }
  out.joint_pub->publish(msg);
}

void ActionExecutor::SendPoseAction(
    const OutputChannel& out,
    const std::vector<double>& row,
    int action_index,
    std::optional<std::pair<int32_t, uint32_t>> observation_stamp) {
  if (!observation_stamp.has_value()) {
    RCLCPP_ERROR_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        1000,
        "Pose action requires its request's observation timestamp.");
    return;
  }
  if (!ValidatePoseRow(row)) {
    RCLCPP_ERROR_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        1000,
        "Channel '%s' has invalid pose.",
        out.config.server_output_key.c_str());
    return;
  }

  double qw = row[3], qx = row[4], qy = row[5], qz = row[6];
  const double scale =
      std::max({std::abs(qw), std::abs(qx), std::abs(qy), std::abs(qz)});
  qw /= scale;
  qx /= scale;
  qy /= scale;
  qz /= scale;
  const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  qw /= norm;
  qx /= norm;
  qy /= norm;
  qz /= norm;

  nav_msgs::msg::Path msg;
  msg.header.stamp.sec = observation_stamp->first;
  msg.header.stamp.nanosec = observation_stamp->second;
  msg.header.frame_id = out.config.frame_id;

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = out.config.frame_id;
  const int64_t obs_ns =
      static_cast<int64_t>(observation_stamp->first) * 1000000000LL +
      static_cast<int64_t>(observation_stamp->second);
  const int64_t step_ns = static_cast<int64_t>(std::llround(
      static_cast<double>(action_index + 1) * 1e9 /
      config_.control_config.control_frequency));
  const int64_t sample_ns = obs_ns + step_ns;
  pose.header.stamp.sec = static_cast<int32_t>(sample_ns / 1000000000LL);
  pose.header.stamp.nanosec = static_cast<uint32_t>(sample_ns % 1000000000LL);

  pose.pose.position.x = row[0];
  pose.pose.position.y = row[1];
  pose.pose.position.z = row[2];
  pose.pose.orientation.w = qw;
  pose.pose.orientation.x = qx;
  pose.pose.orientation.y = qy;
  pose.pose.orientation.z = qz;

  msg.poses.push_back(std::move(pose));
  out.path_pub->publish(msg);
}

void ActionExecutor::SendAction(
    const ActionChunk& action,
    int action_index,
    std::optional<std::pair<int32_t, uint32_t>> observation_stamp) {
  for (const auto& out : outputs_) {
    const auto it = action.find(out.config.server_output_key);
    if (it == action.end() || it->second.empty()) {
      continue;
    }
    if (action_index < 0 ||
        static_cast<std::size_t>(action_index) >= it->second.size()) {
      continue;
    }
    const auto& row = it->second[static_cast<std::size_t>(action_index)];
    if (out.config.kind == ActionChannelKind::kPoseCommand) {
      SendPoseAction(out, row, action_index, observation_stamp);
    } else {
      SendJointAction(out, row);
    }
  }
}

}  // namespace robo_orchard_deploy_ros2

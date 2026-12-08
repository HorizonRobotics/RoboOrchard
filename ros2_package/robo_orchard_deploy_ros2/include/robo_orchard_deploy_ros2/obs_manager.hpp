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
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "robo_orchard_deploy_ros2/approx_time_sync.hpp"
#include "robo_orchard_deploy_ros2/config.hpp"

namespace robo_orchard_deploy_ros2 {

struct EncodedBinaryPart {
  std::string filename;
  std::string content_type;
  std::vector<uint8_t> bytes;
};

struct JointObservation {
  std::vector<std::string> names;
  std::vector<double> positions;
};

using RawObsMessage = std::variant<
    sensor_msgs::msg::Image::ConstSharedPtr,
    sensor_msgs::msg::CompressedImage::ConstSharedPtr,
    sensor_msgs::msg::CameraInfo::ConstSharedPtr,
    sensor_msgs::msg::JointState::ConstSharedPtr>;

struct DecodedObservation {
  std::unordered_map<std::string, EncodedBinaryPart> binary_parts;
  std::unordered_map<std::string, JointObservation> joint_parts;
  std::pair<int32_t, uint32_t> reference_stamp{0, 0};
  std::optional<int64_t> timestamp_ns;
};

// Decode a single channel message on-demand (called at inference rate, not sub rate).
EncodedBinaryPart EncodeImageMessage(
    const ObsChannelConfig& ch,
    const sensor_msgs::msg::Image& msg);
EncodedBinaryPart EncodeCompressedImageMessage(
    const ObsChannelConfig& ch,
    const sensor_msgs::msg::CompressedImage& msg);
EncodedBinaryPart EncodeCameraInfoMessage(
    const ObsChannelConfig& ch,
    const sensor_msgs::msg::CameraInfo& msg);
JointObservation DecodeJointStateMessage(
    const ObsChannelConfig& ch,
    const sensor_msgs::msg::JointState& msg);

class ObservationManager {
 public:
  ObservationManager(
      rclcpp::Node* node,
      const DeployConfig& config,
      rclcpp::CallbackGroup::SharedPtr sub_group);

  // Returns the newest synchronized snapshot decoded on-demand, or nullopt.
  std::optional<DecodedObservation> GetObservations();

 private:
  struct StampedMsg {
    int64_t stamp_ns = 0;
    std::pair<int32_t, uint32_t> stamp{0, 0};
    RawObsMessage msg;
  };

  void AttemptSubscriptions();
  void OnMessage(std::size_t channel_idx, StampedMsg stamped);

  rclcpp::Node* node_;
  DeployConfig config_;
  rclcpp::CallbackGroup::SharedPtr sub_group_;
  bool init_ready_ = false;
  rclcpp::TimerBase::SharedPtr init_timer_;

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;

  std::mutex mutex_;
  ApproximateTimeSynchronizer<StampedMsg> synchronizer_;
  std::optional<std::vector<StampedMsg>> latest_synced_;
  bool has_new_frame_ = false;
};

}  // namespace robo_orchard_deploy_ros2

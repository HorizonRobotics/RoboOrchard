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

#include "robo_orchard_deploy_ros2/obs_manager.hpp"

#include <cv_bridge/cv_bridge.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <opencv2/imgcodecs.hpp>
#include <cctype>
#include <stdexcept>
#include <unordered_map>

#include "robo_orchard_deploy_ros2/npy_codec.hpp"

namespace robo_orchard_deploy_ros2 {
namespace {

int64_t StampToNs(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

rclcpp::QoS BuildQos(const QosProfileConfig& cfg) {
  rclcpp::QoS qos(cfg.depth);
  if (cfg.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT) {
    qos.best_effort();
  } else {
    qos.reliable();
  }
  if (cfg.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL) {
    qos.transient_local();
  } else {
    qos.durability_volatile();
  }
  if (cfg.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL) {
    qos.keep_all();
  } else {
    qos.keep_last(cfg.depth);
  }
  return qos;
}

std::string CvMatToNpyDescr(int depth) {
  switch (depth) {
    case CV_8U:
      return "|u1";
    case CV_16U:
      return "<u2";
    case CV_32F:
      return "<f4";
    case CV_64F:
      return "<f8";
    default:
      throw std::runtime_error("Unsupported OpenCV mat depth for NPY encoding");
  }
}

EncodedBinaryPart EncodeMat(const ObsChannelConfig& ch, const cv::Mat& mat) {
  if (ch.transport_encoding == ImageTransportEncoding::kJpeg) {
    std::vector<uint8_t> buf;
    const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, ch.jpeg_quality};
    if (!cv::imencode(".jpg", mat, buf, params)) {
      throw std::runtime_error("cv::imencode JPEG failed");
    }
    return {ch.server_input_key + ".jpg", "image/jpeg", std::move(buf)};
  }

  cv::Mat contiguous = mat.isContinuous() ? mat : mat.clone();
  std::vector<std::size_t> shape = {
      static_cast<std::size_t>(contiguous.rows),
      static_cast<std::size_t>(contiguous.cols),
  };
  if (contiguous.channels() > 1) {
    shape.push_back(static_cast<std::size_t>(contiguous.channels()));
  }
  const std::size_t nbytes = contiguous.total() * contiguous.elemSize();
  auto npy = EncodeNpy(
      contiguous.data, nbytes, CvMatToNpyDescr(contiguous.depth()), shape);
  return {ch.server_input_key + ".bin", "application/octet-stream", std::move(npy)};
}

}  // namespace

EncodedBinaryPart EncodeImageMessage(
    const ObsChannelConfig& ch, const sensor_msgs::msg::Image& msg) {
  const std::string desired = (ch.encoding == "passthrough") ? "" : ch.encoding;
  auto cv_ptr = cv_bridge::toCvCopy(msg, desired);
  return EncodeMat(ch, cv_ptr->image);
}

EncodedBinaryPart EncodeCompressedImageMessage(
    const ObsChannelConfig& ch, const sensor_msgs::msg::CompressedImage& msg) {
  if (ch.transport_encoding == ImageTransportEncoding::kJpeg) {
    // Zero-decode passthrough for JPEG compressed images.
    std::string fmt = msg.format;
    std::transform(fmt.begin(), fmt.end(), fmt.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (fmt.find("jpeg") != std::string::npos || fmt.find("jpg") != std::string::npos) {
      return {ch.server_input_key + ".jpg", "image/jpeg", msg.data};
    }
  }
  const std::string desired = (ch.encoding == "passthrough") ? "" : ch.encoding;
  auto cv_ptr = cv_bridge::toCvCopy(msg, desired);
  return EncodeMat(ch, cv_ptr->image);
}

EncodedBinaryPart EncodeCameraInfoMessage(
    const ObsChannelConfig& ch, const sensor_msgs::msg::CameraInfo& msg) {
  auto npy = EncodeNpy(
      msg.p.data(), msg.p.size() * sizeof(double), "<f8", {3, 4});
  return {ch.server_input_key + ".bin", "application/octet-stream", std::move(npy)};
}

JointObservation DecodeJointStateMessage(
    const ObsChannelConfig& ch, const sensor_msgs::msg::JointState& msg) {
  if (msg.name.empty() || msg.name.size() != msg.position.size()) {
    throw std::invalid_argument("Joint names and positions must match and be non-empty");
  }
  std::unordered_map<std::string, double> by_name;
  by_name.reserve(msg.name.size());
  for (std::size_t i = 0; i < msg.name.size(); ++i) {
    if (msg.name[i].empty() || !std::isfinite(msg.position[i])) {
      throw std::invalid_argument("Invalid joint name or non-finite position");
    }
    if (!by_name.emplace(msg.name[i], msg.position[i]).second) {
      throw std::invalid_argument("Duplicate joint name: " + msg.name[i]);
    }
  }

  const auto& selected = ch.joint_names.has_value() ? *ch.joint_names : msg.name;
  JointObservation obs;
  obs.names.reserve(selected.size());
  obs.positions.reserve(selected.size());
  for (const auto& name : selected) {
    const auto it = by_name.find(name);
    if (it == by_name.end()) {
      throw std::out_of_range("Missing joint '" + name + "' in channel " + ch.server_input_key);
    }
    obs.names.push_back(name);
    obs.positions.push_back(it->second);
  }
  return obs;
}

ObservationManager::ObservationManager(
    rclcpp::Node* node,
    const DeployConfig& config,
    rclcpp::CallbackGroup::SharedPtr sub_group)
    : node_(node),
      config_(config),
      sub_group_(std::move(sub_group)),
      synchronizer_(
          config.observation_config.channels.size(),
          static_cast<std::size_t>(std::max(1, config.observation_config.sync_queue_size)),
          static_cast<int64_t>(config.observation_config.sync_slop * 1e9)) {
  init_timer_ = node_->create_wall_timer(
      std::chrono::seconds(1),
      [this]() { this->AttemptSubscriptions(); },
      sub_group_);
}

void ObservationManager::AttemptSubscriptions() {
  if (init_ready_) {
    init_timer_->cancel();
    return;
  }

  const auto topic_map = node_->get_topic_names_and_types();
  const auto& channels = config_.observation_config.channels;
  for (const auto& ch : channels) {
    if (topic_map.find(ch.topic) == topic_map.end()) {
      RCLCPP_WARN(
          node_->get_logger(),
          "Topic '%s' for '%s' not available yet. Retrying...",
          ch.topic.c_str(),
          ch.server_input_key.c_str());
      return;
    }
  }

  rclcpp::SubscriptionOptions opts;
  opts.callback_group = sub_group_;

  for (std::size_t idx = 0; idx < channels.size(); ++idx) {
    const auto& ch = channels[idx];
    const auto qos = BuildQos(ch.qos_profile);
    if (ch.kind == ObsChannelKind::kImage &&
        ch.msg_type == "sensor_msgs/msg/CompressedImage") {
      subscriptions_.push_back(
          node_->create_subscription<sensor_msgs::msg::CompressedImage>(
              ch.topic,
              qos,
              [this, idx](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
                this->OnMessage(
                    idx,
                    {StampToNs(msg->header.stamp),
                     {msg->header.stamp.sec, msg->header.stamp.nanosec},
                     std::move(msg)});
              },
              opts));
    } else if (ch.kind == ObsChannelKind::kImage) {
      subscriptions_.push_back(
          node_->create_subscription<sensor_msgs::msg::Image>(
              ch.topic,
              qos,
              [this, idx](sensor_msgs::msg::Image::ConstSharedPtr msg) {
                this->OnMessage(
                    idx,
                    {StampToNs(msg->header.stamp),
                     {msg->header.stamp.sec, msg->header.stamp.nanosec},
                     std::move(msg)});
              },
              opts));
    } else if (ch.kind == ObsChannelKind::kCameraInfo) {
      subscriptions_.push_back(
          node_->create_subscription<sensor_msgs::msg::CameraInfo>(
              ch.topic,
              qos,
              [this, idx](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
                this->OnMessage(
                    idx,
                    {StampToNs(msg->header.stamp),
                     {msg->header.stamp.sec, msg->header.stamp.nanosec},
                     std::move(msg)});
              },
              opts));
    } else if (ch.kind == ObsChannelKind::kJointState) {
      subscriptions_.push_back(
          node_->create_subscription<sensor_msgs::msg::JointState>(
              ch.topic,
              qos,
              [this, idx](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
                this->OnMessage(
                    idx,
                    {StampToNs(msg->header.stamp),
                     {msg->header.stamp.sec, msg->header.stamp.nanosec},
                     std::move(msg)});
              },
              opts));
    }
  }

  init_ready_ = true;
  init_timer_->cancel();
  RCLCPP_INFO(
      node_->get_logger(),
      "All observation topics are subscribed and synchronized.");
}

void ObservationManager::OnMessage(std::size_t channel_idx, StampedMsg stamped) {
  std::lock_guard<std::mutex> lock(mutex_);
  const int64_t stamp_ns = stamped.stamp_ns;
  auto matched = synchronizer_.Add(channel_idx, stamp_ns, std::move(stamped));
  if (matched.has_value()) {
    latest_synced_ = std::move(*matched);
    has_new_frame_ = true;
  }
}

std::optional<DecodedObservation> ObservationManager::GetObservations() {
  std::vector<StampedMsg> raw;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_new_frame_ || !latest_synced_.has_value()) {
      return std::nullopt;
    }
    has_new_frame_ = false;
    raw = *latest_synced_;
  }

  DecodedObservation out;
  const auto& channels = config_.observation_config.channels;
  int64_t max_stamp_ns = -1;
  for (std::size_t i = 0; i < channels.size(); ++i) {
    const auto& ch = channels[i];
    const auto& stamped = raw[i];
    if (stamped.stamp_ns > max_stamp_ns) {
      max_stamp_ns = stamped.stamp_ns;
      out.reference_stamp = stamped.stamp;
    }
    if (config_.observation_config.timestamp_channel.has_value() &&
        ch.server_input_key == *config_.observation_config.timestamp_channel) {
      out.timestamp_ns = stamped.stamp_ns;
    }

    try {
      if (std::holds_alternative<sensor_msgs::msg::Image::ConstSharedPtr>(stamped.msg)) {
        out.binary_parts[ch.server_input_key] = EncodeImageMessage(
            ch, *std::get<sensor_msgs::msg::Image::ConstSharedPtr>(stamped.msg));
      } else if (std::holds_alternative<sensor_msgs::msg::CompressedImage::ConstSharedPtr>(
                     stamped.msg)) {
        out.binary_parts[ch.server_input_key] = EncodeCompressedImageMessage(
            ch,
            *std::get<sensor_msgs::msg::CompressedImage::ConstSharedPtr>(stamped.msg));
      } else if (std::holds_alternative<sensor_msgs::msg::CameraInfo::ConstSharedPtr>(
                     stamped.msg)) {
        out.binary_parts[ch.server_input_key] = EncodeCameraInfoMessage(
            ch, *std::get<sensor_msgs::msg::CameraInfo::ConstSharedPtr>(stamped.msg));
      } else if (std::holds_alternative<sensor_msgs::msg::JointState::ConstSharedPtr>(
                     stamped.msg)) {
        out.joint_parts[ch.server_input_key] = DecodeJointStateMessage(
            ch, *std::get<sensor_msgs::msg::JointState::ConstSharedPtr>(stamped.msg));
      }
    } catch (const std::exception& exc) {
      RCLCPP_ERROR(
          node_->get_logger(),
          "Dropping observation frame: channel '%s' failed to decode: %s",
          ch.server_input_key.c_str(),
          exc.what());
      return std::nullopt;
    }
  }
  return out;
}

}  // namespace robo_orchard_deploy_ros2

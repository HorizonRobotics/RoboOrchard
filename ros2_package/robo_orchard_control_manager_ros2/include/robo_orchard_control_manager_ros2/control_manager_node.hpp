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
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <robo_orchard_teleop_msg_ros2/msg/control_mode.hpp>
#include <robo_orchard_teleop_msg_ros2/msg/take_over_event.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "robo_orchard_control_manager_ros2/config.hpp"

namespace robo_orchard_control_manager_ros2 {

constexpr const char* kStatusTopic = "/robot/control/status";
constexpr const char* kEventsTopic = "/robot/control/events";
constexpr const char* kAutoService = "/robot/control/auto";
constexpr const char* kTakeoverService = "/robot/control/takeover";
constexpr const char* kStopService = "/robot/control/stop";
constexpr const char* kResetService = "/robot/control/reset";

enum class ControlState {
  kAuto,
  kTakeover,
  kStop,
  kResetting,
};

std::string ControlStateToString(ControlState state);
bool IsLiveOnlyMessageType(const std::string& msg_type);
bool IsTwistMessageType(const std::string& msg_type);

class ControlManagerNode : public rclcpp::Node {
 public:
  explicit ControlManagerNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  ControlState state() const;
  const ControlManagerConfig& config() const { return config_; }

 private:
  struct CommandChannelRuntime {
    CommandChannelConfig config;
    bool is_twist = false;
    bool is_live_only = false;
    rclcpp::GenericPublisher::SharedPtr publisher;
    std::deque<std::pair<int64_t, std::shared_ptr<rclcpp::SerializedMessage>>> history;
  };

  struct ServiceResult {
    std::string service_name;
    bool success = false;
    std::string detail;
  };

  using Trigger = std_srvs::srv::Trigger;
  using NamedClient = std::pair<std::string, rclcpp::Client<Trigger>::SharedPtr>;

  std::vector<NamedClient> CreateClients(const std::vector<std::string>& names);

  void HandleAutonomous(
      CommandChannelRuntime* channel,
      std::shared_ptr<rclcpp::SerializedMessage> message);
  void HandleOverride(
      CommandChannelRuntime* channel,
      std::shared_ptr<rclcpp::SerializedMessage> message);

  void PruneHistoryLocked(CommandChannelRuntime* channel, int64_t now_ns);
  void ClearHistoriesLocked();
  void NeutralizeTwistLocked();
  bool ReplayLocked();
  bool ChangeState(ControlState target, bool emit_event = true);

  bool TryAcquireTransition(Trigger::Response& response);
  void HandleAuto(
      const std::shared_ptr<Trigger::Request>& request,
      std::shared_ptr<Trigger::Response> response);
  void HandleTakeover(
      const std::shared_ptr<Trigger::Request>& request,
      std::shared_ptr<Trigger::Response> response);
  void HandleStop(
      const std::shared_ptr<Trigger::Request>& request,
      std::shared_ptr<Trigger::Response> response);
  void HandleReset(
      const std::shared_ptr<Trigger::Request>& request,
      std::shared_ptr<Trigger::Response> response);

  std::vector<ServiceResult> DisableInferenceForReset();
  std::vector<ServiceResult> CallClientsSequentially(
      const std::vector<NamedClient>& clients, bool stop_on_failure);
  std::vector<ServiceResult> CallClientsConcurrently(
      const std::vector<NamedClient>& clients);
  ServiceResult CallTrigger(
      const std::string& service_name,
      const rclcpp::Client<Trigger>::SharedPtr& client);
  static std::string FormatFailures(
      const std::string& prefix, const std::vector<ServiceResult>& failures);

  void PublishStatus();
  void PublishStatusLocked();
  void PublishEventLocked(
      const std::string& event_type, const std::string& details);

  ControlManagerConfig config_;
  mutable std::mutex state_mutex_;
  std::mutex transition_mutex_;
  ControlState state_ = ControlState::kStop;

  rclcpp::CallbackGroup::SharedPtr command_group_;
  rclcpp::CallbackGroup::SharedPtr transition_group_;
  rclcpp::CallbackGroup::SharedPtr downstream_group_;

  rclcpp::Publisher<robo_orchard_teleop_msg_ros2::msg::ControlMode>::SharedPtr
      status_publisher_;
  rclcpp::Publisher<robo_orchard_teleop_msg_ros2::msg::TakeOverEvent>::SharedPtr
      event_publisher_;

  std::vector<std::unique_ptr<CommandChannelRuntime>> channels_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> command_subscriptions_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::vector<NamedClient> enable_clients_;
  std::vector<NamedClient> reset_clients_;
  std::vector<NamedClient> inference_disable_clients_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> transition_services_;
  rclcpp::SerializedMessage zero_twist_msg_;
};

}  // namespace robo_orchard_control_manager_ros2

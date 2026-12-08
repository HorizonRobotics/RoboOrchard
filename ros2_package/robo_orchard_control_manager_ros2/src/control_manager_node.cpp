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

#include "robo_orchard_control_manager_ros2/control_manager_node.hpp"

#include <chrono>
#include <rclcpp/serialization.hpp>
#include <functional>
#include <future>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robo_orchard_control_manager_ros2 {
namespace {

constexpr double kHistoryMarginSec = 2.0;

int64_t SecondsToNanoseconds(double seconds) {
  return static_cast<int64_t>(seconds * 1e9);
}


}  // namespace

std::string ControlStateToString(ControlState state) {
  using robo_orchard_teleop_msg_ros2::msg::ControlMode;
  switch (state) {
    case ControlState::kAuto:
      return ControlMode::AUTO;
    case ControlState::kTakeover:
      return ControlMode::TAKEOVER;
    case ControlState::kStop:
      return ControlMode::STOP;
    case ControlState::kResetting:
      return ControlMode::RESETTING;
  }
  return ControlMode::STOP;
}

bool IsTwistMessageType(const std::string& msg_type) {
  return msg_type == "geometry_msgs/msg/Twist";
}

bool IsLiveOnlyMessageType(const std::string& msg_type) {
  return msg_type == "geometry_msgs/msg/Twist" ||
         msg_type == "geometry_msgs/msg/PoseStamped" ||
         msg_type == "nav_msgs/msg/Path";
}

ControlManagerNode::ControlManagerNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("control_manager_node", options) {
  rcl_interfaces::msg::ParameterDescriptor desc;
  desc.description = "Path to a Control Manager YAML or JSON config.";
  const std::string config_file =
      this->declare_parameter<std::string>("config_file", "", desc);
  if (config_file.empty()) {
    throw std::invalid_argument("The config_file parameter must not be empty.");
  }

  config_ = LoadControlManagerConfig(config_file);

  {
    const geometry_msgs::msg::Twist zero_twist;
    rclcpp::Serialization<geometry_msgs::msg::Twist> serializer;
    serializer.serialize_message(&zero_twist, &zero_twist_msg_);
  }

  command_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  transition_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  downstream_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  status_publisher_ =
      this->create_publisher<robo_orchard_teleop_msg_ros2::msg::ControlMode>(
          kStatusTopic, 10);
  event_publisher_ =
      this->create_publisher<robo_orchard_teleop_msg_ros2::msg::TakeOverEvent>(
          kEventsTopic, 10);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = command_group_;

  channels_.reserve(config_.channels.size());
  for (const auto& ch_cfg : config_.channels) {
    auto runtime = std::make_unique<CommandChannelRuntime>();
    runtime->config = ch_cfg;
    runtime->is_twist = IsTwistMessageType(ch_cfg.msg_type);
    runtime->is_live_only = IsLiveOnlyMessageType(ch_cfg.msg_type);
    runtime->publisher =
        this->create_generic_publisher(ch_cfg.output_topic, ch_cfg.msg_type, rclcpp::QoS(1));


    CommandChannelRuntime* raw_ptr = runtime.get();
    if (ch_cfg.autonomous_topic.has_value()) {
      command_subscriptions_.push_back(this->create_generic_subscription(
          *ch_cfg.autonomous_topic,
          ch_cfg.msg_type,
          rclcpp::QoS(1),
          [this, raw_ptr](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            this->HandleAutonomous(raw_ptr, std::move(msg));
          },
          sub_opts));
    }
    if (ch_cfg.override_topic.has_value()) {
      command_subscriptions_.push_back(this->create_generic_subscription(
          *ch_cfg.override_topic,
          ch_cfg.msg_type,
          rclcpp::QoS(1),
          [this, raw_ptr](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            this->HandleOverride(raw_ptr, std::move(msg));
          },
          sub_opts));
    }
    channels_.push_back(std::move(runtime));
  }

  const auto status_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / config_.status_publish_rate_hz));
  status_timer_ = this->create_wall_timer(
      status_period, [this]() { this->PublishStatus(); }, command_group_);

  enable_clients_ = CreateClients(config_.enable_services);
  reset_clients_ = CreateClients(config_.reset_services);
  inference_disable_clients_ = CreateClients(config_.inference_disable_services);

  transition_services_.push_back(this->create_service<Trigger>(
      kAutoService,
      [this](
          const std::shared_ptr<Trigger::Request> req,
          std::shared_ptr<Trigger::Response> res) { this->HandleAuto(req, res); },
      rmw_qos_profile_services_default,
      transition_group_));
  transition_services_.push_back(this->create_service<Trigger>(
      kTakeoverService,
      [this](
          const std::shared_ptr<Trigger::Request> req,
          std::shared_ptr<Trigger::Response> res) { this->HandleTakeover(req, res); },
      rmw_qos_profile_services_default,
      transition_group_));
  transition_services_.push_back(this->create_service<Trigger>(
      kStopService,
      [this](
          const std::shared_ptr<Trigger::Request> req,
          std::shared_ptr<Trigger::Response> res) { this->HandleStop(req, res); },
      rmw_qos_profile_services_default,
      transition_group_));
  transition_services_.push_back(this->create_service<Trigger>(
      kResetService,
      [this](
          const std::shared_ptr<Trigger::Request> req,
          std::shared_ptr<Trigger::Response> res) { this->HandleReset(req, res); },
      rmw_qos_profile_services_default,
      transition_group_));

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    NeutralizeTwistLocked();
    PublishStatusLocked();
  }
  RCLCPP_INFO(
      this->get_logger(),
      "Loaded %zu control command channels.",
      config_.channels.size());
}

ControlState ControlManagerNode::state() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_;
}

std::vector<ControlManagerNode::NamedClient> ControlManagerNode::CreateClients(
    const std::vector<std::string>& names) {
  std::vector<NamedClient> clients;
  clients.reserve(names.size());
  for (const auto& name : names) {
    clients.emplace_back(
        name,
        this->create_client<Trigger>(
            name, rmw_qos_profile_services_default, downstream_group_));
  }
  return clients;
}

void ControlManagerNode::HandleAutonomous(
    CommandChannelRuntime* channel,
    std::shared_ptr<rclcpp::SerializedMessage> message) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (state_ != ControlState::kAuto) {
    return;
  }
  if (config_.replay_time_s > 0.0 && !channel->is_live_only) {
    const int64_t now_ns = this->get_clock()->now().nanoseconds();
    channel->history.emplace_back(now_ns, message);
    PruneHistoryLocked(channel, now_ns);
  }
  channel->publisher->publish(*message);
}

void ControlManagerNode::HandleOverride(
    CommandChannelRuntime* channel,
    std::shared_ptr<rclcpp::SerializedMessage> message) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (state_ == ControlState::kTakeover) {
    channel->publisher->publish(*message);
  }
}

void ControlManagerNode::PruneHistoryLocked(
    CommandChannelRuntime* channel, int64_t now_ns) {
  const int64_t retention_ns =
      SecondsToNanoseconds(config_.replay_time_s + kHistoryMarginSec);
  const int64_t cutoff_ns = now_ns - retention_ns;
  while (!channel->history.empty() && channel->history.front().first < cutoff_ns) {
    channel->history.pop_front();
  }
}

void ControlManagerNode::ClearHistoriesLocked() {
  for (auto& channel : channels_) {
    channel->history.clear();
  }
}

void ControlManagerNode::NeutralizeTwistLocked() {
  for (auto& channel : channels_) {
    if (!channel->is_twist || !channel->publisher) {
      continue;
    }
    try {
      channel->publisher->publish(zero_twist_msg_);
    } catch (const std::exception& exc) {
      RCLCPP_ERROR(
          this->get_logger(),
          "Cannot neutralize '%s': %s",
          channel->config.name.c_str(),
          exc.what());
    }
  }
}

bool ControlManagerNode::ReplayLocked() {
  if (config_.replay_time_s <= 0.0) {
    return false;
  }
  const int64_t target_ns =
      this->get_clock()->now().nanoseconds() - SecondsToNanoseconds(config_.replay_time_s);

  std::vector<std::pair<CommandChannelRuntime*, std::shared_ptr<rclcpp::SerializedMessage>>>
      replay_messages;
  for (auto& channel : channels_) {
    if (!channel->config.autonomous_topic.has_value() || channel->is_live_only) {
      continue;
    }
    std::shared_ptr<rclcpp::SerializedMessage> selected;
    for (auto it = channel->history.rbegin(); it != channel->history.rend(); ++it) {
      if (it->first <= target_ns) {
        selected = it->second;
        break;
      }
    }
    if (!selected) {
      return false;
    }
    replay_messages.emplace_back(channel.get(), std::move(selected));
  }

  if (replay_messages.empty()) {
    return false;
  }
  for (const auto& [channel, msg] : replay_messages) {
    channel->publisher->publish(*msg);
  }
  PublishEventLocked(
      robo_orchard_teleop_msg_ros2::msg::TakeOverEvent::REPLAY_COMMAND_SENT,
      "Replayed one autonomous command for every eligible channel.");
  return true;
}

bool ControlManagerNode::ChangeState(ControlState target, bool emit_event) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (target == state_) {
    if (target == ControlState::kStop) {
      NeutralizeTwistLocked();
    }
    return false;
  }

  const ControlState previous = state_;
  NeutralizeTwistLocked();
  bool replayed = false;
  if (target == ControlState::kTakeover && previous == ControlState::kAuto) {
    replayed = ReplayLocked();
  }

  if (target == ControlState::kAuto || target == ControlState::kStop ||
      target == ControlState::kResetting) {
    ClearHistoriesLocked();
  }

  state_ = target;
  PublishStatusLocked();

  if (!emit_event) {
    return replayed;
  }
  if (target == ControlState::kStop && previous == ControlState::kResetting) {
    return replayed;
  }

  using robo_orchard_teleop_msg_ros2::msg::TakeOverEvent;
  if (target == ControlState::kAuto) {
    PublishEventLocked(
        TakeOverEvent::RELEASE_TRIGGERED, "Autonomous control requested.");
  } else if (target == ControlState::kTakeover) {
    PublishEventLocked(
        TakeOverEvent::TAKEOVER_TRIGGERED, "Takeover requested.");
  } else if (target == ControlState::kStop) {
    PublishEventLocked(TakeOverEvent::STOP_TRIGGERED, "Stop requested.");
  }
  return replayed;
}

bool ControlManagerNode::TryAcquireTransition(Trigger::Response& response) {
  if (transition_mutex_.try_lock()) {
    return true;
  }
  response.success = false;
  response.message = "Another control transition is already in progress.";
  return false;
}

void ControlManagerNode::HandleAuto(
    const std::shared_ptr<Trigger::Request>& /*request*/,
    std::shared_ptr<Trigger::Response> response) {
  if (!TryAcquireTransition(*response)) {
    return;
  }
  std::unique_lock<std::mutex> guard(transition_mutex_, std::adopt_lock);

  const ControlState current = state();
  if (current == ControlState::kAuto) {
    response->success = true;
    response->message = "Already in AUTO.";
    return;
  }
  if (current != ControlState::kStop && current != ControlState::kTakeover) {
    response->success = false;
    response->message = "Cannot enter AUTO from " + ControlStateToString(current) + ".";
    return;
  }

  if (current != ControlState::kStop) {
    ChangeState(ControlState::kStop, /*emit_event=*/false);
  }
  const auto failures = CallClientsSequentially(enable_clients_, /*stop_on_failure=*/true);
  if (!failures.empty()) {
    response->success = false;
    response->message = FormatFailures("Failed to prepare AUTO", failures);
    RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
    return;
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    ClearHistoriesLocked();
  }
  ChangeState(ControlState::kAuto);
  response->success = true;
  response->message = "Entered AUTO.";
}

void ControlManagerNode::HandleTakeover(
    const std::shared_ptr<Trigger::Request>& /*request*/,
    std::shared_ptr<Trigger::Response> response) {
  if (!TryAcquireTransition(*response)) {
    return;
  }
  std::unique_lock<std::mutex> guard(transition_mutex_, std::adopt_lock);

  const ControlState current = state();
  if (current == ControlState::kTakeover) {
    response->success = true;
    response->message = "Already in TAKEOVER.";
    return;
  }
  if (current != ControlState::kAuto && current != ControlState::kStop) {
    response->success = false;
    response->message =
        "Cannot enter TAKEOVER from " + ControlStateToString(current) + ".";
    return;
  }

  const bool replayed = ChangeState(ControlState::kTakeover);
  response->success = true;
  response->message =
      replayed ? "Entered TAKEOVER with replay." : "Entered TAKEOVER.";
}

void ControlManagerNode::HandleStop(
    const std::shared_ptr<Trigger::Request>& /*request*/,
    std::shared_ptr<Trigger::Response> response) {
  if (!TryAcquireTransition(*response)) {
    return;
  }
  std::unique_lock<std::mutex> guard(transition_mutex_, std::adopt_lock);

  const ControlState current = state();
  if (current == ControlState::kStop) {
    ChangeState(ControlState::kStop);
    response->success = true;
    response->message = "Already in STOP.";
    return;
  }
  if (current != ControlState::kAuto && current != ControlState::kTakeover) {
    response->success = false;
    response->message = "Cannot enter STOP from " + ControlStateToString(current) + ".";
    return;
  }

  ChangeState(ControlState::kStop);
  response->success = true;
  response->message = "Entered STOP.";
}

void ControlManagerNode::HandleReset(
    const std::shared_ptr<Trigger::Request>& /*request*/,
    std::shared_ptr<Trigger::Response> response) {
  if (!TryAcquireTransition(*response)) {
    return;
  }
  std::unique_lock<std::mutex> guard(transition_mutex_, std::adopt_lock);

  const ControlState current = state();
  if (current != ControlState::kAuto && current != ControlState::kTakeover &&
      current != ControlState::kStop) {
    response->success = false;
    response->message = "Cannot reset from " + ControlStateToString(current) + ".";
    return;
  }

  ChangeState(ControlState::kResetting);
  auto restore_stop = [this]() { this->ChangeState(ControlState::kStop); };
  struct ScopeExit {
    std::function<void()> fn;
    ~ScopeExit() { fn(); }
  } on_exit{restore_stop};

  try {
    const auto disable_failures = DisableInferenceForReset();
    if (!disable_failures.empty()) {
      response->success = false;
      response->message = FormatFailures(
          "Failed to disable inference; hardware reset skipped", disable_failures);
      RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
      return;
    }

    const auto reset_failures = CallClientsConcurrently(reset_clients_);
    if (!reset_failures.empty()) {
      response->success = false;
      response->message = FormatFailures("Hardware reset failed", reset_failures);
      RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
      return;
    }

    response->success = true;
    response->message = "Reset completed; control remains stopped.";
  } catch (const std::exception& exc) {
    RCLCPP_ERROR(this->get_logger(), "Unexpected reset failure: %s", exc.what());
    response->success = false;
    response->message = std::string("Unexpected reset failure: ") + exc.what();
  }
}

std::vector<ControlManagerNode::ServiceResult>
ControlManagerNode::DisableInferenceForReset() {
  if (!config_.inference_node_candidates.empty()) {
    const std::set<std::string> candidates(
        config_.inference_node_candidates.begin(),
        config_.inference_node_candidates.end());
    bool found_candidate = false;
    for (const auto& raw_name : this->get_node_names()) {
      std::string normalized = raw_name;
      if (!normalized.empty() && normalized.front() != '/') {
        normalized.insert(normalized.begin(), '/');
      }
      const std::string stripped =
          (!raw_name.empty() && raw_name.front() == '/') ? raw_name.substr(1) : raw_name;
      if (candidates.count(raw_name) > 0 ||
          candidates.count(normalized) > 0 ||
          candidates.count(stripped) > 0) {
        found_candidate = true;
        break;
      }
    }
    bool service_ready = false;
    for (const auto& [_, client] : inference_disable_clients_) {
      if (client->service_is_ready()) {
        service_ready = true;
        break;
      }
    }
    if (!found_candidate && !service_ready) {
      RCLCPP_INFO(
          this->get_logger(),
          "No configured inference node or disable service currently discovered; "
          "skipping inference disable for this reset.");
      return {};
    }
  }
  return CallClientsSequentially(inference_disable_clients_, /*stop_on_failure=*/false);
}

std::vector<ControlManagerNode::ServiceResult>
ControlManagerNode::CallClientsSequentially(
    const std::vector<NamedClient>& clients, bool stop_on_failure) {
  std::vector<ServiceResult> failures;
  for (const auto& [name, client] : clients) {
    ServiceResult result = CallTrigger(name, client);
    if (!result.success) {
      failures.push_back(std::move(result));
      if (stop_on_failure) {
        break;
      }
    }
  }
  return failures;
}

std::vector<ControlManagerNode::ServiceResult>
ControlManagerNode::CallClientsConcurrently(
    const std::vector<NamedClient>& clients) {
  std::vector<std::future<ServiceResult>> futures;
  futures.reserve(clients.size());
  for (const auto& [name, client] : clients) {
    futures.push_back(std::async(
        std::launch::async,
        [this, name, client]() { return this->CallTrigger(name, client); }));
  }
  std::vector<ServiceResult> failures;
  for (auto& fut : futures) {
    ServiceResult result = fut.get();
    if (!result.success) {
      failures.push_back(std::move(result));
    }
  }
  return failures;
}

ControlManagerNode::ServiceResult ControlManagerNode::CallTrigger(
    const std::string& service_name,
    const rclcpp::Client<Trigger>::SharedPtr& client) {
  const auto wait_timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(config_.service_wait_timeout_s));
  try {
    if (!client->wait_for_service(wait_timeout)) {
      return {
          service_name,
          false,
          "service was unavailable before the discovery timeout",
      };
    }

    auto request = std::make_shared<Trigger::Request>();
    auto future_and_id = client->async_send_request(request);
    const auto response_timeout =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(config_.service_response_timeout_s));
    if (future_and_id.wait_for(response_timeout) != std::future_status::ready) {
      client->remove_pending_request(future_and_id);
      return {service_name, false, "response timed out"};
    }

    const auto downstream = future_and_id.get();
    if (!downstream) {
      return {service_name, false, "returned no response"};
    }
    return {
        service_name,
        downstream->success,
        downstream->message.empty() ? "downstream service failed"
                                    : downstream->message,
    };
  } catch (const std::exception& exc) {
    return {service_name, false, exc.what()};
  }
}

std::string ControlManagerNode::FormatFailures(
    const std::string& prefix, const std::vector<ServiceResult>& failures) {
  std::ostringstream oss;
  oss << prefix << ": ";
  for (std::size_t i = 0; i < failures.size(); ++i) {
    if (i > 0) {
      oss << "; ";
    }
    oss << failures[i].service_name << ": " << failures[i].detail;
  }
  return oss.str();
}

void ControlManagerNode::PublishStatus() {
  std::lock_guard<std::mutex> lock(state_mutex_);
  PublishStatusLocked();
}

void ControlManagerNode::PublishStatusLocked() {
  robo_orchard_teleop_msg_ros2::msg::ControlMode msg;
  msg.header.stamp = this->get_clock()->now();
  msg.data = ControlStateToString(state_);
  status_publisher_->publish(msg);
}

void ControlManagerNode::PublishEventLocked(
    const std::string& event_type, const std::string& details) {
  robo_orchard_teleop_msg_ros2::msg::TakeOverEvent msg;
  msg.header.stamp = this->get_clock()->now();
  msg.event_type = event_type;
  msg.details = details;
  event_publisher_->publish(msg);
}

}  // namespace robo_orchard_control_manager_ros2

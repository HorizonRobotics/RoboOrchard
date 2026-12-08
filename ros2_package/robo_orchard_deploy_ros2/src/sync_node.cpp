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

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <robo_orchard_deploy_msg_ros2/msg/inference_event.hpp>
#include <robo_orchard_deploy_msg_ros2/msg/inference_status.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "robo_orchard_deploy_ros2/action_exec.hpp"
#include "robo_orchard_deploy_ros2/config.hpp"
#include "robo_orchard_deploy_ros2/model_request.hpp"
#include "robo_orchard_deploy_ros2/obs_manager.hpp"

namespace robo_orchard_deploy_ros2 {
namespace {

enum class SyncNodeState {
  kInit,
  kIdle,
  kExecuting,
  kPaused,
};

class SyncDeployNode : public rclcpp::Node {
 public:
  explicit SyncDeployNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("sync_deploy_node", options) {
    const std::string config_file =
        this->declare_parameter<std::string>("config_file", "");
    this->declare_parameter<std::string>("instruction", "Do something.");
    if (config_file.empty()) {
      throw std::invalid_argument("The config_file parameter must not be empty.");
    }
    config_ = LoadDeployConfigFromJsonFile(config_file);

    sub_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    infer_group_ =
        this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    action_group_ =
        this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_group_ =
        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    obs_manager_ =
        std::make_unique<ObservationManager>(this, config_, sub_group_);
    inferencer_ = std::make_unique<ModelInferencer>(config_);
    action_executor_ = std::make_unique<ActionExecutor>(this, config_);

    status_pub_ =
        this->create_publisher<robo_orchard_deploy_msg_ros2::msg::InferenceStatus>(
            "status", 10);
    event_pub_ =
        this->create_publisher<robo_orchard_deploy_msg_ros2::msg::InferenceEvent>(
            "events", 10);

    const auto infer_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / config_.infer_frequency));
    infer_timer_ = this->create_wall_timer(
        infer_period, [this]() { this->OnInferTimer(); }, infer_group_);

    const auto action_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / config_.control_config.control_frequency));
    action_timer_ = this->create_wall_timer(
        action_period, [this]() { this->OnActionTimer(); }, action_group_);

    status_timer_ = this->create_wall_timer(
        std::chrono::seconds(1), [this]() { this->PublishStatus(); }, service_group_);

    enable_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "enable",
        [this](
            const std_srvs::srv::Trigger::Request::SharedPtr,
            std_srvs::srv::Trigger::Response::SharedPtr res) {
          this->HandleEnable(res);
        },
        rmw_qos_profile_services_default,
        service_group_);
    disable_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "disable",
        [this](
            const std_srvs::srv::Trigger::Request::SharedPtr,
            std_srvs::srv::Trigger::Response::SharedPtr res) {
          this->HandleDisable(res);
        },
        rmw_qos_profile_services_default,
        service_group_);

    RCLCPP_INFO(
        this->get_logger(),
        "Initialized SyncDeployNode with model server %s",
        config_.server_url.c_str());
    PublishStatus();
  }

 private:
  void InvalidateActionsLocked() {
    ++inference_generation_;
    current_actions_.reset();
    action_obs_stamp_.reset();
    current_action_index_ = 0;
    action_executor_->ResetLimiter();
  }

  void OnInferTimer() {
    uint64_t request_gen = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_ != SyncNodeState::kIdle) {
        return;
      }
      request_gen = inference_generation_;
    }

    auto obs = obs_manager_->GetObservations();
    if (!obs.has_value()) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000, "No observations received yet.");
      return;
    }

    const std::string instruction =
        this->get_parameter("instruction").as_string();
    auto resp = inferencer_->RequestInference(*obs, instruction);
    if (!resp.has_value()) {
      RCLCPP_WARN(
          this->get_logger(),
          "No actions received from model server: %s",
          inferencer_->last_error().c_str());
      return;
    }
    if (action_executor_->ValidatedStepCount(resp->actions) == 0) {
      return;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    if (request_gen != inference_generation_ || state_ != SyncNodeState::kIdle) {
      return;
    }
    current_actions_ = std::move(resp->actions);
    action_obs_stamp_ = obs->reference_stamp;
    current_action_index_ = 0;
    state_ = SyncNodeState::kExecuting;
  }

  void OnActionTimer() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_ != SyncNodeState::kExecuting || !current_actions_.has_value()) {
      return;
    }
    const int step_count = action_executor_->ActionStepCount(*current_actions_);
    if (current_action_index_ >= step_count) {
      RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000, "[IDLE]: Wait for new actions.");
      current_actions_.reset();
      action_obs_stamp_.reset();
      state_ = SyncNodeState::kIdle;
      return;
    }
    try {
      action_executor_->SendAction(
          *current_actions_, current_action_index_, action_obs_stamp_);
      ++current_action_index_;
    } catch (const std::exception& exc) {
      RCLCPP_ERROR(
          this->get_logger(), "[EXECUTING]: Error when sending action: %s", exc.what());
      InvalidateActionsLocked();
      state_ = SyncNodeState::kIdle;
    }
  }

  void PublishStatus() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    PublishStatusLocked();
  }

  void PublishStatusLocked() {
    robo_orchard_deploy_msg_ros2::msg::InferenceStatus msg;
    msg.header.stamp = this->get_clock()->now();
    msg.data = (state_ == SyncNodeState::kIdle || state_ == SyncNodeState::kExecuting)
                   ? robo_orchard_deploy_msg_ros2::msg::InferenceStatus::ENABLED
                   : robo_orchard_deploy_msg_ros2::msg::InferenceStatus::DISABLED;
    status_pub_->publish(msg);
  }

  void PublishLifecycleChangeLocked(bool enabled) {
    PublishStatusLocked();
    robo_orchard_deploy_msg_ros2::msg::InferenceEvent evt;
    evt.header.stamp = this->get_clock()->now();
    evt.event_type =
        enabled ? robo_orchard_deploy_msg_ros2::msg::InferenceEvent::ENABLE_TRIGGERED
                : robo_orchard_deploy_msg_ros2::msg::InferenceEvent::DISABLE_TRIGGERED;
    evt.details = enabled ? "Inference enabled." : "Inference disabled.";
    event_pub_->publish(evt);
  }

  void HandleEnable(const std_srvs::srv::Trigger::Response::SharedPtr& res) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const bool was_enabled =
        (state_ == SyncNodeState::kIdle || state_ == SyncNodeState::kExecuting);
    if (state_ != SyncNodeState::kExecuting) {
      InvalidateActionsLocked();
      state_ = SyncNodeState::kIdle;
      res->success = true;
      res->message = "Node executing.";
      RCLCPP_INFO(this->get_logger(), "Node executing.");
    } else {
      res->success = true;
      res->message = "Node is already executing.";
      RCLCPP_WARN(this->get_logger(), "Node is already executing.");
    }
    if (!was_enabled) {
      PublishLifecycleChangeLocked(true);
    }
  }

  void HandleDisable(const std_srvs::srv::Trigger::Response::SharedPtr& res) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const bool was_enabled =
        (state_ == SyncNodeState::kIdle || state_ == SyncNodeState::kExecuting);
    InvalidateActionsLocked();
    if (state_ == SyncNodeState::kPaused) {
      res->success = true;
      res->message = "Node is already paused.";
      RCLCPP_WARN(this->get_logger(), "Node is already paused.");
    } else {
      state_ = SyncNodeState::kPaused;
      res->success = true;
      res->message = "Node paused.";
      RCLCPP_INFO(this->get_logger(), "Node paused.");
    }
    if (was_enabled) {
      PublishLifecycleChangeLocked(false);
    }
  }

  DeployConfig config_;
  rclcpp::CallbackGroup::SharedPtr sub_group_;
  rclcpp::CallbackGroup::SharedPtr infer_group_;
  rclcpp::CallbackGroup::SharedPtr action_group_;
  rclcpp::CallbackGroup::SharedPtr service_group_;

  std::unique_ptr<ObservationManager> obs_manager_;
  std::unique_ptr<ModelInferencer> inferencer_;
  std::unique_ptr<ActionExecutor> action_executor_;

  rclcpp::Publisher<robo_orchard_deploy_msg_ros2::msg::InferenceStatus>::SharedPtr
      status_pub_;
  rclcpp::Publisher<robo_orchard_deploy_msg_ros2::msg::InferenceEvent>::SharedPtr
      event_pub_;
  rclcpp::TimerBase::SharedPtr infer_timer_;
  rclcpp::TimerBase::SharedPtr action_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr enable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disable_srv_;

  std::mutex state_mutex_;
  SyncNodeState state_ = SyncNodeState::kInit;
  uint64_t inference_generation_ = 0;
  std::optional<ActionChunk> current_actions_;
  std::optional<std::pair<int32_t, uint32_t>> action_obs_stamp_;
  int current_action_index_ = 0;
};

}  // namespace
}  // namespace robo_orchard_deploy_ros2

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robo_orchard_deploy_ros2::SyncDeployNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}

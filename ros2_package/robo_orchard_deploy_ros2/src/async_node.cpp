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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <robo_orchard_deploy_msg_ros2/msg/inference_event.hpp>
#include <robo_orchard_deploy_msg_ros2/msg/inference_status.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "robo_orchard_deploy_ros2/action_exec.hpp"
#include "robo_orchard_deploy_ros2/config.hpp"
#include "robo_orchard_deploy_ros2/model_request.hpp"
#include "robo_orchard_deploy_ros2/obs_manager.hpp"
#include "robo_orchard_deploy_ros2/trajectory_stitcher.hpp"

namespace robo_orchard_deploy_ros2 {
namespace {

enum class AsyncNodeState {
  kExecuting,
  kPaused,
};

struct PendingActions {
  int switch_idx = 0;
  ActionChunk actions;
  int start_idx = 0;
  std::pair<int32_t, uint32_t> obs_stamp{0, 0};
};

class AsyncDeployNode : public rclcpp::Node {
 public:
  explicit AsyncDeployNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("async_deploy_node", options) {
    const std::string config_file =
        this->declare_parameter<std::string>("config_file", "");
    this->declare_parameter<std::string>("instruction", "Do something.");
    if (config_file.empty()) {
      throw std::invalid_argument("The config_file parameter must not be empty.");
    }
    config_ = LoadDeployConfigFromJsonFile(config_file);
    max_delay_horizon_ = config_.max_delay_horizon.has_value()
                             ? *config_.max_delay_horizon
                             : static_cast<int>(config_.control_config.control_frequency / 2.0);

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

    std::vector<std::string> joint_keys;
    for (const auto& ch : config_.control_config.channels) {
      if (ch.kind == ActionChannelKind::kJointCommand) {
        joint_keys.push_back(ch.server_output_key);
      }
    }
    stitcher_ = std::make_unique<TrajectoryStitcher>(
        joint_keys.empty() ? std::nullopt : config_.trajectory_stitch,
        config_.control_config.control_frequency,
        std::move(joint_keys),
        this->get_logger());
    if (stitcher_->enabled()) {
      RCLCPP_INFO(this->get_logger(), "Chunk stitching enabled.");
    }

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
        "Initialized AsyncDeployNode with model server %s",
        config_.server_url.c_str());
    PublishStatus();
  }

 private:
  void InvalidateActionsLocked() {
    ++inference_generation_;
    current_actions_.reset();
    ++current_chunk_id_;
    action_obs_stamp_.reset();
    current_action_idx_ = 0;
    chunk_start_idx_ = 0;
    pending_actions_.reset();
    stitch_lead_steps_ = 1;
    action_executor_->ResetLimiter();
    if (stitcher_) {
      stitcher_->Reset();
    }
  }

  void SwitchActionsLocked(
      ActionChunk actions,
      int start_idx,
      const std::pair<int32_t, uint32_t>& obs_stamp) {
    const int step_count = action_executor_->ActionStepCount(actions);
    if (start_idx < 0 || start_idx >= step_count) {
      pending_actions_.reset();
      if (stitcher_) {
        stitcher_->DiscardPending();
      }
      return;
    }
    current_actions_ = std::move(actions);
    ++current_chunk_id_;
    action_obs_stamp_ = obs_stamp;
    current_action_idx_ = start_idx;
    chunk_start_idx_ = start_idx;
    pending_actions_.reset();
    if (stitcher_ && stitcher_->enabled()) {
      stitcher_->Commit();
    }
  }

  void OnInferTimer() {
    uint64_t request_gen = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_ != AsyncNodeState::kExecuting || pending_actions_.has_value()) {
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

    std::unordered_map<std::string, EncodedBinaryPart> remaining_parts;
    std::optional<int> remaining_start_idx;
    uint64_t requested_chunk_id = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (request_gen != inference_generation_ || state_ != AsyncNodeState::kExecuting) {
        return;
      }
      requested_chunk_id = current_chunk_id_;
      if (current_actions_.has_value()) {
        remaining_parts = action_executor_->RemainingActions(
            *current_actions_, current_action_idx_ - 1);
        if (!remaining_parts.empty()) {
          remaining_start_idx = current_action_idx_;
        }
      }
    }

    const std::string instruction =
        this->get_parameter("instruction").as_string();
    auto resp = inferencer_->RequestInference(*obs, instruction, remaining_parts);
    if (!resp.has_value()) {
      RCLCPP_WARN(
          this->get_logger(),
          "No actions received from model server: %s",
          inferencer_->last_error().c_str());
      return;
    }
    const int new_step_count = action_executor_->ValidatedStepCount(resp->actions);
    if (new_step_count == 0) {
      return;
    }

    int install_idx = 0;
    int prev_ran = 0;
    int switch_idx = 0;
    std::optional<ActionChunk> held_actions;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (request_gen != inference_generation_ ||
          state_ != AsyncNodeState::kExecuting ||
          current_chunk_id_ != requested_chunk_id) {
        return;
      }
      if (!current_actions_.has_value()) {
        install_idx = 0;
        prev_ran = 0;
      } else {
        prev_ran = current_action_idx_ - chunk_start_idx_;
        if (!remaining_start_idx.has_value()) {
          install_idx = 0;
        } else {
          install_idx = std::max(0, current_action_idx_ - *remaining_start_idx);
          if (install_idx > max_delay_horizon_) {
            RCLCPP_WARN(
                this->get_logger(),
                "Excessive latency detected, exceeding the limit: %d > %d.",
                install_idx,
                max_delay_horizon_);
            return;
          }
          if (install_idx >= new_step_count) {
            RCLCPP_WARN(
                this->get_logger(),
                "Dropping expired chunk: elapsed %d steps >= horizon %d.",
                install_idx,
                new_step_count);
            return;
          }
        }
      }

      switch_idx = current_action_idx_;
      if (stitcher_->enabled() && current_actions_.has_value()) {
        const int current_step_count =
            action_executor_->ActionStepCount(*current_actions_);
        if (current_step_count > 0 && switch_idx >= current_step_count) {
          held_actions = *current_actions_;
        }
        const int lead_steps = std::max(
            0,
            std::min({
                stitch_lead_steps_,
                max_delay_horizon_ - install_idx,
                current_step_count - switch_idx - 1,
                new_step_count - install_idx - 1,
            }));
        switch_idx += lead_steps;
        install_idx += lead_steps;
        prev_ran += lead_steps;
      }
    }

    if (stitcher_->enabled()) {
      const auto solve_started = std::chrono::steady_clock::now();
      resp->actions = stitcher_->Stitch(
          std::move(resp->actions),
          install_idx,
          prev_ran,
          held_actions.has_value() ? &(*held_actions) : nullptr);
      const double solve_sec =
          std::chrono::duration<double>(
              std::chrono::steady_clock::now() - solve_started)
              .count();

      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_ != AsyncNodeState::kExecuting ||
          request_gen != inference_generation_ ||
          current_chunk_id_ != requested_chunk_id) {
        stitcher_->DiscardPending();
        return;
      }
      stitch_lead_steps_ = static_cast<int>(std::ceil(
                               solve_sec * config_.control_config.control_frequency)) +
                           1;
      if (current_action_idx_ > switch_idx) {
        RCLCPP_WARN(
            this->get_logger(),
            "Missed the planned handover step; keeping the current actions.");
        stitcher_->DiscardPending();
        return;
      }
      if (current_action_idx_ == switch_idx) {
        SwitchActionsLocked(
            std::move(resp->actions), install_idx, obs->reference_stamp);
      } else {
        pending_actions_ = PendingActions{
            switch_idx,
            std::move(resp->actions),
            install_idx,
            obs->reference_stamp,
        };
      }
      return;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    if (request_gen != inference_generation_ ||
        state_ != AsyncNodeState::kExecuting ||
        current_chunk_id_ != requested_chunk_id) {
      return;
    }
    if (remaining_start_idx.has_value()) {
      install_idx =
          std::max(install_idx, current_action_idx_ - *remaining_start_idx);
      if (install_idx > max_delay_horizon_) {
        RCLCPP_WARN(
            this->get_logger(),
            "Excessive latency before the handover, exceeding the limit: %d > %d.",
            install_idx,
            max_delay_horizon_);
        return;
      }
      if (install_idx >= new_step_count) {
        RCLCPP_WARN(
            this->get_logger(),
            "Dropping expired chunk: elapsed %d steps >= horizon %d.",
            install_idx,
            new_step_count);
        return;
      }
    }
    SwitchActionsLocked(
        std::move(resp->actions), install_idx, obs->reference_stamp);
  }

  void OnActionTimer() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_ != AsyncNodeState::kExecuting) {
      return;
    }
    if (pending_actions_.has_value() &&
        current_action_idx_ == pending_actions_->switch_idx) {
      auto pending = std::move(*pending_actions_);
      pending_actions_.reset();
      SwitchActionsLocked(
          std::move(pending.actions), pending.start_idx, pending.obs_stamp);
    }
    if (!current_actions_.has_value()) {
      RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000, "Wait for new actions.");
      return;
    }
    const int step_count = action_executor_->ActionStepCount(*current_actions_);
    if (current_action_idx_ >= step_count) {
      RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000, "Wait for new actions.");
      return;
    }
    try {
      action_executor_->SendAction(
          *current_actions_, current_action_idx_, action_obs_stamp_);
      ++current_action_idx_;
    } catch (const std::exception& exc) {
      RCLCPP_ERROR(
          this->get_logger(), "[EXECUTING]: Error when sending action: %s", exc.what());
      InvalidateActionsLocked();
    }
  }

  void PublishStatus() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    PublishStatusLocked();
  }

  void PublishStatusLocked() {
    robo_orchard_deploy_msg_ros2::msg::InferenceStatus msg;
    msg.header.stamp = this->get_clock()->now();
    msg.data = (state_ == AsyncNodeState::kExecuting)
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
    const bool was_enabled = (state_ == AsyncNodeState::kExecuting);
    if (!was_enabled) {
      InvalidateActionsLocked();
      state_ = AsyncNodeState::kExecuting;
      res->success = true;
      res->message = "Node executing.";
      RCLCPP_INFO(this->get_logger(), "Node executing.");
      PublishLifecycleChangeLocked(true);
    } else {
      res->success = true;
      res->message = "Node is already executing.";
      RCLCPP_WARN(this->get_logger(), "Node is already executing.");
    }
  }

  void HandleDisable(const std_srvs::srv::Trigger::Response::SharedPtr& res) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const bool was_enabled = (state_ == AsyncNodeState::kExecuting);
    InvalidateActionsLocked();
    state_ = AsyncNodeState::kPaused;
    res->success = true;
    if (was_enabled) {
      res->message = "Node paused.";
      RCLCPP_INFO(this->get_logger(), "Node paused.");
    } else {
      res->message = "Node is already paused.";
      RCLCPP_WARN(this->get_logger(), "Node is already paused.");
    }
    if (was_enabled) {
      PublishLifecycleChangeLocked(false);
    }
  }

  DeployConfig config_;
  int max_delay_horizon_ = 100;

  rclcpp::CallbackGroup::SharedPtr sub_group_;
  rclcpp::CallbackGroup::SharedPtr infer_group_;
  rclcpp::CallbackGroup::SharedPtr action_group_;
  rclcpp::CallbackGroup::SharedPtr service_group_;

  std::unique_ptr<ObservationManager> obs_manager_;
  std::unique_ptr<ModelInferencer> inferencer_;
  std::unique_ptr<ActionExecutor> action_executor_;
  std::unique_ptr<TrajectoryStitcher> stitcher_;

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
  AsyncNodeState state_ = AsyncNodeState::kPaused;
  uint64_t inference_generation_ = 0;
  uint64_t current_chunk_id_ = 0;
  std::optional<ActionChunk> current_actions_;
  std::optional<std::pair<int32_t, uint32_t>> action_obs_stamp_;
  int current_action_idx_ = 0;
  int chunk_start_idx_ = 0;
  std::optional<PendingActions> pending_actions_;
  int stitch_lead_steps_ = 1;
};

}  // namespace
}  // namespace robo_orchard_deploy_ros2

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robo_orchard_deploy_ros2::AsyncDeployNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}

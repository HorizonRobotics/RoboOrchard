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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "robo_orchard_control_manager_ros2/config.hpp"
#include "robo_orchard_control_manager_ros2/control_manager_node.hpp"

namespace robo_orchard_control_manager_ros2 {
namespace {

using std::chrono_literals::operator""ms;
using std_srvs::srv::Trigger;

std::string WriteTempYaml(const std::string& filename, const std::string& content) {
  const auto path = std::filesystem::temp_directory_path() / filename;
  std::ofstream out(path);
  out << content;
  return path.string();
}

class ControlManagerCppTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST(ControlManagerConfigTest, LoadsValidYamlAndRejectsInvalid) {
  const std::string valid_path = WriteTempYaml(
      "cm_valid.yaml",
      R"(
channels:
  - name: arm
    msg_type: sensor_msgs/msg/JointState
    autonomous_topic: /auto/arm
    override_topic: /override/arm
    output_topic: /out/arm
  - name: base
    msg_type: geometry_msgs/msg/Twist
    override_topic: /override/cmd_vel
    output_topic: /out/cmd_vel
enable_services:
  - /enable_arm
reset_services:
  - /reset_arm
replay_time_s: 0.2
status_publish_rate_hz: 10.0
)");

  const auto cfg = LoadControlManagerConfig(valid_path);
  ASSERT_EQ(cfg.channels.size(), 2u);
  EXPECT_EQ(cfg.channels[0].name, "arm");
  EXPECT_EQ(cfg.channels[1].msg_type, "geometry_msgs/msg/Twist");
  EXPECT_FALSE(cfg.channels[1].autonomous_topic.has_value());
  EXPECT_DOUBLE_EQ(cfg.replay_time_s, 0.2);

  const std::string invalid_path = WriteTempYaml(
      "cm_invalid.yaml",
      R"(
channels:
  - name: arm
    output_topic: /out/arm
)");
  EXPECT_THROW(LoadControlManagerConfig(invalid_path), std::invalid_argument);
}

TEST_F(ControlManagerCppTest, RoutesCommandsAndNeutralizesTwist) {
  const std::string cfg_path = WriteTempYaml(
      "cm_routing_test.yaml",
      R"(
channels:
  - name: arm
    msg_type: sensor_msgs/msg/JointState
    autonomous_topic: /test_cm/auto/arm
    override_topic: /test_cm/override/arm
    output_topic: /test_cm/out/arm
  - name: base_vel
    msg_type: geometry_msgs/msg/Twist
    autonomous_topic: /test_cm/auto/cmd_vel
    override_topic: /test_cm/override/cmd_vel
    output_topic: /test_cm/out/cmd_vel
  - name: base_path
    msg_type: nav_msgs/msg/Path
    autonomous_topic: /test_cm/auto/path
    output_topic: /test_cm/out/path
enable_services:
  - /test_cm/enable_arm
reset_services:
  - /test_cm/reset_arm
replay_time_s: 0.05
status_publish_rate_hz: 20.0
service_wait_timeout_s: 2.0
service_response_timeout_s: 2.0
)");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("config_file", cfg_path);
  auto cm_node = std::make_shared<ControlManagerNode>(opts);
  auto helper = std::make_shared<rclcpp::Node>("test_cm_helper");

  std::atomic<int> enable_calls{0};
  std::atomic<int> reset_calls{0};
  auto enable_srv = helper->create_service<Trigger>(
      "/test_cm/enable_arm",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        ++enable_calls;
        res->success = true;
        res->message = "enabled";
      });
  auto reset_srv = helper->create_service<Trigger>(
      "/test_cm/reset_arm",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        ++reset_calls;
        res->success = true;
        res->message = "reset ok";
      });

  std::mutex recv_mutex;
  std::vector<sensor_msgs::msg::JointState> arm_out;
  std::vector<geometry_msgs::msg::Twist> twist_out;
  std::vector<nav_msgs::msg::Path> path_out;

  auto arm_sub = helper->create_subscription<sensor_msgs::msg::JointState>(
      "/test_cm/out/arm", 10, [&](const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(recv_mutex);
        arm_out.push_back(*msg);
      });
  auto twist_sub = helper->create_subscription<geometry_msgs::msg::Twist>(
      "/test_cm/out/cmd_vel", 10, [&](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(recv_mutex);
        twist_out.push_back(*msg);
      });
  auto path_sub = helper->create_subscription<nav_msgs::msg::Path>(
      "/test_cm/out/path", 10, [&](const nav_msgs::msg::Path::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(recv_mutex);
        path_out.push_back(*msg);
      });

  auto arm_auto_pub =
      helper->create_publisher<sensor_msgs::msg::JointState>("/test_cm/auto/arm", 10);
  auto arm_ovr_pub =
      helper->create_publisher<sensor_msgs::msg::JointState>("/test_cm/override/arm", 10);
  auto twist_auto_pub =
      helper->create_publisher<geometry_msgs::msg::Twist>("/test_cm/auto/cmd_vel", 10);
  auto path_auto_pub =
      helper->create_publisher<nav_msgs::msg::Path>("/test_cm/auto/path", 10);

  auto auto_cli = helper->create_client<Trigger>(kAutoService);
  auto takeover_cli = helper->create_client<Trigger>(kTakeoverService);
  auto stop_cli = helper->create_client<Trigger>(kStopService);
  auto reset_cli = helper->create_client<Trigger>(kResetService);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(cm_node);
  exec.add_node(helper);
  std::thread spin_thread([&exec]() { exec.spin(); });

  auto call_srv = [](const rclcpp::Client<Trigger>::SharedPtr& cli) {
    EXPECT_TRUE(cli->wait_for_service(2000ms));
    auto fut = cli->async_send_request(std::make_shared<Trigger::Request>());
    EXPECT_EQ(fut.wait_for(2000ms), std::future_status::ready);
    return fut.get();
  };

  // Initial state is STOP
  EXPECT_EQ(cm_node->state(), ControlState::kStop);

  // Enter AUTO
  auto res = call_srv(auto_cli);
  ASSERT_TRUE(res->success) << res->message;
  EXPECT_EQ(cm_node->state(), ControlState::kAuto);
  EXPECT_EQ(enable_calls.load(), 1);

  // Publish autonomous joint, twist, and path
  sensor_msgs::msg::JointState js_auto;
  js_auto.name = {"j1"};
  js_auto.position = {1.25};
  arm_auto_pub->publish(js_auto);

  geometry_msgs::msg::Twist tw;
  tw.linear.x = 0.5;
  twist_auto_pub->publish(tw);

  nav_msgs::msg::Path path;
  path.header.frame_id = "base_link";
  path_auto_pub->publish(path);

  std::this_thread::sleep_for(120ms);
  {
    std::lock_guard<std::mutex> lock(recv_mutex);
    ASSERT_FALSE(arm_out.empty());
    EXPECT_DOUBLE_EQ(arm_out.back().position[0], 1.25);
    ASSERT_FALSE(path_out.empty());
    EXPECT_EQ(path_out.back().header.frame_id, "base_link");
  }

  // Transition AUTO -> TAKEOVER should neutralize twist and replay eligible joint channel
  res = call_srv(takeover_cli);
  ASSERT_TRUE(res->success) << res->message;
  EXPECT_EQ(cm_node->state(), ControlState::kTakeover);
  EXPECT_NE(res->message.find("replay"), std::string::npos);

  std::this_thread::sleep_for(50ms);
  {
    std::lock_guard<std::mutex> lock(recv_mutex);
    ASSERT_FALSE(twist_out.empty());
    EXPECT_DOUBLE_EQ(twist_out.back().linear.x, 0.0);
    EXPECT_GE(arm_out.size(), 2u);
  }

  // Override publishes in TAKEOVER
  sensor_msgs::msg::JointState js_ovr;
  js_ovr.name = {"j1"};
  js_ovr.position = {2.5};
  arm_ovr_pub->publish(js_ovr);
  std::this_thread::sleep_for(50ms);
  {
    std::lock_guard<std::mutex> lock(recv_mutex);
    EXPECT_DOUBLE_EQ(arm_out.back().position[0], 2.5);
  }

  // Reset transitions to STOP and calls reset service
  res = call_srv(reset_cli);
  ASSERT_TRUE(res->success) << res->message;
  EXPECT_EQ(cm_node->state(), ControlState::kStop);
  EXPECT_EQ(reset_calls.load(), 1);

  // Stop when already stopped succeeds
  res = call_srv(stop_cli);
  ASSERT_TRUE(res->success);

  exec.cancel();
  spin_thread.join();
}

}  // namespace
}  // namespace robo_orchard_control_manager_ros2

namespace robo_orchard_control_manager_ros2 {
namespace {

TEST_F(ControlManagerCppTest, EdgeCasesReplaySkipAndFailureHandling) {
  const std::string cfg_path = WriteTempYaml(
      "cm_edge_cases.yaml",
      R"(
channels:
  - name: arm_a
    msg_type: sensor_msgs/msg/JointState
    autonomous_topic: /test_edge/auto/arm_a
    output_topic: /test_edge/out/arm_a
  - name: arm_b
    msg_type: sensor_msgs/msg/JointState
    autonomous_topic: /test_edge/auto/arm_b
    output_topic: /test_edge/out/arm_b
  - name: override_only
    msg_type: sensor_msgs/msg/JointState
    override_topic: /test_edge/override/only
    output_topic: /test_edge/out/only
enable_services:
  - /test_edge/enable
reset_services:
  - /test_edge/reset
inference_disable_services:
  - /test_edge/disable_inference
inference_node_candidates:
  - /nonexistent_deploy_node
replay_time_s: 0.05
status_publish_rate_hz: 20.0
service_wait_timeout_s: 0.15
service_response_timeout_s: 0.15
)");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("config_file", cfg_path);
  auto cm_node = std::make_shared<ControlManagerNode>(opts);
  auto helper = std::make_shared<rclcpp::Node>("test_edge_helper");

  std::atomic<bool> fail_enable{true};
  std::atomic<bool> block_enable{false};
  std::atomic<int> reset_calls{0};
  auto enable_srv = helper->create_service<Trigger>(
      "/test_edge/enable",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        if (block_enable.load()) {
          std::this_thread::sleep_for(120ms);
        }
        res->success = !fail_enable.load();
        res->message = fail_enable.load() ? "enable rejected" : "ok";
      });
  auto reset_srv = helper->create_service<Trigger>(
      "/test_edge/reset",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        ++reset_calls;
        res->success = true;
        res->message = "reset ok";
      });

  auto arm_a_pub =
      helper->create_publisher<sensor_msgs::msg::JointState>("/test_edge/auto/arm_a", 10);
  auto auto_cli = helper->create_client<Trigger>(kAutoService);
  auto takeover_cli = helper->create_client<Trigger>(kTakeoverService);
  auto reset_cli = helper->create_client<Trigger>(kResetService);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(cm_node);
  exec.add_node(helper);
  std::thread spin_thread([&exec]() { exec.spin(); });

  auto call_srv = [](const rclcpp::Client<Trigger>::SharedPtr& cli) {
    EXPECT_TRUE(cli->wait_for_service(2000ms));
    auto fut = cli->async_send_request(std::make_shared<Trigger::Request>());
    EXPECT_EQ(fut.wait_for(2000ms), std::future_status::ready);
    return fut.get();
  };

  // 1. enable_services failure keeps state in STOP
  auto res = call_srv(auto_cli);
  EXPECT_FALSE(res->success);
  EXPECT_EQ(cm_node->state(), ControlState::kStop);

  // 2. Concurrent transition rejection while AUTO is in progress
  fail_enable.store(false);
  block_enable.store(true);
  auto fut1 = auto_cli->async_send_request(std::make_shared<Trigger::Request>());
  std::this_thread::sleep_for(30ms);
  auto res_concurrent = call_srv(takeover_cli);
  EXPECT_FALSE(res_concurrent->success);
  EXPECT_NE(res_concurrent->message.find("already in progress"), std::string::npos);
  ASSERT_EQ(fut1.wait_for(2000ms), std::future_status::ready);
  EXPECT_TRUE(fut1.get()->success);
  EXPECT_EQ(cm_node->state(), ControlState::kAuto);
  block_enable.store(false);

  // 3. All-or-none replay: only arm_a has history, arm_b lacks history -> no replay
  sensor_msgs::msg::JointState js;
  js.name = {"j1"};
  js.position = {1.0};
  arm_a_pub->publish(js);
  std::this_thread::sleep_for(80ms);
  res = call_srv(takeover_cli);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->message, "Entered TAKEOVER.");

  // 4. Reset skips absent optional inference_node_candidates and still runs reset_services
  res = call_srv(reset_cli);
  EXPECT_TRUE(res->success) << res->message;
  EXPECT_EQ(reset_calls.load(), 1);
  EXPECT_EQ(cm_node->state(), ControlState::kStop);

  exec.cancel();
  spin_thread.join();
}

}  // namespace
}  // namespace robo_orchard_control_manager_ros2

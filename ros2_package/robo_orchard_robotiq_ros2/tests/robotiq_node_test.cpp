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

#define ROBO_ORCHARD_ROBOTIQ_NO_MAIN
#include "robotiq_driver_node.cpp"

#include <gtest/gtest.h>

#include <atomic>
#include <limits>

namespace
{
class RclcppGuard
{
public:
  RclcppGuard() { rclcpp::init(0, nullptr); }
  ~RclcppGuard() { rclcpp::shutdown(); }
};
} // namespace

class RobotiqNode : public testing::TestWithParam<bool>
{
};

TEST_P(RobotiqNode, FakeServiceCommandAndStatusContract)
{
  using namespace std::chrono_literals;
  RclcppGuard rclcpp_guard;
  rclcpp::NodeOptions options;
  options.parameter_overrides(
      {rclcpp::Parameter("use_fake", true), rclcpp::Parameter("status_timeout_ms", 300)});
  if (GetParam())
  {
    options.append_parameter_override("auto_enable", true);
  }
  auto driver = std::make_shared<robo_orchard_robotiq_ros2::RobotiqDriver>(options);
  auto client = std::make_shared<rclcpp::Node>("robotiq_test_client");
  std::atomic<double> opening{-1.0};
  std::atomic<bool> online{false};
  std::atomic<bool> enabled{false};
  std::atomic<bool> activated{false};
  auto states = client->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10,
      [&opening](sensor_msgs::msg::JointState::ConstSharedPtr state)
      {
        EXPECT_EQ(state->name, std::vector<std::string>{"robotiq_gripper"});
        EXPECT_TRUE(state->velocity.empty());
        EXPECT_TRUE(state->effort.empty());
        opening = state->position.at(0);
      });
  auto status = client->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "status", 10,
      [&online, &enabled, &activated](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message)
      {
        for (const auto &item : message->status.at(0).values)
        {
          if (item.key == "online")
          {
            online = item.value == "true";
          }
          if (item.key == "motion_enabled")
          {
            enabled = item.value == "true";
          }
          if (item.key == "activated")
          {
            activated = item.value == "true";
          }
        }
      });
  auto commands = client->create_publisher<sensor_msgs::msg::JointState>("joint_commands", 1);
  auto activate = client->create_client<std_srvs::srv::Trigger>("enable_ctrl");
  auto stop = client->create_client<std_srvs::srv::Trigger>("disable_ctrl");
  auto recover = client->create_client<std_srvs::srv::Trigger>("recover");
  auto reset_ctrl = client->create_client<std_srvs::srv::Trigger>("reset_ctrl");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(driver);
  executor.add_node(client);
  std::thread spin([&executor]() { executor.spin(); });
  const auto wait = [](auto condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (!condition() && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(10ms);
    }
    return condition();
  };
  EXPECT_TRUE(activate->wait_for_service(3s));
  EXPECT_TRUE(reset_ctrl->wait_for_service(3s));
  EXPECT_TRUE(wait([&]() { return online.load() && commands->get_subscription_count() > 0; }));
  EXPECT_FALSE(driver->set_parameter(rclcpp::Parameter("force_fraction", 0.2)).successful);
  EXPECT_FALSE(driver->set_parameter(rclcpp::Parameter("port", "/dev/ttyUSB1")).successful);
  const auto call = [](auto service)
  {
    auto future = service->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if (future.wait_for(3s) != std::future_status::ready)
    {
      return false;
    }
    return future.get()->success;
  };
  if (!GetParam())
  {
    EXPECT_FALSE(enabled.load());
    EXPECT_FALSE(activated.load());
    // reset_ctrl must reject when disabled without activating or sweeping.
    EXPECT_FALSE(call(reset_ctrl));
    EXPECT_FALSE(enabled.load());
    EXPECT_FALSE(activated.load());
    EXPECT_TRUE(call(activate));
  }
  EXPECT_TRUE(wait([&]() { return enabled.load(); }));
  sensor_msgs::msg::JointState command;
  command.name = {"robotiq_gripper"};
  command.position = {0.04};
  commands->publish(command);
  EXPECT_TRUE(wait([&]() { return std::abs(opening.load() - 0.04) < 0.0004; }));

  // Default reset_ctrl returns to 0.085, keeps motion_enabled true, and accepts commands.
  EXPECT_TRUE(call(reset_ctrl));
  EXPECT_TRUE(wait([&]() { return std::abs(opening.load() - 0.085) < 0.0004; }));
  EXPECT_TRUE(enabled.load());
  commands->publish(command);
  EXPECT_TRUE(wait([&]() { return std::abs(opening.load() - 0.04) < 0.0004; }));

  // Dynamic reset_joint_position update succeeds and drives subsequent reset_ctrl.
  EXPECT_TRUE(driver
                  ->set_parameter(
                      rclcpp::Parameter("reset_joint_position", std::vector<double>{0.02}))
                  .successful);
  EXPECT_EQ(driver->get_parameter("reset_joint_position").as_double_array(),
            std::vector<double>{0.02});

  // Invalid dynamic updates are rejected and preserve the previous reset_joint_position.
  EXPECT_FALSE(driver
                   ->set_parameter(
                       rclcpp::Parameter("reset_joint_position", std::vector<double>{}))
                   .successful);
  EXPECT_FALSE(driver
                   ->set_parameter(
                       rclcpp::Parameter("reset_joint_position", std::vector<double>{0.01, 0.02}))
                   .successful);
  EXPECT_FALSE(driver
                   ->set_parameter(
                       rclcpp::Parameter("reset_joint_position", std::vector<double>{-0.01}))
                   .successful);
  EXPECT_FALSE(driver
                   ->set_parameter(
                       rclcpp::Parameter("reset_joint_position", std::vector<double>{0.1}))
                   .successful);
  EXPECT_FALSE(driver
                   ->set_parameter(rclcpp::Parameter(
                       "reset_joint_position",
                       std::vector<double>{std::numeric_limits<double>::quiet_NaN()}))
                   .successful);
  EXPECT_FALSE(driver->set_parameter(rclcpp::Parameter("reset_joint_position", 0.05)).successful);
  EXPECT_FALSE(driver
                   ->set_parameters_atomically({
                       rclcpp::Parameter("reset_joint_position", std::vector<double>{0.06}),
                       rclcpp::Parameter("force_fraction", 0.2),
                   })
                   .successful);
  EXPECT_EQ(driver->get_parameter("reset_joint_position").as_double_array(),
            std::vector<double>{0.02});

  EXPECT_TRUE(call(reset_ctrl));
  EXPECT_TRUE(wait([&]() { return std::abs(opening.load() - 0.02) < 0.0004; }));
  EXPECT_TRUE(enabled.load());
  commands->publish(command);
  EXPECT_TRUE(wait([&]() { return std::abs(opening.load() - 0.04) < 0.0004; }));

  EXPECT_TRUE(call(stop));
  EXPECT_TRUE(wait([&]() { return !enabled.load(); }));
  EXPECT_FALSE(call(reset_ctrl));
  EXPECT_FALSE(enabled.load());
  command.position = {0.08};
  commands->publish(command);
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(enabled.load());
  EXPECT_NEAR(opening.load(), 0.04, 0.0004);
  EXPECT_TRUE(call(recover));
  EXPECT_TRUE(call(stop));
  executor.cancel();
  spin.join();
  executor.remove_node(driver);
  driver.reset();
}

INSTANTIATE_TEST_SUITE_P(StartupEnable, RobotiqNode, testing::Bool());

TEST(RobotiqParameters, RejectsBusyDynamicUpdateAndInvalidStartupParameters)
{
  using namespace std::chrono_literals;
  RclcppGuard rclcpp_guard;

  const auto expect_invalid_startup = [](std::vector<rclcpp::Parameter> overrides)
  {
    overrides.emplace_back("use_fake", true);
    rclcpp::NodeOptions options;
    options.parameter_overrides(std::move(overrides));
    EXPECT_THROW((void)std::make_shared<robo_orchard_robotiq_ros2::RobotiqDriver>(options),
                 std::invalid_argument);
  };

  expect_invalid_startup({rclcpp::Parameter("reset_joint_position", std::vector<double>{})});
  expect_invalid_startup(
      {rclcpp::Parameter("reset_joint_position", std::vector<double>{0.01, 0.02})});
  expect_invalid_startup({rclcpp::Parameter("reset_joint_position", std::vector<double>{-0.01})});
  expect_invalid_startup({rclcpp::Parameter("reset_joint_position", std::vector<double>{0.1})});
  expect_invalid_startup({rclcpp::Parameter(
      "reset_joint_position", std::vector<double>{std::numeric_limits<double>::quiet_NaN()})});
  expect_invalid_startup({rclcpp::Parameter("reset_timeout_ms", 0)});
  expect_invalid_startup({rclcpp::Parameter("reset_timeout_ms", 60001)});
  expect_invalid_startup({rclcpp::Parameter("reset_goal_tolerance_m", 0.0)});
  expect_invalid_startup({rclcpp::Parameter("reset_goal_tolerance_m", -0.001)});
  expect_invalid_startup({rclcpp::Parameter("reset_goal_tolerance_m", 0.1)});
  expect_invalid_startup(
      {rclcpp::Parameter("reset_goal_tolerance_m", std::numeric_limits<double>::infinity())});

  // Slow exchange rate keeps startup auto_enable busy long enough to verify busy rejection.
  rclcpp::NodeOptions busy_options;
  busy_options.parameter_overrides({
      rclcpp::Parameter("use_fake", true),
      rclcpp::Parameter("auto_enable", true),
      rclcpp::Parameter("exchange_rate_hz", 2.0),
      rclcpp::Parameter("status_timeout_ms", 2000),
      rclcpp::Parameter("reset_joint_position", std::vector<double>{0.05}),
  });
  auto driver = std::make_shared<robo_orchard_robotiq_ros2::RobotiqDriver>(busy_options);
  const auto res = driver->set_parameter(
      rclcpp::Parameter("reset_joint_position", std::vector<double>{0.02}));
  EXPECT_FALSE(res.successful);
  EXPECT_EQ(driver->get_parameter("reset_joint_position").as_double_array(),
            std::vector<double>{0.05});
  driver.reset();
}

TEST(RobotiqStartup, FailedAutoEnableStaysDisabledWithoutRetry)
{
  using namespace std::chrono_literals;
  RclcppGuard rclcpp_guard;
  rclcpp::NodeOptions options;
  // The activation deadline cannot cover the next 100 ms SDK exchange.
  options.parameter_overrides({rclcpp::Parameter("use_fake", true),
                               rclcpp::Parameter("auto_enable", true),
                               rclcpp::Parameter("exchange_rate_hz", 10.0),
                               rclcpp::Parameter("activation_timeout_ms", 1)});
  auto driver = std::make_shared<robo_orchard_robotiq_ros2::RobotiqDriver>(options);
  auto client = std::make_shared<rclcpp::Node>("robotiq_startup_test_client");
  bool completed = false;
  int disabled_samples = 0;
  auto status = client->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "status", 10,
      [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message)
      {
        bool busy = false;
        for (const auto &item : message->status.at(0).values)
        {
          if (item.key == "operation_busy")
          {
            busy = item.value == "true";
          }
          if (item.key == "motion_enabled")
          {
            EXPECT_EQ(item.value, "false");
          }
        }
        if (completed)
        {
          EXPECT_FALSE(busy);
        }
        if (!busy)
        {
          completed = true;
          ++disabled_samples;
        }
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver);
  executor.add_node(client);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < deadline)
  {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_TRUE(completed);
  EXPECT_GT(disabled_samples, 10);
  executor.remove_node(driver);
  driver.reset();
}

TEST(RobotiqResetFailure, TimeoutStopsAndDisablesMotion)
{
  using namespace std::chrono_literals;
  RclcppGuard rclcpp_guard;
  rclcpp::NodeOptions options;
  // 5 Hz exchange period (200 ms) exceeds reset_timeout_ms=10 during reset_ctrl,
  // while status_timeout_ms=2000 allows initial stop and activate to succeed.
  options.parameter_overrides({
      rclcpp::Parameter("use_fake", true),
      rclcpp::Parameter("exchange_rate_hz", 5.0),
      rclcpp::Parameter("status_timeout_ms", 2000),
      rclcpp::Parameter("reset_timeout_ms", 10),
  });
  auto driver = std::make_shared<robo_orchard_robotiq_ros2::RobotiqDriver>(options);
  auto client = std::make_shared<rclcpp::Node>("robotiq_reset_timeout_client");
  std::atomic<bool> enabled{false};
  std::atomic<bool> go_to{true};
  auto status = client->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "status", 10,
      [&enabled, &go_to](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message)
      {
        for (const auto &item : message->status.at(0).values)
        {
          if (item.key == "motion_enabled")
          {
            enabled = item.value == "true";
          }
          if (item.key == "go_to")
          {
            go_to = item.value == "true";
          }
        }
      });
  auto activate = client->create_client<std_srvs::srv::Trigger>("enable_ctrl");
  auto reset_ctrl = client->create_client<std_srvs::srv::Trigger>("reset_ctrl");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(driver);
  executor.add_node(client);
  std::thread spin([&executor]() { executor.spin(); });
  ASSERT_TRUE(activate->wait_for_service(3s));
  ASSERT_TRUE(reset_ctrl->wait_for_service(3s));
  auto act_future =
      activate->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(act_future.wait_for(5s), std::future_status::ready);
  ASSERT_TRUE(act_future.get()->success);

  auto reset_future =
      reset_ctrl->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(reset_future.wait_for(5s), std::future_status::ready);
  EXPECT_FALSE(reset_future.get()->success);

  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while ((enabled.load() || go_to.load()) && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_FALSE(enabled.load());
  EXPECT_FALSE(go_to.load());
  executor.cancel();
  spin.join();
  executor.remove_node(driver);
  driver.reset();
}

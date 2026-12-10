// Project RoboOrchard
//
// Copyright (c) 2026 Horizon Robotics. All Rights Reserved.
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

#include "marvin_reset_targets.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace
{

using robo_orchard_marvin_ros2::apply_reset_parameter_updates;
using robo_orchard_marvin_ros2::declare_reset_joint_positions;
using robo_orchard_marvin_ros2::kDefaultLeftResetJointPosition;
using robo_orchard_marvin_ros2::kDefaultRightResetJointPosition;
using robo_orchard_marvin_ros2::MarvinResetJointArray;

class MarvinResetTargetsTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

TEST_F(MarvinResetTargetsTest, DeclaresBuiltInSafeM6SHomeDefaults)
{
  rclcpp::Node node("marvin_reset_defaults");
  const auto targets = declare_reset_joint_positions(node);
  EXPECT_EQ(targets[0], kDefaultLeftResetJointPosition);
  EXPECT_EQ(targets[1], kDefaultRightResetJointPosition);
  EXPECT_EQ(
    node.get_parameter("left_reset_joint_position").as_double_array(),
    std::vector<double>(
      kDefaultLeftResetJointPosition.begin(),
      kDefaultLeftResetJointPosition.end()));
  EXPECT_EQ(
    node.get_parameter("right_reset_joint_position").as_double_array(),
    std::vector<double>(
      kDefaultRightResetJointPosition.begin(),
      kDefaultRightResetJointPosition.end()));
}

TEST_F(MarvinResetTargetsTest, StartupRejectsWrongLengthOrNonFiniteOverrides)
{
  const std::vector<rclcpp::Parameter> invalid_overrides{
    rclcpp::Parameter("left_reset_joint_position", std::vector<double>(6, 0.0)),
    rclcpp::Parameter("right_reset_joint_position", std::vector<double>(8, 0.0)),
    rclcpp::Parameter(
      "left_reset_joint_position",
      std::vector<double>(7, std::numeric_limits<double>::quiet_NaN())),
    rclcpp::Parameter(
      "right_reset_joint_position",
      std::vector<double>(7, std::numeric_limits<double>::infinity())),
    rclcpp::Parameter(
      "left_reset_joint_position",
      std::vector<double>{-2.97, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}),
    rclcpp::Parameter(
      "right_reset_joint_position",
      std::vector<double>{0.0, 0.0, 0.0, 1.05, 0.0, 0.0, 0.0}),
    rclcpp::Parameter(
      "left_reset_joint_position",
      std::vector<double>{90.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}),
  };
  for (const auto & override_param : invalid_overrides) {
    SCOPED_TRACE(override_param.get_name());
    rclcpp::NodeOptions options;
    options.parameter_overrides({override_param});
    rclcpp::Node node("marvin_reset_invalid_startup", options);
    EXPECT_THROW(
      declare_reset_joint_positions(node), std::invalid_argument);
  }
}

TEST_F(MarvinResetTargetsTest, DynamicUpdatesValidateAndEnforcePerArmBusyGuard)
{
  rclcpp::Node node("marvin_reset_dynamic");
  node.declare_parameter<double>("reset_duration_s", 5.0);
  auto targets = declare_reset_joint_positions(node);
  std::array<bool, 2> resetting{false, false};
  auto handle = node.add_on_set_parameters_callback(
    [&](const std::vector<rclcpp::Parameter> & parameters) {
      return apply_reset_parameter_updates(
        parameters,
        [&](std::size_t arm_index) {return resetting[arm_index];},
        targets);
    });
  (void)handle;

  const MarvinResetJointArray custom_left{0.1, 0.2, 0.3, -0.4, 0.5, -0.6, 0.7};
  const MarvinResetJointArray custom_right{-0.1, 0.2, -0.3, -0.4, -0.5, -0.6, -0.7};

  auto result = node.set_parameters_atomically(
    {rclcpp::Parameter(
        "left_reset_joint_position",
        std::vector<double>(custom_left.begin(), custom_left.end()))});
  ASSERT_TRUE(result.successful) << result.reason;
  EXPECT_EQ(targets[0], custom_left);
  EXPECT_EQ(targets[1], kDefaultRightResetJointPosition);

  // Reject wrong length, non-finite, wrong type, startup-only parameter, and
  // mixed batch.
  const std::vector<std::vector<rclcpp::Parameter>> invalid_batches{
    {rclcpp::Parameter("left_reset_joint_position", std::vector<double>(6, 0.0))},
    {rclcpp::Parameter("right_reset_joint_position", std::vector<double>(8, 0.0))},
    {rclcpp::Parameter(
        "left_reset_joint_position",
        std::vector<double>(7, std::numeric_limits<double>::quiet_NaN()))},
    {rclcpp::Parameter(
        "right_reset_joint_position",
        std::vector<double>(7, -std::numeric_limits<double>::infinity()))},
    {rclcpp::Parameter(
        "left_reset_joint_position",
        std::vector<double>{-2.97, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0})},
    {rclcpp::Parameter(
        "right_reset_joint_position",
        std::vector<double>{0.0, 0.0, 0.0, 1.05, 0.0, 0.0, 0.0})},
    {rclcpp::Parameter(
        "left_reset_joint_position",
        std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 90.0})},
    {rclcpp::Parameter("left_reset_joint_position", 1.0)},
    {rclcpp::Parameter("reset_duration_s", 3.0)},
    {
      rclcpp::Parameter(
        "right_reset_joint_position",
        std::vector<double>(custom_right.begin(), custom_right.end())),
      rclcpp::Parameter("reset_duration_s", 3.0),
    },
  };
  for (std::size_t index = 0; index < invalid_batches.size(); ++index) {
    SCOPED_TRACE(index);
    EXPECT_FALSE(node.set_parameters_atomically(invalid_batches[index]).successful);
  }
  EXPECT_EQ(targets[0], custom_left);
  EXPECT_EQ(targets[1], kDefaultRightResetJointPosition);

  // Right arm resetting: updating left alone succeeds, updating right fails,
  // and atomic batch updating both left + right mutates neither.
  resetting = {false, true};
  const MarvinResetJointArray idle_left{0.2, 0.3, 0.4, -0.5, 0.6, -0.7, 0.8};
  result = node.set_parameters_atomically(
    {rclcpp::Parameter(
        "left_reset_joint_position",
        std::vector<double>(idle_left.begin(), idle_left.end()))});
  ASSERT_TRUE(result.successful) << result.reason;
  EXPECT_EQ(targets[0], idle_left);

  result = node.set_parameters_atomically(
    {rclcpp::Parameter(
        "right_reset_joint_position",
        std::vector<double>(custom_right.begin(), custom_right.end()))});
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("in progress"), std::string::npos);

  result = node.set_parameters_atomically(
    {
      rclcpp::Parameter(
        "left_reset_joint_position",
        std::vector<double>(custom_left.begin(), custom_left.end())),
      rclcpp::Parameter(
        "right_reset_joint_position",
        std::vector<double>(custom_right.begin(), custom_right.end())),
    });
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(targets[0], idle_left);
  EXPECT_EQ(targets[1], kDefaultRightResetJointPosition);

  // Once idle again, atomic update of both succeeds.
  resetting = {false, false};
  result = node.set_parameters_atomically(
    {
      rclcpp::Parameter(
        "left_reset_joint_position",
        std::vector<double>(custom_left.begin(), custom_left.end())),
      rclcpp::Parameter(
        "right_reset_joint_position",
        std::vector<double>(custom_right.begin(), custom_right.end())),
    });
  ASSERT_TRUE(result.successful) << result.reason;
  EXPECT_EQ(targets[0], custom_left);
  EXPECT_EQ(targets[1], custom_right);
}

}  // namespace

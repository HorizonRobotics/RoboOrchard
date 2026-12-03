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

#include "robo_orchard_g1d_ros2/kinematics.hpp"

#include <gtest/gtest.h>

namespace {

std::array<std::vector<std::string>, 2> names() {
  std::array<std::vector<std::string>, 2> result;
  for (int s = 0; s < 2; ++s) {
    for (auto axis :
         {"shoulder_pitch",
          "shoulder_roll",
          "shoulder_yaw",
          "elbow",
          "wrist_roll",
          "wrist_pitch",
          "wrist_yaw",
          "gripper"}) {
      result[s].push_back(
          std::string(s == 0 ? "left" : "right") + "_" + axis + "_joint");
    }
  }
  return result;
}

}  // namespace

TEST(Kinematics, PoseAndChainTransformsMatchAnalyticFixture) {
  g1d::Kinematics fk(
      TEST_URDF,
      "torso_link",
      {"left_dex1_base_link", "right_dex1_base_link"},
      names());
  std::vector<double> q(8, 0.0);
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 123;
  for (int side = 0; side < 2; ++side) {
    auto pose = fk.pose(side, q, stamp);
    EXPECT_NEAR(pose.pose.position.x, 8.0, 1e-9);
    EXPECT_NEAR(pose.pose.position.y, 0.0, 1e-9);
    q[0] = 1.5707963267948966;
    pose = fk.pose(side, q, stamp);
    EXPECT_NEAR(pose.pose.position.x, 1.0, 1e-9);
    EXPECT_NEAR(pose.pose.position.y, 7.0, 1e-9);
    auto tf = fk.transforms(side, q, stamp);
    EXPECT_EQ(tf.size(), 8u);
    EXPECT_EQ(tf.front().header.frame_id, "torso_link");
    EXPECT_EQ(tf.back().header.stamp.sec, 123);
    q[0] = 0.0;
  }
}

TEST(Kinematics, RejectsUnknownModelOrUnmeasuredJoints) {
  EXPECT_THROW(
      g1d::Kinematics(
          "",
          "torso_link",
          {"left_dex1_base_link", "right_dex1_base_link"},
          names()),
      std::invalid_argument);
  auto wrong = names();
  wrong[0][0] = "unmeasured";
  EXPECT_THROW(
      g1d::Kinematics(
          TEST_URDF,
          "torso_link",
          {"left_dex1_base_link", "right_dex1_base_link"},
          wrong),
      std::invalid_argument);
}

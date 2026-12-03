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

#include "robo_orchard_g1d_ros2/control.hpp"

#include <gtest/gtest.h>

#include <limits>

using namespace g1d;

class ControlTest : public ::testing::Test {
 protected:
  Options options;
  Feedback f;
  double now = 0.0;

  void SetUp() override {
    f.have_lowstate = true;
    f.have_waist_pitch = true;
    f.q[14] = f.q[15] = 1.0;
    f.waist_yaw_q = 0.05;
    f.waist_pitch_q = 0.10;
    f.head_q = {0.1, -0.1};
  }

  StepOutput tick(Controller& c, int count = 1) {
    StepOutput out{};
    for (int i = 0; i < count; ++i) {
      now += 0.002;
      f.lowstate_received = now;
      f.waist_pitch_received = now;
      out = c.step(f, now, 0.002);
    }
    return out;
  }

  void ready_arm(Controller& c, int side = 0) {
    ASSERT_TRUE(c.enable_arm(side, f, now));
    tick(c, 1001);
    ASSERT_EQ(c.sides[side].phase, Phase::HOLD);
  }
};

TEST_F(ControlTest, IdleControllerNeverWritesCommands) {
  Controller c(options);
  auto out = tick(c, 10);
  EXPECT_FALSE(out.write_lowcmd);
  EXPECT_FALSE(out.write_waist_pitch);
  for (const auto& mc : out.lowcmd) {
    EXPECT_EQ(mc.mode, 0);
  }
}

TEST_F(ControlTest, ArmRequiresFreshHealthyFeedbackAndDebouncesMotorErrors) {
  Controller c(options);
  f.have_lowstate = false;
  EXPECT_FALSE(c.enable_arm(0, f, now));
  f.have_lowstate = true;
  f.error[0] = 1;
  EXPECT_FALSE(c.enable_arm(0, f, now));
  f.error[0] = 0;
  f.q[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(c.enable_arm(0, f, now));
  f.q[0] = 0.0;
  EXPECT_FALSE(c.enable_arm(0, f, 1.0));

  // Encoder feedback beyond soft joint limits or gripper status bits does not
  // block enable or latch whole-robot fault; commanded targets clamp cleanly.
  f.q[0] = kLower[0] - 0.25;
  f.q[14] = -0.50;
  f.error[14] = 3;
  f.lowstate_received = now;
  ASSERT_TRUE(c.enable_arm(0, f, now));
  auto out = tick(c, 30);
  EXPECT_FALSE(c.faulted());
  EXPECT_DOUBLE_EQ(out.lowcmd[15].q, kLower[0]);
  EXPECT_DOUBLE_EQ(out.lowcmd[31].q, -0.3);

  // Transient arm motor error shorter than 50 ms recovers; sustained error
  // latches fault with explicit motor and error code diagnostics.
  f.error[0] = 7;
  tick(c, 20);
  EXPECT_FALSE(c.faulted());
  f.error[0] = 0;
  tick(c, 5);
  EXPECT_FALSE(c.faulted());

  f.error[0] = 7;
  tick(c, 25);
  EXPECT_TRUE(c.faulted());
  EXPECT_NE(c.sides[0].reason.find("motor 15 error=7"), std::string::npos);
}

TEST_F(ControlTest, IndependentArmEnableLeavesOtherSlotsUnlocked) {
  Controller c(options);
  ASSERT_TRUE(c.enable_arm(0, f, now));
  auto out = tick(c, 500);
  EXPECT_TRUE(out.write_lowcmd);
  EXPECT_FALSE(out.write_waist_pitch);
  EXPECT_NEAR(out.lowcmd[15].kp, 40.0, 0.1);
  EXPECT_EQ(out.lowcmd[22].mode, 0);
  for (int slot : {0, 12, 13, 14, 29, 30, 32, 34}) {
    EXPECT_EQ(out.lowcmd[slot].mode, 0);
  }
  tick(c, 501);
  EXPECT_EQ(c.sides[0].phase, Phase::HOLD);
  EXPECT_EQ(c.sides[1].phase, Phase::DISABLED);
}

TEST_F(ControlTest, ArmWithoutGripperOrHeadIgnoresAbsentSlots) {
  options.has_gripper = false;
  options.has_head = false;
  Controller c(options);
  EXPECT_EQ(c.joints_per_side(), 7);

  f.q[14] = 99.0;
  f.error[14] = 9;
  f.head_q = {99.0, 99.0};
  f.head_error = {9, 9};

  EXPECT_FALSE(c.enable_head(f, now));
  ready_arm(c, 0);

  std::array<double, 8> q{};
  q[0] = 0.4;
  q[7] = std::numeric_limits<double>::quiet_NaN();
  ASSERT_TRUE(c.target_arm(0, q, false, now));
  auto out = tick(c, 20);
  EXPECT_EQ(out.lowcmd[15].mode, 1);
  EXPECT_EQ(out.lowcmd[31].mode, 0);
  EXPECT_EQ(out.lowcmd[33].mode, 0);
  EXPECT_EQ(out.lowcmd[29].mode, 0);
  EXPECT_EQ(out.lowcmd[30].mode, 0);
}

TEST_F(ControlTest, ConfigurableGripperLimitsEnforced) {
  options.gripper_lower = {0.0, 0.0};
  options.gripper_upper = {1.45, 1.45};
  Controller c(options);
  f.q[14] = 2.0;
  ready_arm(c, 0);
  EXPECT_DOUBLE_EQ(c.arm_command[14], 1.45);

  f.q[14] = 1.40;
  std::array<double, 8> q{};
  q[7] = 5.4;
  ASSERT_TRUE(c.target_arm(0, q, true, now));
  auto out = tick(c, 200);
  EXPECT_LE(out.lowcmd[31].q, 1.45 + 1e-6);
}

TEST_F(ControlTest, LargeInitialOffsetAlignsAndNanRejected) {
  Controller c(options);
  ready_arm(c, 0);
  std::array<double, 8> q{};
  q[0] = 1.5;
  ASSERT_TRUE(c.target_arm(0, q, false, now));
  EXPECT_EQ(c.sides[0].phase, Phase::FOLLOW);
  EXPECT_TRUE(c.sides[0].aligning);
  auto out = tick(c);
  EXPECT_LE(out.lowcmd[15].q, options.align_velocity * 0.002 + 1e-6);

  q[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(c.target_arm(0, q, false, now));
  EXPECT_EQ(c.sides[0].phase, Phase::HOLD);
}

TEST_F(ControlTest, BoundedSlewGripperEnvelopeAndTimeout) {
  Controller c(options);
  ready_arm(c, 0);
  ready_arm(c, 1);
  std::array<double, 8> q{};
  q[0] = 0.8;
  q[7] = 5.4;
  ASSERT_TRUE(c.target_arm(0, q, true, now));
  q[0] = 0.4;
  ASSERT_TRUE(c.target_arm(1, q, false, now));
  auto out = tick(c);
  EXPECT_LE(out.lowcmd[15].q, 0.001001);
  for (int i = 0; i < 150; ++i) {
    ASSERT_TRUE(c.target_arm(1, q, false, now));
    tick(c);
  }
  EXPECT_EQ(c.sides[0].phase, Phase::HOLD);
  EXPECT_EQ(c.sides[1].phase, Phase::FOLLOW);
  EXPECT_LE(
      c.arm_command[14],
      f.q[14] + options.gripper_max_tracking_error + 1e-6);
}

TEST_F(ControlTest, DefaultGripperPreloadBoundAndStallTorqueCap) {
  Controller c(options);
  f.q[14] = 0.0;
  ready_arm(c, 0);
  std::array<double, 8> q{};
  q[7] = -1.0;
  ASSERT_TRUE(c.target_arm(0, q, true, now));
  StepOutput out{};
  for (int i = 0; i < 60; ++i) {
    ASSERT_TRUE(c.target_arm(0, q, true, now));
    out = tick(c);
  }
  EXPECT_DOUBLE_EQ(out.lowcmd[31].q, -0.3);

  f.q[14] = 1.5;
  for (int i = 0; i < 100; ++i) {
    ASSERT_TRUE(c.target_arm(0, q, true, now));
    out = tick(c);
  }
  EXPECT_NEAR(out.lowcmd[31].q, 1.5 - 0.45, 1e-6);
  EXPECT_NEAR(out.lowcmd[31].kp * (f.q[14] - out.lowcmd[31].q), 2.25, 1e-6);
}

TEST_F(ControlTest, ConfigurableGripperVelocityEnvelopeAndGains) {
  options.gripper_velocity = 20.0;
  options.gripper_max_tracking_error = 1.5;
  options.gripper_kp = 8.0;
  options.gripper_kd = 0.12;
  Controller c(options);
  ready_arm(c, 0);
  std::array<double, 8> q{};
  q[7] = 5.4;
  ASSERT_TRUE(c.target_arm(0, q, true, now));
  auto out = tick(c);
  EXPECT_NEAR(out.lowcmd[31].q, 1.0 + 20.0 * 0.002, 1e-6);
  EXPECT_DOUBLE_EQ(out.lowcmd[31].kp, 8.0);
  EXPECT_DOUBLE_EQ(out.lowcmd[31].kd, 0.12);
  for (int i = 0; i < 100; ++i) {
    ASSERT_TRUE(c.target_arm(0, q, true, now));
    out = tick(c);
  }
  EXPECT_NEAR(out.lowcmd[31].q, f.q[14] + 1.5, 1e-6);
}

TEST_F(ControlTest, WaistAndHeadControlAndCleanRelease) {
  Controller c(options);
  ASSERT_TRUE(c.enable_waist(f, now));
  ASSERT_TRUE(c.enable_head(f, now));
  auto out = tick(c, 1001);
  EXPECT_EQ(c.waist.phase, Phase::HOLD);
  EXPECT_EQ(c.head.phase, Phase::HOLD);
  EXPECT_TRUE(out.write_lowcmd);
  EXPECT_TRUE(out.write_waist_pitch);
  EXPECT_EQ(out.lowcmd[12].mode, 1);
  EXPECT_EQ(out.waist_pitch.mode, 1);
  EXPECT_EQ(out.lowcmd[29].mode, 1);

  ASSERT_TRUE(c.target_waist({0.15, 0.20}, now));
  ASSERT_TRUE(c.target_head({0.20, 0.0}, now));
  EXPECT_FALSE(c.waist.aligning);
  EXPECT_FALSE(c.head.aligning);
  out = tick(c, 50);
  EXPECT_GT(out.lowcmd[12].q, 0.05);
  EXPECT_GT(out.waist_pitch.q, 0.10);
  EXPECT_GT(out.lowcmd[29].q, 0.10);

  c.stop();
  out = tick(c, 1001);
  EXPECT_FALSE(c.lowcmd_active());
  EXPECT_EQ(out.lowcmd[12].mode, 0);
  EXPECT_EQ(out.waist_pitch.mode, 0);
  EXPECT_EQ(out.lowcmd[29].mode, 0);
}

TEST_F(ControlTest, WaistAndHeadSoftLimitFeedbackClampsAndDebouncesMotorErrors) {
  Controller c(options);
  ready_arm(c, 0);

  // Waist pitch and head feedback outside soft limits still enable and clamp
  // initial commands without latching fault on the active arm.
  f.waist_pitch_q = options.waist_lower[1] - 0.08;
  f.head_q[0] = options.head_upper[0] + 0.10;
  f.lowstate_received = now;
  f.waist_pitch_received = now;
  ASSERT_TRUE(c.enable_waist(f, now));
  ASSERT_TRUE(c.enable_head(f, now));
  EXPECT_DOUBLE_EQ(c.waist_command[1], options.waist_lower[1]);
  EXPECT_DOUBLE_EQ(c.head_command[0], options.head_upper[0]);

  // Boundary overshoot during 500 Hz control does not fault-latch the robot.
  auto out = tick(c, 50);
  EXPECT_FALSE(c.faulted());
  EXPECT_EQ(c.sides[0].phase, Phase::HOLD);
  EXPECT_DOUBLE_EQ(out.waist_pitch.q, options.waist_lower[1]);
  EXPECT_DOUBLE_EQ(out.lowcmd[29].q, options.head_upper[0]);

  // Transient waist/head motor errors (< 50 ms) recover cleanly.
  f.waist_pitch_error = 4;
  f.head_error[1] = 2;
  tick(c, 20);
  EXPECT_FALSE(c.faulted());
  f.waist_pitch_error = 0;
  f.head_error[1] = 0;
  tick(c, 5);
  EXPECT_FALSE(c.faulted());

  // Sustained motor error (>= 50 ms) latches fault with diagnostic reason.
  f.waist_pitch_error = 4;
  tick(c, 25);
  EXPECT_TRUE(c.faulted());
  EXPECT_NE(c.waist.reason.find("waist_pitch error=4"), std::string::npos);
}

TEST_F(ControlTest, FeedbackLossLatchesFaultAndDamps) {
  Controller c(options);
  ready_arm(c, 0);
  now += 0.15;
  auto out = c.step(f, now, 0.002);
  EXPECT_TRUE(c.faulted());
  EXPECT_EQ(out.lowcmd[15].kp, 0.0);
  EXPECT_GE(out.lowcmd[15].kd, 1.5);
}

TEST(LiftControllerTest, PositionLoopSilenceAndTimeoutBrake) {
  Options options;
  LiftController lift(options);
  EXPECT_FALSE(lift.step(0.0).has_value());

  EXPECT_DOUBLE_EQ(options.lift_kp, 12.0);
  lift.update_state(0.10, 0.0);
  // A 0.05 m target lead produces >= 0.6 normalized speed to clear G1-D's
  // telescopic column static friction deadzone.
  ASSERT_TRUE(lift.command_position(0.15, 0.0));
  auto small_lead_cmd = lift.step(0.005);
  ASSERT_TRUE(small_lead_cmd.has_value());
  EXPECT_DOUBLE_EQ(*small_lead_cmd, 0.6);

  ASSERT_TRUE(lift.command_position(0.25, 0.0));
  auto cmd = lift.step(0.01);
  ASSERT_TRUE(cmd.has_value());
  EXPECT_GT(*cmd, 0.0);
  EXPECT_LE(*cmd, options.lift_max_speed);

  // Within deadband outputs zero speed without dropping ownership.
  lift.update_state(0.249, 0.02);
  cmd = lift.step(0.02);
  ASSERT_TRUE(cmd.has_value());
  EXPECT_DOUBLE_EQ(*cmd, 0.0);

  // Command timeout emits bounded zero pulses then returns to silence.
  auto stop1 = lift.step(0.5);
  ASSERT_TRUE(stop1.has_value());
  EXPECT_DOUBLE_EQ(*stop1, 0.0);
  EXPECT_TRUE(lift.step(0.52).has_value());
  EXPECT_TRUE(lift.step(0.54).has_value());
  EXPECT_FALSE(lift.step(0.56).has_value());
}

TEST(ChassisControllerTest, ClampsVelocityAndSilencesAfterTimeout) {
  Options options;
  ChassisController chassis(options);
  EXPECT_FALSE(chassis.step(0.0).has_value());

  ASSERT_TRUE(chassis.command(2.0, -2.0, 3.0, 0.0));
  auto twist = chassis.step(0.05);
  ASSERT_TRUE(twist.has_value());
  EXPECT_DOUBLE_EQ(twist->linear_x, options.chassis_max_linear_m_s);
  EXPECT_DOUBLE_EQ(twist->linear_y, -options.chassis_max_linear_m_s);
  EXPECT_DOUBLE_EQ(twist->angular_z, options.chassis_max_angular_rad_s);

  auto zero = chassis.step(0.5);
  ASSERT_TRUE(zero.has_value());
  EXPECT_DOUBLE_EQ(zero->linear_x, 0.0);
  EXPECT_DOUBLE_EQ(zero->angular_z, 0.0);
  EXPECT_TRUE(chassis.step(0.52).has_value());
  EXPECT_TRUE(chassis.step(0.54).has_value());
  EXPECT_FALSE(chassis.step(0.56).has_value());
}

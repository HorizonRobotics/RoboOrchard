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

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

namespace g1d {

// Unitree G1-D / G1-D Plus DDS motor layout:
// - rt/lowstate & rt/lowcmd carry 35 motor slots: left arm [15..21], right arm
//   [22..28], optional Dex1 grippers {31, 33} (packed at arm_index 14..15),
//   waist yaw [12], and optional 2-DoF head {29, 30}.
// - Waist pitch uses dedicated DDS topics (rt/waistpitchstate & rt/waistpitchcmd).
constexpr int kArmJointsPerSide = 7;
constexpr int kArmOnlyJoints = 14;
constexpr int kArmGripperJoints = 16;
constexpr double kArmCommandMarginRad = 0.05;
constexpr double kMotorErrorDebounceS = 0.05;
constexpr int kWaistYawSlot = 12;
constexpr std::array<int, 2> kHeadSlots{29, 30};
constexpr std::array<int, kArmGripperJoints> kMotors{
    15, 16, 17, 18, 19, 20, 21,
    22, 23, 24, 25, 26, 27, 28,
    31, 33};

constexpr std::array<double, kArmGripperJoints> kLower{
    -3.0892, -1.5882, -2.618, -1.0472, -1.97222, -1.614429558, -1.614429558,
    -3.0892, -2.2515, -2.618, -1.0472, -1.97222, -1.614429558, -1.614429558,
    0.0, 0.0};

constexpr std::array<double, kArmGripperJoints> kUpper{
    2.6704, 2.2515, 2.618, 2.0944, 1.97222, 1.614429558, 1.614429558,
    2.6704, 1.5882, 2.618, 2.0944, 1.97222, 1.614429558, 1.614429558,
    5.4, 5.4};

constexpr std::array<double, kArmGripperJoints> kKp{
    80.0, 80.0, 80.0, 80.0, 40.0, 40.0, 40.0,
    80.0, 80.0, 80.0, 80.0, 40.0, 40.0, 40.0,
    5.0, 5.0};

constexpr std::array<double, kArmGripperJoints> kKd{
    3.0, 3.0, 3.0, 3.0, 1.5, 1.5, 1.5,
    3.0, 3.0, 3.0, 3.0, 1.5, 1.5, 1.5,
    0.05, 0.05};

constexpr int arm_index(int side, int joint) {
  return joint < kArmJointsPerSide ? side * kArmJointsPerSide + joint
                                   : kArmOnlyJoints + side;
}

using ArmJoints = std::array<double, kArmGripperJoints>;

struct Feedback {
  bool have_lowstate = false;
  double lowstate_received = 0.0;
  ArmJoints q{}, dq{}, effort{};
  std::array<uint32_t, kArmGripperJoints> error{};
  std::array<std::array<int16_t, 2>, kArmGripperJoints> temperature{};

  std::array<double, 2> head_q{}, head_dq{}, head_effort{};
  std::array<uint32_t, 2> head_error{};
  std::array<std::array<int16_t, 2>, 2> head_temperature{};

  double waist_yaw_q = 0.0;
  double waist_yaw_dq = 0.0;
  double waist_yaw_effort = 0.0;
  uint32_t waist_yaw_error = 0;
  std::array<int16_t, 2> waist_yaw_temperature{};

  bool have_waist_pitch = false;
  double waist_pitch_received = 0.0;
  double waist_pitch_q = 0.0;
  double waist_pitch_dq = 0.0;
  double waist_pitch_effort = 0.0;
  uint32_t waist_pitch_error = 0;
  std::array<int16_t, 2> waist_pitch_temperature{};

  uint64_t crc_errors = 0;
  uint64_t invalid_states = 0;
  uint32_t tick = 0;
  uint8_t mode_machine = 0;
};

struct Options {
  bool has_gripper = true;
  bool has_head = true;
  double max_velocity = 2.0;
  double align_velocity = 0.5;
  double gripper_velocity = 20.0;
  double gripper_max_tracking_error = 0.45;
  double gripper_kp = 5.0;
  double gripper_kd = 0.05;
  std::array<double, 2> gripper_lower{-0.3, -0.3};
  std::array<double, 2> gripper_upper{5.4, 5.4};
  double ramp_seconds = 2.0;
  double state_timeout = 0.1;
  double command_timeout = 0.25;

  std::array<double, 2> waist_lower{-0.8, -0.05};
  std::array<double, 2> waist_upper{0.8, 1.22};
  std::array<double, 2> waist_kp{100.0, 500.0};
  std::array<double, 2> waist_kd{2.0, 12.0};
  double waist_velocity = 0.2;

  std::array<double, 2> head_lower{-0.52, -1.0};
  std::array<double, 2> head_upper{0.52, 1.0};
  std::array<double, 2> head_kp{30.0, 30.0};
  std::array<double, 2> head_kd{2.0, 2.0};
  double head_velocity = 0.5;

  double lift_lower_m = 0.0;
  double lift_upper_m = 0.42;
  double lift_kp = 12.0;
  double lift_kd = 0.2;
  double lift_deadband_m = 0.003;
  double lift_max_speed = 0.8;
  double lift_state_timeout = 0.25;

  double chassis_max_linear_m_s = 0.5;
  double chassis_max_angular_rad_s = 0.8;

  void validate() const {
    auto bounded = [](double v, double max) {
      return std::isfinite(v) && v > 0.0 && v <= max;
    };
    if (!bounded(max_velocity, 3.0) || !bounded(align_velocity, max_velocity) ||
        (has_gripper &&
         (!bounded(gripper_velocity, 30.0) ||
          !bounded(gripper_max_tracking_error, 6.0) ||
          !bounded(gripper_kp, 50.0) ||
          !bounded(gripper_kd, 5.0))) ||
        !bounded(ramp_seconds, 10.0) || ramp_seconds < 0.2 ||
        !bounded(state_timeout, 0.5) || !bounded(command_timeout, 1.0)) {
      throw std::invalid_argument("unsafe arm driver limits or timeouts");
    }
    if (has_gripper) {
      for (int s = 0; s < 2; ++s) {
        if (!std::isfinite(gripper_lower[s]) ||
            !std::isfinite(gripper_upper[s]) ||
            gripper_lower[s] >= gripper_upper[s] || gripper_lower[s] < -1.0 ||
            gripper_upper[s] > 10.0) {
          throw std::invalid_argument("invalid gripper bounds");
        }
      }
    }
    if (!bounded(waist_velocity, 1.5) ||
        (has_head && !bounded(head_velocity, 2.0))) {
      throw std::invalid_argument("unsafe waist or head velocity bounds");
    }
    for (int i = 0; i < 2; ++i) {
      if (!std::isfinite(waist_lower[i]) || !std::isfinite(waist_upper[i]) ||
          waist_lower[i] >= waist_upper[i] || !bounded(waist_kp[i], 800.0) ||
          !std::isfinite(waist_kd[i]) || waist_kd[i] <= 0.0 ||
          waist_kd[i] > 30.0) {
        throw std::invalid_argument("invalid waist bounds or gains");
      }
      if (has_head &&
          (!std::isfinite(head_lower[i]) || !std::isfinite(head_upper[i]) ||
           head_lower[i] >= head_upper[i] || !bounded(head_kp[i], 100.0) ||
           !std::isfinite(head_kd[i]) || head_kd[i] <= 0.0 ||
           head_kd[i] > 10.0)) {
        throw std::invalid_argument("invalid head bounds or gains");
      }
    }
    if (!std::isfinite(lift_lower_m) || !std::isfinite(lift_upper_m) ||
        lift_lower_m >= lift_upper_m || !bounded(lift_kp, 50.0) ||
        !std::isfinite(lift_kd) || lift_kd < 0.0 || lift_kd > 10.0 ||
        !std::isfinite(lift_deadband_m) || lift_deadband_m < 0.0 ||
        lift_deadband_m > 0.05 || !bounded(lift_max_speed, 1.0) ||
        !bounded(lift_state_timeout, 1.0)) {
      throw std::invalid_argument("invalid lift controller options");
    }
    if (!bounded(chassis_max_linear_m_s, 1.5) ||
        !bounded(chassis_max_angular_rad_s, 2.0)) {
      throw std::invalid_argument("invalid chassis velocity bounds");
    }
  }
};

enum class Phase { DISABLED, RAMP_IN, HOLD, FOLLOW, RAMP_OUT, FAULT };

inline const char* phase_name(Phase p) {
  switch (p) {
    case Phase::DISABLED:
      return "DISABLED";
    case Phase::RAMP_IN:
      return "RAMP_IN";
    case Phase::HOLD:
      return "HOLD";
    case Phase::FOLLOW:
      return "FOLLOW";
    case Phase::RAMP_OUT:
      return "RAMP_OUT";
    case Phase::FAULT:
      return "FAULT";
  }
  return "UNKNOWN";
}

struct GroupState {
  Phase phase = Phase::DISABLED;
  double gain = 0.0;
  double received = 0.0;
  double fault_age = 0.0;
  bool have_target = false;
  bool aligning = false;
  std::string reason = "disabled";
};

struct MotorCommand {
  int mode = 0;
  double q = 0.0;
  double kp = 0.0;
  double kd = 0.0;
};

struct StepOutput {
  bool write_lowcmd = false;
  std::array<MotorCommand, 35> lowcmd{};
  bool write_waist_pitch = false;
  MotorCommand waist_pitch{};
};

class Controller {
 public:
  explicit Controller(Options options = Options{}) : options_(options) {
    options_.validate();
  }

  int joints_per_side() const {
    return options_.has_gripper ? 8 : kArmJointsPerSide;
  }

  double joint_lower(int side, int joint) const {
    return joint < kArmJointsPerSide ? kLower[arm_index(side, joint)]
                                     : options_.gripper_lower[side];
  }

  double joint_upper(int side, int joint) const {
    return joint < kArmJointsPerSide ? kUpper[arm_index(side, joint)]
                                     : options_.gripper_upper[side];
  }

  bool lowstate_fresh(const Feedback& f, double now) const {
    return f.have_lowstate && now >= f.lowstate_received &&
           now - f.lowstate_received <= options_.state_timeout;
  }

  bool waist_pitch_fresh(const Feedback& f, double now) const {
    return f.have_waist_pitch && now >= f.waist_pitch_received &&
           now - f.waist_pitch_received <= options_.state_timeout;
  }

  // Soft limits clamp initial/streamed targets rather than rejecting enable or
  // latching whole-robot FAULT when encoder readings sit past soft bounds.
  bool enable_arm(int side, const Feedback& f, double now) {
    auto& s = sides[side];
    if (fault_latched_ || stopping_) {
      s.reason = "restart required after fault or shutdown";
      return false;
    }
    if (!lowstate_fresh(f, now)) {
      s.reason = "no fresh lowstate";
      return false;
    }
    const int dof = joints_per_side();
    for (int j = 0; j < dof; ++j) {
      int i = arm_index(side, j);
      if (!std::isfinite(f.q[i])) {
        s.reason = "non-finite feedback on motor " + std::to_string(kMotors[i]);
        return false;
      }
      // Dex1 grippers (j == 7) report non-zero contact status bits in
      // motorstate during normal grasps, so only arm joints gate on error!=0.
      if (j < kArmJointsPerSide && f.error[i]) {
        s.reason = "motor " + std::to_string(kMotors[i]) +
                   " error=" + std::to_string(f.error[i]);
        return false;
      }
    }
    if (s.phase != Phase::DISABLED) {
      return true;
    }
    for (int j = 0; j < dof; ++j) {
      int i = arm_index(side, j);
      motor_error_age_[i] = 0.0;
      arm_command[i] =
          std::clamp(f.q[i], joint_lower(side, j), joint_upper(side, j));
    }
    s = GroupState{};
    s.phase = Phase::RAMP_IN;
    s.reason = "enabling";
    return true;
  }

  bool enable_waist(const Feedback& f, double now) {
    if (fault_latched_ || stopping_) {
      waist.reason = "restart required after fault or shutdown";
      return false;
    }
    if (!lowstate_fresh(f, now) || !waist_pitch_fresh(f, now)) {
      waist.reason = "no fresh waist feedback";
      return false;
    }
    const std::array<double, 2> q{f.waist_yaw_q, f.waist_pitch_q};
    const std::array<uint32_t, 2> err{f.waist_yaw_error, f.waist_pitch_error};
    for (int i = 0; i < 2; ++i) {
      if (!std::isfinite(q[i])) {
        waist.reason = "non-finite waist feedback";
        return false;
      }
      if (err[i]) {
        waist.reason = std::string(i == 0 ? "waist_yaw" : "waist_pitch") +
                       " error=" + std::to_string(err[i]);
        return false;
      }
    }
    if (waist.phase != Phase::DISABLED) {
      return true;
    }
    for (int i = 0; i < 2; ++i) {
      waist_error_age_[i] = 0.0;
      waist_command[i] =
          std::clamp(q[i], options_.waist_lower[i], options_.waist_upper[i]);
    }
    waist = GroupState{};
    waist.phase = Phase::RAMP_IN;
    waist.reason = "enabling";
    return true;
  }

  bool enable_head(const Feedback& f, double now) {
    if (!options_.has_head) {
      head.reason = "head interface disabled";
      return false;
    }
    if (fault_latched_ || stopping_) {
      head.reason = "restart required after fault or shutdown";
      return false;
    }
    if (!lowstate_fresh(f, now)) {
      head.reason = "no fresh lowstate";
      return false;
    }
    for (int i = 0; i < 2; ++i) {
      if (!std::isfinite(f.head_q[i])) {
        head.reason = "non-finite feedback on motor " +
                      std::to_string(kHeadSlots[i]);
        return false;
      }
      if (f.head_error[i]) {
        head.reason = "motor " + std::to_string(kHeadSlots[i]) +
                      " error=" + std::to_string(f.head_error[i]);
        return false;
      }
    }
    if (head.phase != Phase::DISABLED) {
      return true;
    }
    for (int i = 0; i < 2; ++i) {
      head_error_age_[i] = 0.0;
      head_command[i] =
          std::clamp(f.head_q[i], options_.head_lower[i], options_.head_upper[i]);
    }
    head = GroupState{};
    head.phase = Phase::RAMP_IN;
    head.reason = "enabling";
    return true;
  }

  void hold_arm(int side, const std::string& reason) {
    hold_group(sides[side], reason);
  }

  void hold_waist(const std::string& reason) { hold_group(waist, reason); }

  void hold_head(const std::string& reason) { hold_group(head, reason); }

  bool target_arm(
      int side, const std::array<double, 8>& q, bool command_has_gripper, double now) {
    auto& s = sides[side];
    if (s.phase != Phase::HOLD && s.phase != Phase::FOLLOW) {
      return false;
    }
    const bool use_gripper = options_.has_gripper && command_has_gripper;
    for (int j = 0; j < (use_gripper ? 8 : kArmJointsPerSide); ++j) {
      if (!std::isfinite(q[j])) {
        hold_arm(side, "invalid command");
        return false;
      }
    }
    if (s.phase == Phase::HOLD || !s.have_target ||
        now - s.received > options_.command_timeout) {
      s.aligning = true;
    }
    const int dof = joints_per_side();
    for (int j = 0; j < dof; ++j) {
      int i = arm_index(side, j);
      arm_target_[i] = (j == 7 && !use_gripper) ? arm_command[i] : q[j];
    }
    s.have_target = true;
    s.received = now;
    s.phase = Phase::FOLLOW;
    s.reason = "command stream";
    return true;
  }

  bool target_waist(const std::array<double, 2>& q, double now) {
    return target_pair(waist, waist_target_, q, now);
  }

  bool target_head(const std::array<double, 2>& q, double now) {
    if (!options_.has_head) {
      return false;
    }
    return target_pair(head, head_target_, q, now);
  }

  void stop() {
    stopping_ = true;
    for (auto& s : sides) {
      stop_group(s);
    }
    stop_group(waist);
    stop_group(head);
  }

  bool lowcmd_active() const {
    return sides[0].phase != Phase::DISABLED ||
           sides[1].phase != Phase::DISABLED ||
           waist.phase != Phase::DISABLED ||
           head.phase != Phase::DISABLED;
  }

  bool waist_active() const { return waist.phase != Phase::DISABLED; }

  bool faulted() const { return fault_latched_; }

  StepOutput step(const Feedback& f, double now, double dt) {
    dt = std::clamp(dt, 0.0, 0.002);
    StepOutput out{};
    const bool was_lowcmd = lowcmd_active();
    const bool was_waist = waist_active();
    const int dof = joints_per_side();

    std::string fault;
    if (was_lowcmd && !lowstate_fresh(f, now)) {
      fault = "lowstate timeout";
    }
    if (fault.empty() && was_waist && !waist_pitch_fresh(f, now)) {
      fault = "waistpitchstate timeout";
    }
    for (int side = 0; side < 2 && fault.empty(); ++side) {
      if (sides[side].phase != Phase::DISABLED) {
        for (int j = 0; j < dof; ++j) {
          int i = arm_index(side, j);
          if (!std::isfinite(f.q[i])) {
            fault =
                "non-finite feedback on motor " + std::to_string(kMotors[i]);
            break;
          }
          // Dex1 grippers (j == 7) use motorstate for grasp contact status;
          // debounce genuine 7-DoF arm motor faults over kMotorErrorDebounceS.
          if (j < kArmJointsPerSide) {
            if (f.error[i]) {
              motor_error_age_[i] += dt;
              if (motor_error_age_[i] >= kMotorErrorDebounceS) {
                fault = "motor " + std::to_string(kMotors[i]) +
                        " error=" + std::to_string(f.error[i]) +
                        " q=" + std::to_string(f.q[i]);
                break;
              }
            } else {
              motor_error_age_[i] = 0.0;
            }
          }
        }
      }
    }
    if (fault.empty() && waist.phase != Phase::DISABLED) {
      const std::array<double, 2> wq{f.waist_yaw_q, f.waist_pitch_q};
      const std::array<uint32_t, 2> werr{f.waist_yaw_error, f.waist_pitch_error};
      for (int i = 0; i < 2; ++i) {
        const char* name = i == 0 ? "waist_yaw" : "waist_pitch";
        if (!std::isfinite(wq[i])) {
          fault = std::string("non-finite feedback on ") + name;
          break;
        }
        if (werr[i]) {
          waist_error_age_[i] += dt;
          if (waist_error_age_[i] >= kMotorErrorDebounceS) {
            fault = std::string(name) + " error=" + std::to_string(werr[i]) +
                    " q=" + std::to_string(wq[i]);
            break;
          }
        } else {
          waist_error_age_[i] = 0.0;
        }
      }
    }
    if (fault.empty() && options_.has_head && head.phase != Phase::DISABLED) {
      for (int i = 0; i < 2; ++i) {
        if (!std::isfinite(f.head_q[i])) {
          fault = "non-finite feedback on motor " +
                  std::to_string(kHeadSlots[i]);
          break;
        }
        if (f.head_error[i]) {
          head_error_age_[i] += dt;
          if (head_error_age_[i] >= kMotorErrorDebounceS) {
            fault = "motor " + std::to_string(kHeadSlots[i]) +
                    " error=" + std::to_string(f.head_error[i]) +
                    " q=" + std::to_string(f.head_q[i]);
            break;
          }
        } else {
          head_error_age_[i] = 0.0;
        }
      }
    }

    if (!fault.empty()) {
      fault_latched_ = true;
      for (auto& s : sides) {
        latch_fault(s, fault);
      }
      latch_fault(waist, fault);
      latch_fault(head, fault);
    }

    for (int side = 0; side < 2; ++side) {
      auto& s = sides[side];
      if (s.phase == Phase::DISABLED) {
        continue;
      }
      if (s.phase == Phase::RAMP_IN) {
        s.gain = std::min(1.0, s.gain + dt / options_.ramp_seconds);
        if (s.gain >= 1.0) {
          s.phase = Phase::HOLD;
          s.reason = "holding";
        }
      }
      if (s.phase == Phase::FOLLOW) {
        if (!s.have_target || now - s.received > options_.command_timeout) {
          hold_arm(side, "command timeout");
        } else {
          double error = 0.0;
          for (int j = 0; j < dof; ++j) {
            int i = arm_index(side, j);
            double margin =
                j < kArmJointsPerSide ? kArmCommandMarginRad : 0.0;
            double goal = std::clamp(
                arm_target_[i],
                joint_lower(side, j) + margin,
                joint_upper(side, j) - margin);
            double velocity =
                s.aligning ? options_.align_velocity : options_.max_velocity;
            if (j == 7) {
              goal = std::clamp(
                  goal,
                  f.q[i] - options_.gripper_max_tracking_error,
                  f.q[i] + options_.gripper_max_tracking_error);
              velocity = options_.gripper_velocity;
            } else {
              error = std::max(error, std::abs(goal - arm_command[i]));
            }
            arm_command[i] += std::clamp(
                goal - arm_command[i], -velocity * dt, velocity * dt);
          }
          if (error < 0.15) {
            s.aligning = false;
          }
        }
      }
      bool done = advance_release(s, dt);
      for (int j = 0; j < dof; ++j) {
        int i = arm_index(side, j);
        double kp = j < kArmJointsPerSide ? kKp[i] : options_.gripper_kp;
        double kd = j < kArmJointsPerSide ? kKd[i] : options_.gripper_kd;
        double min_fault_kd = j < kArmJointsPerSide ? 1.5 : options_.gripper_kd;
        out.lowcmd[kMotors[i]] = {
            done ? 0 : 1,
            arm_command[i],
            done ? 0.0 : kp * s.gain,
            done ? 0.0
                 : (s.phase == Phase::FAULT || s.phase == Phase::RAMP_OUT
                        ? std::max(min_fault_kd, kd * s.gain)
                        : kd)};
      }
      if (done) {
        s.phase = Phase::DISABLED;
      }
    }

    if (waist.phase != Phase::DISABLED) {
      bool done = step_pair(
          waist,
          waist_command,
          waist_target_,
          options_.waist_lower,
          options_.waist_upper,
          options_.waist_velocity,
          now,
          dt);
      auto make_cmd = [&](int idx) -> MotorCommand {
        if (done) {
          return {0, waist_command[idx], 0.0, 0.0};
        }
        double kd = (waist.phase == Phase::FAULT || waist.phase == Phase::RAMP_OUT)
                        ? std::max(options_.waist_kd[idx] * 0.5,
                                   options_.waist_kd[idx] * waist.gain)
                        : options_.waist_kd[idx];
        return {1, waist_command[idx], options_.waist_kp[idx] * waist.gain, kd};
      };
      out.lowcmd[kWaistYawSlot] = make_cmd(0);
      out.waist_pitch = make_cmd(1);
      if (done) {
        waist.phase = Phase::DISABLED;
      }
    }

    if (options_.has_head && head.phase != Phase::DISABLED) {
      bool done = step_pair(
          head,
          head_command,
          head_target_,
          options_.head_lower,
          options_.head_upper,
          options_.head_velocity,
          now,
          dt);
      for (int i = 0; i < 2; ++i) {
        double kd = (head.phase == Phase::FAULT || head.phase == Phase::RAMP_OUT)
                        ? std::max(1.0, options_.head_kd[i] * head.gain)
                        : options_.head_kd[i];
        out.lowcmd[kHeadSlots[i]] = {
            done ? 0 : 1,
            head_command[i],
            done ? 0.0 : options_.head_kp[i] * head.gain,
            done ? 0.0 : kd};
      }
      if (done) {
        head.phase = Phase::DISABLED;
      }
    }

    out.write_lowcmd = was_lowcmd;
    out.write_waist_pitch = was_waist;
    return out;
  }

  std::array<GroupState, 2> sides{};
  GroupState waist{};
  GroupState head{};
  ArmJoints arm_command{};
  std::array<double, 2> waist_command{};
  std::array<double, 2> head_command{};

 private:
  static void hold_group(GroupState& g, const std::string& reason) {
    g.have_target = false;
    g.aligning = false;
    g.reason = reason;
    if (g.phase == Phase::FOLLOW) {
      g.phase = Phase::HOLD;
    }
  }

  static void stop_group(GroupState& g) {
    if (g.phase != Phase::DISABLED && g.phase != Phase::FAULT) {
      g.phase = Phase::RAMP_OUT;
      g.reason = "shutdown";
      g.have_target = false;
    }
  }

  static void latch_fault(GroupState& g, const std::string& reason) {
    if (g.phase != Phase::DISABLED && g.phase != Phase::FAULT) {
      g.phase = Phase::FAULT;
      g.reason = reason;
      g.fault_age = 0.0;
    }
  }

  bool advance_release(GroupState& g, double dt) const {
    if (g.phase == Phase::RAMP_OUT) {
      g.gain = std::max(0.0, g.gain - dt / options_.ramp_seconds);
    }
    if (g.phase == Phase::FAULT) {
      g.gain = 0.0;
      g.fault_age += dt;
    }
    return (g.phase == Phase::RAMP_OUT && g.gain <= 0.0) ||
           (g.phase == Phase::FAULT && g.fault_age >= 2.0);
  }

  bool target_pair(
      GroupState& g,
      std::array<double, 2>& target_out,
      const std::array<double, 2>& q,
      double now) {
    if (g.phase != Phase::HOLD && g.phase != Phase::FOLLOW) {
      return false;
    }
    if (!std::isfinite(q[0]) || !std::isfinite(q[1])) {
      hold_group(g, "invalid command");
      return false;
    }
    target_out = q;
    g.have_target = true;
    g.received = now;
    g.phase = Phase::FOLLOW;
    g.reason = "command stream";
    return true;
  }

  bool step_pair(
      GroupState& g,
      std::array<double, 2>& cmd,
      const std::array<double, 2>& target,
      const std::array<double, 2>& lower,
      const std::array<double, 2>& upper,
      double velocity,
      double now,
      double dt) const {
    if (g.phase == Phase::RAMP_IN) {
      g.gain = std::min(1.0, g.gain + dt / options_.ramp_seconds);
      if (g.gain >= 1.0) {
        g.phase = Phase::HOLD;
        g.reason = "holding";
      }
    }
    if (g.phase == Phase::FOLLOW) {
      if (!g.have_target || now - g.received > options_.command_timeout) {
        hold_group(g, "command timeout");
      } else {
        for (int i = 0; i < 2; ++i) {
          double goal = std::clamp(target[i], lower[i], upper[i]);
          cmd[i] += std::clamp(goal - cmd[i], -velocity * dt, velocity * dt);
        }
      }
    }
    return advance_release(g, dt);
  }

  Options options_;
  ArmJoints arm_target_{};
  std::array<double, 2> waist_target_{};
  std::array<double, 2> head_target_{};
  bool stopping_ = false;
  std::array<double, kArmGripperJoints> motor_error_age_{};
  std::array<double, 2> waist_error_age_{};
  std::array<double, 2> head_error_age_{};
  bool fault_latched_ = false;
};

// Telescopic lift column controller:
// Unitree's high-speed lift DDS protocol reports measured height (m) in
// Point32.y on rt/hispeed_state and accepts normalized speed [-1, 1] in
// Point32.z on rt/cmd_hispeed. On timeout/stop, emit 3 zero pulses then yield.
class LiftController {
 public:
  explicit LiftController(const Options& options = Options{})
      : options_(options) {
    options_.validate();
  }

  void update_state(double height_m, double now) {
    if (!std::isfinite(height_m)) {
      return;
    }
    if (have_state_ && now > state_received_) {
      double dt = now - state_received_;
      if (dt >= 0.005) {
        velocity_m_s_ = (height_m - height_m_) / dt;
      }
    }
    height_m_ = height_m;
    state_received_ = now;
    have_state_ = true;
  }

  bool command_position(double target_height_m, double now) {
    if (!std::isfinite(target_height_m)) {
      request_stop();
      return false;
    }
    target_height_m_ = std::clamp(
        target_height_m, options_.lift_lower_m, options_.lift_upper_m);
    mode_ = Mode::POSITION;
    cmd_received_ = now;
    stop_pulses_ = 0;
    return true;
  }

  bool command_velocity(double normalized_speed, double now) {
    if (!std::isfinite(normalized_speed)) {
      request_stop();
      return false;
    }
    target_speed_ = std::clamp(
        normalized_speed, -options_.lift_max_speed, options_.lift_max_speed);
    mode_ = Mode::VELOCITY;
    cmd_received_ = now;
    stop_pulses_ = 0;
    return true;
  }

  void stop() { request_stop(); }

  std::optional<double> step(double now) {
    if (mode_ == Mode::IDLE) {
      if (stop_pulses_ > 0) {
        --stop_pulses_;
        return 0.0;
      }
      return std::nullopt;
    }
    if (now - cmd_received_ > options_.command_timeout) {
      request_stop();
      --stop_pulses_;
      return 0.0;
    }
    if (mode_ == Mode::VELOCITY) {
      return target_speed_;
    }
    if (!have_state_ || now - state_received_ > options_.lift_state_timeout) {
      request_stop();
      --stop_pulses_;
      return 0.0;
    }
    double err = target_height_m_ - height_m_;
    if (std::abs(err) <= options_.lift_deadband_m) {
      return 0.0;
    }
    double out = options_.lift_kp * err - options_.lift_kd * velocity_m_s_;
    return std::clamp(out, -options_.lift_max_speed, options_.lift_max_speed);
  }

  bool have_state() const { return have_state_; }
  double height_m() const { return height_m_; }
  double velocity_m_s() const { return velocity_m_s_; }

 private:
  enum class Mode { IDLE, POSITION, VELOCITY };

  void request_stop() {
    if (mode_ != Mode::IDLE) {
      mode_ = Mode::IDLE;
      stop_pulses_ = 3;
    }
  }

  Options options_;
  Mode mode_ = Mode::IDLE;
  bool have_state_ = false;
  double height_m_ = 0.0;
  double velocity_m_s_ = 0.0;
  double state_received_ = 0.0;
  double target_height_m_ = 0.0;
  double target_speed_ = 0.0;
  double cmd_received_ = 0.0;
  int stop_pulses_ = 0;
};

struct ChassisTwist {
  double linear_x = 0.0;
  double linear_y = 0.0;
  double angular_z = 0.0;
};

class ChassisController {
 public:
  explicit ChassisController(const Options& options = Options{})
      : options_(options) {
    options_.validate();
  }

  bool command(double linear_x, double linear_y, double angular_z, double now) {
    if (!std::isfinite(linear_x) || !std::isfinite(linear_y) ||
        !std::isfinite(angular_z)) {
      request_stop();
      return false;
    }
    target_.linear_x = std::clamp(
        linear_x, -options_.chassis_max_linear_m_s, options_.chassis_max_linear_m_s);
    target_.linear_y = std::clamp(
        linear_y, -options_.chassis_max_linear_m_s, options_.chassis_max_linear_m_s);
    target_.angular_z = std::clamp(
        angular_z, -options_.chassis_max_angular_rad_s, options_.chassis_max_angular_rad_s);
    active_ = true;
    received_ = now;
    stop_pulses_ = 0;
    return true;
  }

  void stop() { request_stop(); }

  std::optional<ChassisTwist> step(double now) {
    if (!active_) {
      if (stop_pulses_ > 0) {
        --stop_pulses_;
        return ChassisTwist{};
      }
      return std::nullopt;
    }
    if (now - received_ > options_.command_timeout) {
      request_stop();
      --stop_pulses_;
      return ChassisTwist{};
    }
    return target_;
  }

 private:
  void request_stop() {
    if (active_) {
      active_ = false;
      stop_pulses_ = 3;
    }
  }

  Options options_;
  ChassisTwist target_{};
  bool active_ = false;
  double received_ = 0.0;
  int stop_pulses_ = 0;
};

}  // namespace g1d

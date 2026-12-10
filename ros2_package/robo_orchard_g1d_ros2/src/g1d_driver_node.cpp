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

#include <tf2_ros/transform_broadcaster.h>
#include <unitree/dds_wrapper/common/crc.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <condition_variable>
#include <csignal>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <set>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <thread>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/MotorCmd_.hpp>
#include <unitree/idl/hg/MotorState_.hpp>
#include <unitree/idl/ros2/Odometry_.hpp>
#include <unitree/idl/ros2/Point32_.hpp>
#include <unitree/idl/ros2/Twist_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <vector>

#include "robo_orchard_g1d_ros2/control.hpp"
#include "robo_orchard_g1d_ros2/kinematics.hpp"

namespace {

using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using DdsMotorState = unitree_hg::msg::dds_::MotorState_;
using DdsMotorCmd = unitree_hg::msg::dds_::MotorCmd_;
using DdsOdometry = nav_msgs::msg::dds_::Odometry_;
using DdsPoint32 = geometry_msgs::msg::dds_::Point32_;
using DdsTwist = geometry_msgs::msg::dds_::Twist_;

using JointState = sensor_msgs::msg::JointState;
using Twist = geometry_msgs::msg::Twist;
using Odometry = nav_msgs::msg::Odometry;
using Trigger = std_srvs::srv::Trigger;
using Clock = std::chrono::steady_clock;

std::atomic<bool> g_stop_requested{false};

void on_signal(int) { g_stop_requested.store(true); }

double steady_seconds() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

void validate_unique_names(
    const std::vector<std::string>& names, std::size_t expected, const char* label) {
  if (names.size() != expected ||
      std::set<std::string>(names.begin(), names.end()).size() != expected ||
      std::any_of(names.begin(), names.end(), [](const auto& s) { return s.empty(); })) {
    throw std::invalid_argument(
        std::string(label) + " requires unique nonempty joint names");
  }
}

void load_pair_param(
    rclcpp::Node& node,
    const char* name,
    std::array<double, 2>& target) {
  auto values = node.declare_parameter<std::vector<double>>(
      name, {target[0], target[1]});
  if (values.size() != 2) {
    throw std::invalid_argument(std::string(name) + " requires exactly two values");
  }
  target[0] = values[0];
  target[1] = values[1];
}

std::optional<std::array<double, 2>> parse_pair_reset_target(
    const std::vector<double>& values,
    const std::array<double, 2>& lower,
    const std::array<double, 2>& upper,
    const std::string& label,
    std::string* reason = nullptr) {
  if (values.size() != 2) {
    if (reason != nullptr) {
      *reason = label + " requires exactly two values";
    }
    return std::nullopt;
  }
  std::array<double, 2> parsed{};
  for (std::size_t i = 0; i < 2; ++i) {
    if (!std::isfinite(values[i]) || values[i] < lower[i] || values[i] > upper[i]) {
      if (reason != nullptr) {
        *reason = label + " must be finite and within configured joint bounds";
      }
      return std::nullopt;
    }
    parsed[i] = values[i];
  }
  return parsed;
}

std::optional<std::array<double, 8>> parse_arm_reset_target(
    const g1d::Controller& control,
    int side,
    std::size_t expected_arm_joints,
    const std::vector<double>& values,
    const std::string& label,
    std::string* reason = nullptr) {
  if (values.size() != expected_arm_joints) {
    if (reason != nullptr) {
      *reason = label + " size must match configured arm joints";
    }
    return std::nullopt;
  }
  std::array<double, 8> parsed{};
  for (std::size_t j = 0; j < expected_arm_joints; ++j) {
    int jj = static_cast<int>(j);
    double margin = jj < g1d::kArmJointsPerSide ? g1d::kArmCommandMarginRad : 0.0;
    double lower = control.joint_lower(side, jj) + margin;
    double upper = control.joint_upper(side, jj) - margin;
    if (!std::isfinite(values[j]) || values[j] < lower || values[j] > upper) {
      if (reason != nullptr) {
        *reason = label + " must be finite and within joint bounds";
      }
      return std::nullopt;
    }
    parsed[j] = values[j];
  }
  return parsed;
}

struct ResetExecution {
  bool finished = false;
  bool success = false;
  double deadline = 0.0;
  std::string message;
};

}  // namespace

class G1dDriver : public rclcpp::Node {
 public:
  G1dDriver() : Node("g1d_driver") {
    interface_ = declare_parameter<std::string>("interface", "");
    int domain = declare_parameter<int>("sdk_domain_id", 0);
    if (interface_.empty() || domain < 0 || domain > 232) {
      throw std::invalid_argument("interface and valid sdk_domain_id required");
    }

    options_.has_gripper = declare_parameter<bool>("has_gripper", true);
    options_.has_head = declare_parameter<bool>("has_head", true);
    release_motion_mode_ = declare_parameter<bool>("release_motion_mode", false);

    options_.max_velocity = declare_parameter("max_velocity_rad_s", 2.0);
    options_.align_velocity = declare_parameter("align_velocity_rad_s", 0.5);
    options_.gripper_velocity = declare_parameter("gripper_velocity_rad_s", 20.0);
    options_.gripper_max_tracking_error =
        declare_parameter("gripper_max_tracking_error_rad", 0.45);
    options_.gripper_kp = declare_parameter("gripper_kp", 5.0);
    options_.gripper_kd = declare_parameter("gripper_kd", 0.05);
    load_pair_param(*this, "gripper_lower_rad", options_.gripper_lower);
    load_pair_param(*this, "gripper_upper_rad", options_.gripper_upper);
    options_.ramp_seconds = declare_parameter("ramp_seconds", 2.0);
    options_.state_timeout = declare_parameter("state_timeout_s", 0.1);
    options_.command_timeout = declare_parameter("command_timeout_s", 0.25);

    reset_goal_tolerance_rad_ = declare_parameter("reset_goal_tolerance_rad", 0.08);
    reset_gripper_goal_tolerance_rad_ =
        declare_parameter("reset_gripper_goal_tolerance_rad", 0.15);
    reset_timeout_s_ = declare_parameter("reset_timeout_s", 20.0);
    if (!std::isfinite(reset_goal_tolerance_rad_) || reset_goal_tolerance_rad_ <= 0.0 ||
        reset_goal_tolerance_rad_ > 0.5 ||
        !std::isfinite(reset_gripper_goal_tolerance_rad_) ||
        reset_gripper_goal_tolerance_rad_ <= 0.0 ||
        reset_gripper_goal_tolerance_rad_ > 1.0 ||
        !std::isfinite(reset_timeout_s_) || reset_timeout_s_ <= 0.0 ||
        reset_timeout_s_ > 60.0) {
      throw std::invalid_argument("invalid reset tolerance or timeout parameters");
    }

    load_pair_param(*this, "waist_lower_rad", options_.waist_lower);
    load_pair_param(*this, "waist_upper_rad", options_.waist_upper);
    load_pair_param(*this, "waist_kp", options_.waist_kp);
    load_pair_param(*this, "waist_kd", options_.waist_kd);
    options_.waist_velocity = declare_parameter("waist_velocity_rad_s", 0.2);

    load_pair_param(*this, "head_lower_rad", options_.head_lower);
    load_pair_param(*this, "head_upper_rad", options_.head_upper);
    load_pair_param(*this, "head_kp", options_.head_kp);
    load_pair_param(*this, "head_kd", options_.head_kd);
    options_.head_velocity = declare_parameter("head_velocity_rad_s", 0.5);

    options_.lift_lower_m = declare_parameter("lift_lower_m", 0.0);
    options_.lift_upper_m = declare_parameter("lift_upper_m", 0.42);
    options_.lift_kp = declare_parameter("lift_kp", 12.0);
    options_.lift_kd = declare_parameter("lift_kd", 0.2);
    options_.lift_deadband_m = declare_parameter("lift_deadband_m", 0.003);
    options_.lift_max_speed = declare_parameter("lift_max_speed", 0.8);
    options_.lift_state_timeout = declare_parameter("lift_state_timeout_s", 0.25);
    options_.chassis_max_linear_m_s =
        declare_parameter("chassis_max_linear_m_s", 0.5);
    options_.chassis_max_angular_rad_s =
        declare_parameter("chassis_max_angular_rad_s", 0.8);

    control_ = std::make_unique<g1d::Controller>(options_);
    lift_control_ = std::make_unique<g1d::LiftController>(options_);
    chassis_control_ = std::make_unique<g1d::ChassisController>(options_);
    reset_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    const std::array<std::string, 7> axes{
        "shoulder_pitch",
        "shoulder_roll",
        "shoulder_yaw",
        "elbow",
        "wrist_roll",
        "wrist_pitch",
        "wrist_yaw"};

    auto enabled_side = declare_parameter<std::string>("enabled_side", "both");
    if (enabled_side != "both" && enabled_side != "left" && enabled_side != "right") {
      throw std::invalid_argument("enabled_side must be left, right or both");
    }

    const std::size_t expected_arm_joints =
        static_cast<std::size_t>(control_->joints_per_side());
    std::array<std::string, 2> tips;
    for (int side = 0; side < 2; ++side) {
      std::string label = side == 0 ? "left" : "right";
      allowed_arms_[side] = enabled_side == "both" || enabled_side == label;
      std::vector<std::string> defaults;
      for (const auto& axis : axes) {
        defaults.push_back(label + "_" + axis + "_joint");
      }
      if (options_.has_gripper) {
        defaults.push_back(label + "_gripper_joint");
      }
      arm_names_[side] = declare_parameter<std::vector<std::string>>(
          label + "_joint_names", defaults);
      validate_unique_names(
          arm_names_[side], expected_arm_joints, (label + "_joint_names").c_str());

      std::vector<double> default_reset(g1d::kArmJointsPerSide, 0.0);
      if (options_.has_gripper) {
        default_reset.push_back(options_.gripper_upper[side]);
      }
      auto reset_vec = declare_parameter<std::vector<double>>(
          label + "_reset_joint_position", default_reset);
      std::string arm_reset_error;
      const auto parsed_arm_reset = parse_arm_reset_target(
          *control_,
          side,
          expected_arm_joints,
          reset_vec,
          label + "_reset_joint_position",
          &arm_reset_error);
      if (!parsed_arm_reset.has_value()) {
        throw std::invalid_argument(arm_reset_error);
      }
      arm_reset_targets_[side] = *parsed_arm_reset;

      tips[side] = declare_parameter<std::string>(
          label + "_ee_frame", label + "_wrist_yaw_link");
      std::string root = "/robot/" + label;
      arm_state_pubs_[side] = create_publisher<JointState>(root + "/joint_state", 10);
      arm_pose_pubs_[side] =
          create_publisher<geometry_msgs::msg::PoseStamped>(root + "/ee_pose", 10);
      arm_cmd_subs_[side] = create_subscription<JointState>(
          root + "/joint_cmd",
          rclcpp::QoS(1),
          [this, side](JointState::ConstSharedPtr m) { on_arm_command(side, *m); });
      arm_enable_srvs_[side] = create_service<Trigger>(
          root + "/enable_ctrl",
          [this, side](
              const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
            if (!allowed_arms_[side]) {
              res->success = false;
              res->message = "side excluded by enabled_side";
              return;
            }
            if (!ensure_motor_bus_checked(res->message)) {
              res->success = false;
              return;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            res->success = control_->enable_arm(side, feedback_, steady_seconds());
            res->message = control_->sides[side].reason;
          });
      arm_reset_srvs_[side] = create_service<Trigger>(
          root + "/reset_ctrl",
          [this, side](
              const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
            execute_arm_reset(side, *res);
          },
          rmw_qos_profile_services_default,
          reset_callback_group_);
    }

    waist_names_ = declare_parameter<std::vector<std::string>>(
        "waist_joint_names", {"waist_yaw_joint", "waist_pitch_joint"});
    validate_unique_names(waist_names_, 2, "waist_joint_names");
    {
      auto waist_reset_vec = declare_parameter<std::vector<double>>(
          "waist_reset_joint_position",
          {waist_reset_target_[0], waist_reset_target_[1]});
      std::string waist_reset_error;
      const auto parsed_waist_reset = parse_pair_reset_target(
          waist_reset_vec,
          options_.waist_lower,
          options_.waist_upper,
          "waist_reset_joint_position",
          &waist_reset_error);
      if (!parsed_waist_reset.has_value()) {
        throw std::invalid_argument(waist_reset_error);
      }
      waist_reset_target_ = *parsed_waist_reset;
    }
    waist_state_pub_ = create_publisher<JointState>("/robot/waist/joint_state", 10);
    waist_cmd_sub_ = create_subscription<JointState>(
        "/robot/waist/joint_cmd",
        rclcpp::QoS(1),
        [this](JointState::ConstSharedPtr m) { on_waist_command(*m); });
    waist_enable_srv_ = create_service<Trigger>(
        "/robot/waist/enable_ctrl",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
          if (!ensure_motor_bus_checked(res->message)) {
            res->success = false;
            return;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          res->success = control_->enable_waist(feedback_, steady_seconds());
          res->message = control_->waist.reason;
        });
    waist_reset_srv_ = create_service<Trigger>(
        "/robot/waist/reset_ctrl",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
          execute_waist_reset(*res);
        },
        rmw_qos_profile_services_default,
        reset_callback_group_);

    head_names_ = declare_parameter<std::vector<std::string>>(
        "head_joint_names", {"neck_pitch_joint", "neck_yaw_joint"});
    auto head_reset_vec = declare_parameter<std::vector<double>>(
        "head_reset_joint_position",
        {head_reset_target_[0], head_reset_target_[1]});
    if (options_.has_head) {
      validate_unique_names(head_names_, 2, "head_joint_names");
      std::string head_reset_error;
      const auto parsed_head_reset = parse_pair_reset_target(
          head_reset_vec,
          options_.head_lower,
          options_.head_upper,
          "head_reset_joint_position",
          &head_reset_error);
      if (!parsed_head_reset.has_value()) {
        throw std::invalid_argument(head_reset_error);
      }
      head_reset_target_ = *parsed_head_reset;
      head_state_pub_ = create_publisher<JointState>("/robot/head/joint_state", 10);
      head_cmd_sub_ = create_subscription<JointState>(
          "/robot/head/joint_cmd",
          rclcpp::QoS(1),
          [this](JointState::ConstSharedPtr m) { on_head_command(*m); });
      head_enable_srv_ = create_service<Trigger>(
          "/robot/head/enable_ctrl",
          [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
            if (!ensure_motor_bus_checked(res->message)) {
              res->success = false;
              return;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            res->success = control_->enable_head(feedback_, steady_seconds());
            res->message = control_->head.reason;
          });
      head_reset_srv_ = create_service<Trigger>(
          "/robot/head/reset_ctrl",
          [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
            execute_head_reset(*res);
          },
          rmw_qos_profile_services_default,
          reset_callback_group_);
    }

    lift_joint_name_ = declare_parameter<std::string>("lift_joint_name", "lift_joint");
    if (lift_joint_name_.empty()) {
      throw std::invalid_argument("lift_joint_name must be nonempty");
    }
    lift_state_pub_ = create_publisher<JointState>("/lift/motor_states", 10);
    lift_cmd_sub_ = create_subscription<JointState>(
        "/lift/joint_cmd",
        rclcpp::QoS(1),
        [this](JointState::ConstSharedPtr m) { on_lift_command(*m); });

    odom_pub_ = create_publisher<Odometry>("/chassis/odom", 10);
    chassis_cmd_sub_ = create_subscription<Twist>(
        "/chassis/cmd_vel",
        rclcpp::QoS(1),
        [this](Twist::ConstSharedPtr m) { on_chassis_command(*m); });

    base_frame_ = declare_parameter<std::string>("base_frame", "torso_link");
    auto urdf_file = declare_parameter<std::string>("robot_description_file", "");
    fk_ = std::make_unique<g1d::Kinematics>(urdf_file, base_frame_, tips, arm_names_);
    broadcast_tf_ = declare_parameter("publish_tf", true);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    diagnostics_pub_ =
        create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/robot/g1d/status", 10);

    const auto odom_dds_topic = declare_parameter<std::string>(
        "sdk_odom_topic", "rt/slamware_ros_sdk_server_node/odom");
    const auto chassis_cmd_dds_topic =
        declare_parameter<std::string>("sdk_chassis_cmd_topic", "rt/cmd_vel_no_limit");
    const auto lift_state_dds_topic =
        declare_parameter<std::string>("sdk_lift_state_topic", "rt/hispeed_state");
    const auto lift_cmd_dds_topic =
        declare_parameter<std::string>("sdk_lift_cmd_topic", "rt/cmd_hispeed");
    const auto waist_pitch_state_dds_topic = declare_parameter<std::string>(
        "sdk_waist_pitch_state_topic", "rt/waistpitchstate");
    waist_pitch_cmd_dds_topic_ = declare_parameter<std::string>(
        "sdk_waist_pitch_cmd_topic", "rt/waistpitchcmd");

    const auto auto_enable_side =
        declare_parameter<std::string>("auto_enable_side", "both");
    if (auto_enable_side != "none" && auto_enable_side != "both" &&
        auto_enable_side != "left" && auto_enable_side != "right") {
      throw std::invalid_argument("auto_enable_side must be none, left, right or both");
    }
    const bool auto_enable_waist = declare_parameter<bool>("auto_enable_waist", false);
    const bool auto_enable_head = declare_parameter<bool>("auto_enable_head", false);
    if (auto_enable_head && !options_.has_head) {
      throw std::invalid_argument("auto_enable_head requires has_head:=true");
    }

    unitree::robot::ChannelFactory::Instance()->Init(domain, interface_);

    lowstate_sub_ =
        std::make_unique<unitree::robot::ChannelSubscriber<LowState>>("rt/lowstate");
    lowstate_sub_->InitChannel(
        [this](const void* raw) { on_lowstate(*static_cast<const LowState*>(raw)); }, 1);

    waist_pitch_sub_ = std::make_unique<unitree::robot::ChannelSubscriber<DdsMotorState>>(
        waist_pitch_state_dds_topic);
    waist_pitch_sub_->InitChannel(
        [this](const void* raw) {
          on_waist_pitch_state(*static_cast<const DdsMotorState*>(raw));
        },
        1);

    odom_sub_ =
        std::make_unique<unitree::robot::ChannelSubscriber<DdsOdometry>>(odom_dds_topic);
    odom_sub_->InitChannel(
        [this](const void* raw) { on_dds_odom(*static_cast<const DdsOdometry*>(raw)); },
        10);

    lift_state_sub_ = std::make_unique<unitree::robot::ChannelSubscriber<DdsPoint32>>(
        lift_state_dds_topic);
    lift_state_sub_->InitChannel(
        [this](const void* raw) {
          on_dds_lift_state(*static_cast<const DdsPoint32*>(raw));
        },
        10);

    if (release_motion_mode_ && !release_builtin_motion_mode()) {
      close_subscribers();
      throw std::runtime_error("refusing startup: failed to release built-in motion mode");
    }

    if (!bus_clear()) {
      close_subscribers();
      throw std::runtime_error(
          "refusing startup: foreign rt/lowcmd, rt/arm_sdk or rt/waistpitchcmd "
          "publisher (or shutdown requested)");
    }
    ever_enabled_ = true;

    const bool want_auto =
        auto_enable_side != "none" || auto_enable_waist || auto_enable_head;
    if (want_auto && !wait_for_initial_feedback(auto_enable_waist)) {
      close_subscribers();
      throw std::runtime_error(
          "auto enable refused: timed out waiting for initial robot feedback");
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      double now_s = steady_seconds();
      for (int side = 0; side < 2; ++side) {
        std::string label = side == 0 ? "left" : "right";
        if (auto_enable_side == "both" || auto_enable_side == label) {
          if (!allowed_arms_[side] || !control_->enable_arm(side, feedback_, now_s)) {
            close_subscribers();
            throw std::runtime_error(
                "auto enable refused for " + label + ": " +
                control_->sides[side].reason);
          }
        }
      }
      if (auto_enable_waist && !control_->enable_waist(feedback_, now_s)) {
        close_subscribers();
        throw std::runtime_error(
            "auto enable refused for waist: " + control_->waist.reason);
      }
      if (auto_enable_head && !control_->enable_head(feedback_, now_s)) {
        close_subscribers();
        throw std::runtime_error(
            "auto enable refused for head: " + control_->head.reason);
      }
    }

    lowcmd_pub_ =
        std::make_unique<unitree::robot::ChannelPublisher<LowCmd>>("rt/lowcmd");
    lowcmd_pub_->InitChannel();
    waist_pitch_pub_ = std::make_unique<unitree::robot::ChannelPublisher<DdsMotorCmd>>(
        waist_pitch_cmd_dds_topic_);
    waist_pitch_pub_->InitChannel();
    chassis_cmd_pub_ = std::make_unique<unitree::robot::ChannelPublisher<DdsTwist>>(
        chassis_cmd_dds_topic);
    chassis_cmd_pub_->InitChannel();
    lift_cmd_pub_ = std::make_unique<unitree::robot::ChannelPublisher<DdsPoint32>>(
        lift_cmd_dds_topic);
    lift_cmd_pub_->InitChannel();

    parameter_callback_handle_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
          return on_set_parameters(parameters);
        });

    state_timer_ =
        create_wall_timer(std::chrono::milliseconds(10), [this] { publish_state(); });
    mobile_timer_ =
        create_wall_timer(std::chrono::milliseconds(20), [this] { step_mobile(); });
    diagnostic_timer_ = create_wall_timer(
        std::chrono::milliseconds(100), [this] { publish_diagnostics(); });

    thread_ = std::thread([this] { run_motor_loop(); });
    RCLCPP_INFO(
        get_logger(),
        "G1-D driver started on interface=%s sdk_domain_id=%d auto_enable_side=%s "
        "has_gripper=%d has_head=%d",
        interface_.c_str(),
        domain,
        auto_enable_side.c_str(),
        static_cast<int>(options_.has_gripper),
        static_cast<int>(options_.has_head));
  }

  ~G1dDriver() override { release(); }

  void release() {
    if (released_.exchange(true)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mobile_mutex_);
      lift_control_->stop();
      chassis_control_->stop();
    }
    step_mobile();
    stop_.store(true);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      abort_all_resets_unlocked("reset interrupted by shutdown");
    }
    if (thread_.joinable()) {
      thread_.join();
    }
    close_subscribers();
  }

 private:
  rcl_interfaces::msg::SetParametersResult on_set_parameters(
      const std::vector<rclcpp::Parameter>& parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = false;

    const std::size_t expected_arm_joints =
        static_cast<std::size_t>(control_->joints_per_side());
    std::array<std::optional<std::array<double, 8>>, 2> staged_arms{};
    std::optional<std::array<double, 2>> staged_waist;
    std::optional<std::array<double, 2>> staged_head;

    for (const auto& parameter : parameters) {
      const auto& name = parameter.get_name();
      if (name == "left_reset_joint_position" ||
          name == "right_reset_joint_position") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
          result.reason = name + " must be a double array";
          return result;
        }
        const int side = name == "left_reset_joint_position" ? 0 : 1;
        staged_arms[side] = parse_arm_reset_target(
            *control_,
            side,
            expected_arm_joints,
            parameter.as_double_array(),
            name,
            &result.reason);
        if (!staged_arms[side].has_value()) {
          return result;
        }
      } else if (name == "waist_reset_joint_position") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
          result.reason = name + " must be a double array";
          return result;
        }
        staged_waist = parse_pair_reset_target(
            parameter.as_double_array(),
            options_.waist_lower,
            options_.waist_upper,
            name,
            &result.reason);
        if (!staged_waist.has_value()) {
          return result;
        }
      } else if (name == "head_reset_joint_position") {
        if (!options_.has_head) {
          result.reason = "head is disabled (has_head=false)";
          return result;
        }
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
          result.reason = name + " must be a double array";
          return result;
        }
        staged_head = parse_pair_reset_target(
            parameter.as_double_array(),
            options_.head_lower,
            options_.head_upper,
            name,
            &result.reason);
        if (!staged_head.has_value()) {
          return result;
        }
      } else {
        result.reason = "Only *_reset_joint_position parameters can be updated at runtime";
        return result;
      }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    for (int side = 0; side < 2; ++side) {
      if (staged_arms[side].has_value() && arm_resets_[side] != nullptr) {
        const std::string label = side == 0 ? "left" : "right";
        result.reason = "Cannot update " + label +
                        "_reset_joint_position while " + label +
                        " arm reset is in progress";
        return result;
      }
    }
    if (staged_waist.has_value() && waist_reset_ != nullptr) {
      result.reason =
          "Cannot update waist_reset_joint_position while waist reset is in progress";
      return result;
    }
    if (staged_head.has_value() && head_reset_ != nullptr) {
      result.reason =
          "Cannot update head_reset_joint_position while head reset is in progress";
      return result;
    }

    for (int side = 0; side < 2; ++side) {
      if (staged_arms[side].has_value()) {
        arm_reset_targets_[side] = *staged_arms[side];
      }
    }
    if (staged_waist.has_value()) {
      waist_reset_target_ = *staged_waist;
    }
    if (staged_head.has_value()) {
      head_reset_target_ = *staged_head;
    }
    result.successful = true;
    return result;
  }

  void close_subscribers() {
    if (lowstate_sub_) lowstate_sub_->CloseChannel();
    if (waist_pitch_sub_) waist_pitch_sub_->CloseChannel();
    if (odom_sub_) odom_sub_->CloseChannel();
    if (lift_state_sub_) lift_state_sub_->CloseChannel();
  }

  void finish_reset_unlocked(
      std::shared_ptr<ResetExecution>& slot,
      const std::shared_ptr<ResetExecution>& reset,
      bool success,
      const std::string& message) {
    if (!reset || reset->finished) {
      return;
    }
    reset->finished = true;
    reset->success = success;
    reset->message = message;
    if (slot == reset) {
      slot.reset();
    }
    reset_cv_.notify_all();
  }

  void abort_all_resets_unlocked(const std::string& reason) {
    for (int side = 0; side < 2; ++side) {
      if (arm_resets_[side]) {
        auto r = arm_resets_[side];
        finish_reset_unlocked(arm_resets_[side], r, false, reason);
      }
    }
    if (waist_reset_) {
      auto r = waist_reset_;
      finish_reset_unlocked(waist_reset_, r, false, reason);
    }
    if (head_reset_) {
      auto r = head_reset_;
      finish_reset_unlocked(head_reset_, r, false, reason);
    }
  }

  void wait_for_reset(
      std::unique_lock<std::mutex>& lock,
      std::shared_ptr<ResetExecution>& slot,
      const std::shared_ptr<ResetExecution>& reset,
      Trigger::Response& res) {
    while (!reset->finished && rclcpp::ok() && !g_stop_requested.load() &&
           !stop_.load()) {
      reset_cv_.wait_for(lock, std::chrono::milliseconds(50));
    }
    if (!reset->finished) {
      finish_reset_unlocked(slot, reset, false, "reset interrupted by shutdown");
    }
    res.success = reset->success;
    res.message = reset->message;
  }

  void start_group_reset(
      std::unique_lock<std::mutex>& lock,
      std::shared_ptr<ResetExecution>& slot,
      const g1d::GroupState& group,
      const std::string& group_label,
      bool feedback_fresh,
      const char* stale_message,
      const std::function<void(double)>& issue_reset_target,
      Trigger::Response& res) {
    if (slot) {
      res.success = false;
      res.message = group_label + " reset already in progress";
      return;
    }
    if (control_->faulted() ||
        (group.phase != g1d::Phase::HOLD && group.phase != g1d::Phase::FOLLOW)) {
      res.success = false;
      res.message = group_label + " must be in HOLD or FOLLOW phase to reset";
      return;
    }
    double now_s = steady_seconds();
    if (!feedback_fresh) {
      res.success = false;
      res.message = stale_message;
      return;
    }
    auto reset = std::make_shared<ResetExecution>();
    reset->deadline = now_s + reset_timeout_s_;
    slot = reset;
    issue_reset_target(now_s);
    wait_for_reset(lock, slot, reset, res);
  }

  void poll_group_reset_unlocked(
      std::shared_ptr<ResetExecution>& slot,
      const g1d::GroupState& group,
      const std::string& group_label,
      double now_s,
      const std::function<void(const std::string&)>& hold_fn,
      const std::function<bool(double)>& step_and_check_arrived) {
    auto reset = slot;
    if (!reset) {
      return;
    }
    if (control_->faulted() ||
        (group.phase != g1d::Phase::HOLD && group.phase != g1d::Phase::FOLLOW)) {
      finish_reset_unlocked(
          slot, reset, false, group_label + " reset aborted by fault");
      return;
    }
    if (now_s >= reset->deadline) {
      hold_fn("reset timeout");
      finish_reset_unlocked(slot, reset, false, group_label + " reset timed out");
      return;
    }
    if (step_and_check_arrived(now_s)) {
      hold_fn("reset complete");
      finish_reset_unlocked(slot, reset, true, group_label + " reset complete");
    }
  }

  void execute_arm_reset(int side, Trigger::Response& res) {
    const std::string label = std::string(side == 0 ? "left" : "right") + " arm";
    std::unique_lock<std::mutex> lock(mutex_);
    if (!allowed_arms_[side]) {
      res.success = false;
      res.message = "side excluded by enabled_side";
      return;
    }
    double now_s = steady_seconds();
    start_group_reset(
        lock,
        arm_resets_[side],
        control_->sides[side],
        label,
        control_->lowstate_fresh(feedback_, now_s),
        "no fresh lowstate",
        [this, side](double t) {
          control_->hold_arm(side, "resetting");
          control_->target_arm(
              side, arm_reset_targets_[side], options_.has_gripper, t);
        },
        res);
  }

  void execute_waist_reset(Trigger::Response& res) {
    std::unique_lock<std::mutex> lock(mutex_);
    double now_s = steady_seconds();
    start_group_reset(
        lock,
        waist_reset_,
        control_->waist,
        "waist",
        control_->lowstate_fresh(feedback_, now_s) &&
            control_->waist_pitch_fresh(feedback_, now_s),
        "no fresh waist feedback",
        [this](double t) {
          control_->hold_waist("resetting");
          control_->target_waist(waist_reset_target_, t);
        },
        res);
  }

  void execute_head_reset(Trigger::Response& res) {
    std::unique_lock<std::mutex> lock(mutex_);
    double now_s = steady_seconds();
    start_group_reset(
        lock,
        head_reset_,
        control_->head,
        "head",
        control_->lowstate_fresh(feedback_, now_s),
        "no fresh lowstate",
        [this](double t) {
          control_->hold_head("resetting");
          control_->target_head(head_reset_target_, t);
        },
        res);
  }

  void advance_resets_unlocked(double now_s) {
    const int dof = control_->joints_per_side();
    for (int side = 0; side < 2; ++side) {
      const std::string label = std::string(side == 0 ? "left" : "right") + " arm";
      poll_group_reset_unlocked(
          arm_resets_[side],
          control_->sides[side],
          label,
          now_s,
          [this, side](const std::string& reason) { control_->hold_arm(side, reason); },
          [this, side, dof](double t) {
            control_->target_arm(
                side, arm_reset_targets_[side], options_.has_gripper, t);
            for (int j = 0; j < dof; ++j) {
              int i = g1d::arm_index(side, j);
              double tol = j < g1d::kArmJointsPerSide
                               ? reset_goal_tolerance_rad_
                               : reset_gripper_goal_tolerance_rad_;
              double target = arm_reset_targets_[side][j];
              if (std::abs(control_->arm_command[i] - target) > 1e-4 ||
                  std::abs(feedback_.q[i] - target) > tol) {
                return false;
              }
            }
            return true;
          });
    }

    poll_group_reset_unlocked(
        waist_reset_,
        control_->waist,
        "waist",
        now_s,
        [this](const std::string& reason) { control_->hold_waist(reason); },
        [this](double t) {
          control_->target_waist(waist_reset_target_, t);
          const std::array<double, 2> q{
              feedback_.waist_yaw_q, feedback_.waist_pitch_q};
          for (int i = 0; i < 2; ++i) {
            if (std::abs(control_->waist_command[i] - waist_reset_target_[i]) >
                    1e-4 ||
                std::abs(q[i] - waist_reset_target_[i]) >
                    reset_goal_tolerance_rad_) {
              return false;
            }
          }
          return true;
        });

    poll_group_reset_unlocked(
        head_reset_,
        control_->head,
        "head",
        now_s,
        [this](const std::string& reason) { control_->hold_head(reason); },
        [this](double t) {
          control_->target_head(head_reset_target_, t);
          for (int i = 0; i < 2; ++i) {
            if (std::abs(control_->head_command[i] - head_reset_target_[i]) >
                    1e-4 ||
                std::abs(feedback_.head_q[i] - head_reset_target_[i]) >
                    reset_goal_tolerance_rad_) {
              return false;
            }
          }
          return true;
        });
  }

  bool release_builtin_motion_mode() {
    unitree::robot::b2::MotionSwitcherClient switcher;
    switcher.SetTimeout(2.0f);
    switcher.Init();
    for (int attempt = 0; attempt < 5 && !g_stop_requested.load(); ++attempt) {
      std::string form;
      std::string name;
      int32_t rc = switcher.CheckMode(form, name);
      if (rc != 0) {
        RCLCPP_WARN(
            get_logger(), "MotionSwitcher CheckMode returned %d", static_cast<int>(rc));
        return false;
      }
      if (name.empty()) {
        RCLCPP_INFO(get_logger(), "Built-in motion mode is released.");
        return true;
      }
      RCLCPP_INFO(
          get_logger(),
          "Releasing built-in motion mode '%s' (attempt %d)...",
          name.c_str(),
          attempt + 1);
      rc = switcher.ReleaseMode();
      if (rc != 0) {
        RCLCPP_WARN(
            get_logger(),
            "MotionSwitcher ReleaseMode returned %d",
            static_cast<int>(rc));
      }
      for (int i = 0; i < 20 && !g_stop_requested.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
    return false;
  }

  bool bus_clear() {
    auto foreign = std::make_shared<std::atomic<uint64_t>>(0);
    auto lowcmd =
        std::make_unique<unitree::robot::ChannelSubscriber<LowCmd>>("rt/lowcmd");
    auto armsdk =
        std::make_unique<unitree::robot::ChannelSubscriber<LowCmd>>("rt/arm_sdk");
    auto waistcmd = std::make_unique<unitree::robot::ChannelSubscriber<DdsMotorCmd>>(
        waist_pitch_cmd_dds_topic_);
    lowcmd->InitChannel([foreign](const void*) { ++(*foreign); }, 1);
    armsdk->InitChannel([foreign](const void*) { ++(*foreign); }, 1);
    waistcmd->InitChannel([foreign](const void*) { ++(*foreign); }, 1);
    for (int i = 0; i < 30 && !g_stop_requested.load(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    lowcmd->CloseChannel();
    armsdk->CloseChannel();
    waistcmd->CloseChannel();
    return foreign->load() == 0 && !g_stop_requested.load();
  }

  bool ensure_motor_bus_checked(std::string& message) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (ever_enabled_) {
        return true;
      }
    }
    if (release_motion_mode_ && !release_builtin_motion_mode()) {
      message = "failed to release built-in motion mode";
      return false;
    }
    if (!bus_clear()) {
      message = "foreign command publisher or shutdown requested";
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    ever_enabled_ = true;
    return true;
  }

  bool wait_for_initial_feedback(bool require_waist_pitch) {
    for (int i = 0; i < 40 && !g_stop_requested.load(); ++i) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        double now_s = steady_seconds();
        if (control_->lowstate_fresh(feedback_, now_s) &&
            (!require_waist_pitch || control_->waist_pitch_fresh(feedback_, now_s))) {
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
  }

  void on_lowstate(const LowState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (crc32_core(
            reinterpret_cast<uint32_t*>(const_cast<LowState*>(&state)),
            (sizeof(LowState) >> 2) - 1) != state.crc()) {
      ++feedback_.crc_errors;
      return;
    }
    auto f = feedback_;
    const int arm_slots =
        options_.has_gripper ? g1d::kArmGripperJoints : g1d::kArmOnlyJoints;
    for (int j = 0; j < arm_slots; ++j) {
      const auto& m = state.motor_state()[g1d::kMotors[j]];
      if (!std::isfinite(m.q()) || !std::isfinite(m.dq()) ||
          !std::isfinite(m.tau_est())) {
        ++feedback_.invalid_states;
        return;
      }
      f.q[j] = m.q();
      f.dq[j] = m.dq();
      f.effort[j] = m.tau_est();
      f.error[j] = m.motorstate();
      f.temperature[j] = m.temperature();
    }
    if (options_.has_head) {
      for (int h = 0; h < 2; ++h) {
        const auto& m = state.motor_state()[g1d::kHeadSlots[h]];
        if (!std::isfinite(m.q()) || !std::isfinite(m.dq()) ||
            !std::isfinite(m.tau_est())) {
          ++feedback_.invalid_states;
          return;
        }
        f.head_q[h] = m.q();
        f.head_dq[h] = m.dq();
        f.head_effort[h] = m.tau_est();
        f.head_error[h] = m.motorstate();
        f.head_temperature[h] = m.temperature();
      }
    }
    const auto& wy = state.motor_state()[g1d::kWaistYawSlot];
    if (!std::isfinite(wy.q()) || !std::isfinite(wy.dq()) ||
        !std::isfinite(wy.tau_est())) {
      ++feedback_.invalid_states;
      return;
    }
    f.waist_yaw_q = wy.q();
    f.waist_yaw_dq = wy.dq();
    f.waist_yaw_effort = wy.tau_est();
    f.waist_yaw_error = wy.motorstate();
    f.waist_yaw_temperature = wy.temperature();

    f.lowstate_received = steady_seconds();
    f.have_lowstate = true;
    f.mode_machine = state.mode_machine();
    f.tick = state.tick();
    feedback_ = f;
    feedback_stamp_ = now();
    ++feedback_sequence_;
  }

  void on_waist_pitch_state(const DdsMotorState& state) {
    if (!std::isfinite(state.q()) || !std::isfinite(state.dq()) ||
        !std::isfinite(state.tau_est())) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++feedback_.invalid_states;
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    feedback_.waist_pitch_q = state.q();
    feedback_.waist_pitch_dq = state.dq();
    feedback_.waist_pitch_effort = state.tau_est();
    feedback_.waist_pitch_error = state.motorstate();
    feedback_.waist_pitch_temperature = state.temperature();
    feedback_.waist_pitch_received = steady_seconds();
    feedback_.have_waist_pitch = true;
  }

  void on_dds_odom(const DdsOdometry& dds) {
    Odometry out;
    out.header.stamp = now();
    out.header.frame_id =
        dds.header().frame_id().empty() ? "odom" : dds.header().frame_id();
    out.child_frame_id =
        dds.child_frame_id().empty() ? "base_link" : dds.child_frame_id();
    out.pose.pose.position.x = dds.pose().pose().position().x();
    out.pose.pose.position.y = dds.pose().pose().position().y();
    out.pose.pose.position.z = dds.pose().pose().position().z();
    out.pose.pose.orientation.x = dds.pose().pose().orientation().x();
    out.pose.pose.orientation.y = dds.pose().pose().orientation().y();
    out.pose.pose.orientation.z = dds.pose().pose().orientation().z();
    out.pose.pose.orientation.w = dds.pose().pose().orientation().w();
    std::copy(
        dds.pose().covariance().begin(),
        dds.pose().covariance().end(),
        out.pose.covariance.begin());
    out.twist.twist.linear.x = dds.twist().twist().linear().x();
    out.twist.twist.linear.y = dds.twist().twist().linear().y();
    out.twist.twist.linear.z = dds.twist().twist().linear().z();
    out.twist.twist.angular.x = dds.twist().twist().angular().x();
    out.twist.twist.angular.y = dds.twist().twist().angular().y();
    out.twist.twist.angular.z = dds.twist().twist().angular().z();
    std::copy(
        dds.twist().covariance().begin(),
        dds.twist().covariance().end(),
        out.twist.covariance.begin());
    odom_pub_->publish(out);
  }

  void on_dds_lift_state(const DdsPoint32& dds) {
    const double height_m = static_cast<double>(dds.y());
    if (!std::isfinite(height_m)) {
      return;
    }
    double vel = 0.0;
    {
      std::lock_guard<std::mutex> lock(mobile_mutex_);
      lift_control_->update_state(height_m, steady_seconds());
      vel = lift_control_->velocity_m_s();
    }
    JointState msg;
    msg.header.stamp = now();
    msg.header.frame_id = base_frame_;
    msg.name = {lift_joint_name_};
    msg.position = {height_m};
    msg.velocity = {vel};
    lift_state_pub_->publish(msg);
  }

  void on_arm_command(int side, const JointState& message) {
    if (!allowed_arms_[side]) {
      return;
    }
    const int dof = control_->joints_per_side();
    std::array<double, 8> values{};
    bool command_has_gripper = false;
    bool valid = message.name.size() == message.position.size() &&
                 std::set<std::string>(message.name.begin(), message.name.end()).size() ==
                     message.name.size();
    for (int j = 0; j < dof && valid; ++j) {
      auto it =
          std::find(message.name.begin(), message.name.end(), arm_names_[side][j]);
      if (it == message.name.end()) {
        if (j < g1d::kArmJointsPerSide) {
          valid = false;
        }
        continue;
      }
      values[j] = message.position[std::distance(message.name.begin(), it)];
      if (j == 7) {
        command_has_gripper = true;
      }
      valid = std::isfinite(values[j]);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (arm_resets_[side]) {
      return;
    }
    if (!valid) {
      control_->hold_arm(side, "invalid joint command");
    } else {
      control_->target_arm(side, values, command_has_gripper, steady_seconds());
    }
  }

  bool extract_pair_command(
      const JointState& message,
      const std::vector<std::string>& expected_names,
      std::array<double, 2>& values) const {
    if (message.name.size() != message.position.size() ||
        std::set<std::string>(message.name.begin(), message.name.end()).size() !=
            message.name.size()) {
      return false;
    }
    for (int i = 0; i < 2; ++i) {
      auto it =
          std::find(message.name.begin(), message.name.end(), expected_names[i]);
      if (it == message.name.end()) {
        return false;
      }
      values[i] = message.position[std::distance(message.name.begin(), it)];
      if (!std::isfinite(values[i])) {
        return false;
      }
    }
    return true;
  }

  void on_waist_command(const JointState& message) {
    std::array<double, 2> values{};
    bool valid = extract_pair_command(message, waist_names_, values);
    std::lock_guard<std::mutex> lock(mutex_);
    if (waist_reset_) {
      return;
    }
    if (!valid) {
      control_->hold_waist("invalid waist command");
    } else {
      control_->target_waist(values, steady_seconds());
    }
  }

  void on_head_command(const JointState& message) {
    std::array<double, 2> values{};
    bool valid = extract_pair_command(message, head_names_, values);
    std::lock_guard<std::mutex> lock(mutex_);
    if (head_reset_) {
      return;
    }
    if (!valid) {
      control_->hold_head("invalid head command");
    } else {
      control_->target_head(values, steady_seconds());
    }
  }

  void on_lift_command(const JointState& message) {
    std::lock_guard<std::mutex> lock(mobile_mutex_);
    double now_s = steady_seconds();
    std::size_t idx = 0;
    if (!message.name.empty()) {
      auto it = std::find(message.name.begin(), message.name.end(), lift_joint_name_);
      if (it == message.name.end()) {
        lift_control_->stop();
        return;
      }
      idx = static_cast<std::size_t>(std::distance(message.name.begin(), it));
    }
    if (idx < message.position.size()) {
      lift_control_->command_position(message.position[idx], now_s);
    } else if (idx < message.velocity.size()) {
      lift_control_->command_velocity(message.velocity[idx], now_s);
    } else {
      lift_control_->stop();
    }
  }

  void on_chassis_command(const Twist& message) {
    std::lock_guard<std::mutex> lock(mobile_mutex_);
    chassis_control_->command(
        message.linear.x, message.linear.y, message.angular.z, steady_seconds());
  }

  void step_mobile() {
    std::optional<double> lift_cmd;
    std::optional<g1d::ChassisTwist> chassis_cmd;
    {
      std::lock_guard<std::mutex> lock(mobile_mutex_);
      double now_s = steady_seconds();
      lift_cmd = lift_control_->step(now_s);
      chassis_cmd = chassis_control_->step(now_s);
    }
    if (lift_cmd.has_value() && lift_cmd_pub_) {
      DdsPoint32 msg(0.0f, 0.0f, static_cast<float>(*lift_cmd));
      lift_cmd_pub_->Write(msg);
    }
    if (chassis_cmd.has_value() && chassis_cmd_pub_) {
      DdsTwist msg;
      msg.linear().x(chassis_cmd->linear_x);
      msg.linear().y(chassis_cmd->linear_y);
      msg.linear().z(0.0);
      msg.angular().x(0.0);
      msg.angular().y(0.0);
      msg.angular().z(chassis_cmd->angular_z);
      chassis_cmd_pub_->Write(msg);
    }
  }

  void run_motor_loop() {
    LowCmd cmd{};
    DdsMotorCmd wp_cmd{};
    auto next = Clock::now();
    bool releasing = false;
    while (true) {
      next += std::chrono::microseconds(2000);
      g1d::StepOutput step_out{};
      uint8_t mode = 0;
      bool done = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        double now_s = steady_seconds();
        if (stop_.load() && !releasing) {
          abort_all_resets_unlocked("reset interrupted by shutdown");
          control_->stop();
          releasing = true;
        } else if (!releasing) {
          advance_resets_unlocked(now_s);
        }
        step_out = control_->step(feedback_, now_s, 0.002);
        if (!releasing && control_->faulted()) {
          abort_all_resets_unlocked("reset aborted by fault");
        }
        mode = feedback_.mode_machine;
        done = releasing && !control_->lowcmd_active();
      }
      if (step_out.write_lowcmd) {
        cmd.mode_pr() = 0;
        cmd.mode_machine() = mode;
        for (int i = 0; i < 35; ++i) {
          auto& m = cmd.motor_cmd()[i];
          m.mode() = static_cast<uint8_t>(step_out.lowcmd[i].mode);
          m.q() = static_cast<float>(step_out.lowcmd[i].q);
          m.dq() = 0.0f;
          m.tau() = 0.0f;
          m.kp() = static_cast<float>(step_out.lowcmd[i].kp);
          m.kd() = static_cast<float>(step_out.lowcmd[i].kd);
        }
        cmd.crc() = crc32_core(
            reinterpret_cast<uint32_t*>(&cmd), (sizeof(LowCmd) >> 2) - 1);
        lowcmd_pub_->Write(cmd);
      }
      if (step_out.write_waist_pitch) {
        wp_cmd.mode(static_cast<uint8_t>(step_out.waist_pitch.mode));
        wp_cmd.q(static_cast<float>(step_out.waist_pitch.q));
        wp_cmd.dq(0.0f);
        wp_cmd.tau(0.0f);
        wp_cmd.kp(static_cast<float>(step_out.waist_pitch.kp));
        wp_cmd.kd(static_cast<float>(step_out.waist_pitch.kd));
        waist_pitch_pub_->Write(wp_cmd);
      }
      if (done) {
        break;
      }
      if (Clock::now() > next + std::chrono::milliseconds(2)) {
        next = Clock::now();
      }
      std::this_thread::sleep_until(next);
    }
  }

  void publish_state() {
    g1d::Feedback f;
    builtin_interfaces::msg::Time stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (feedback_sequence_ == published_sequence_ ||
          !control_->lowstate_fresh(feedback_, steady_seconds())) {
        return;
      }
      f = feedback_;
      stamp = feedback_stamp_;
      published_sequence_ = feedback_sequence_;
    }
    const int dof = control_->joints_per_side();
    for (int side = 0; side < 2; ++side) {
      JointState state;
      state.header.stamp = stamp;
      state.header.frame_id = base_frame_;
      state.name = arm_names_[side];
      for (int j = 0; j < dof; ++j) {
        int i = g1d::arm_index(side, j);
        state.position.push_back(f.q[i]);
        state.velocity.push_back(f.dq[i]);
        state.effort.push_back(f.effort[i]);
      }
      arm_state_pubs_[side]->publish(state);
      arm_pose_pubs_[side]->publish(fk_->pose(side, state.position, stamp));
      if (broadcast_tf_) {
        tf_->sendTransform(fk_->transforms(side, state.position, stamp));
      }
    }

    if (options_.has_head && head_state_pub_) {
      JointState head;
      head.header.stamp = stamp;
      head.header.frame_id = base_frame_;
      head.name = head_names_;
      head.position.assign(f.head_q.begin(), f.head_q.end());
      head.velocity.assign(f.head_dq.begin(), f.head_dq.end());
      head.effort.assign(f.head_effort.begin(), f.head_effort.end());
      head_state_pub_->publish(head);
    }

    JointState waist;
    waist.header.stamp = stamp;
    waist.header.frame_id = base_frame_;
    waist.name = waist_names_;
    waist.position = {f.waist_yaw_q, f.waist_pitch_q};
    waist.velocity = {f.waist_yaw_dq, f.waist_pitch_dq};
    waist.effort = {f.waist_yaw_effort, f.waist_pitch_effort};
    waist_state_pub_->publish(waist);
  }

  void publish_diagnostics() {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    g1d::Feedback feedback;
    g1d::Controller snapshot(options_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      feedback = feedback_;
      snapshot = *control_;
    }

    const double now_s = steady_seconds();
    const bool fresh = snapshot.lowstate_fresh(feedback, now_s);
    diagnostic_msgs::msg::DiagnosticStatus driver;
    driver.name = "g1d/driver";
    driver.hardware_id = "g1d";
    driver.level = snapshot.faulted()                                 ? 2
                   : !fresh                                           ? 3
                   : (feedback.crc_errors || feedback.invalid_states) ? 1
                                                                      : 0;
    driver.message = snapshot.faulted() ? "FAULT" : !fresh ? "lowstate stale" : "ready";

    auto put = [](auto& status, const std::string& key, const auto& value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = std::to_string(value);
      status.values.push_back(kv);
    };
    auto text = [](auto& status, const std::string& key, const std::string& value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };

    put(driver, "crc_errors", feedback.crc_errors);
    put(driver, "invalid_states", feedback.invalid_states);
    put(driver, "mode_machine", feedback.mode_machine);
    put(driver, "tick", feedback.tick);
    put(driver,
        "feedback_age_s",
        feedback.have_lowstate ? now_s - feedback.lowstate_received : -1.0);
    for (int s = 0; s < 2; ++s) {
      std::string label = s == 0 ? "left" : "right";
      text(driver, label + "_phase", g1d::phase_name(snapshot.sides[s].phase));
      text(driver, label + "_reason", snapshot.sides[s].reason);
      put(driver, label + "_gain", snapshot.sides[s].gain);
    }
    text(driver, "waist_phase", g1d::phase_name(snapshot.waist.phase));
    text(driver, "waist_reason", snapshot.waist.reason);
    put(driver, "waist_gain", snapshot.waist.gain);
    if (options_.has_head) {
      text(driver, "head_phase", g1d::phase_name(snapshot.head.phase));
      text(driver, "head_reason", snapshot.head.reason);
      put(driver, "head_gain", snapshot.head.gain);
    }
    array.status.push_back(driver);

    auto append_motor = [&](const std::string& name,
                            bool is_fresh,
                            uint32_t error,
                            const std::array<int16_t, 2>& temp) {
      diagnostic_msgs::msg::DiagnosticStatus motor;
      motor.name = name;
      motor.hardware_id = "g1d";
      motor.level = !is_fresh ? 3 : error ? 2 : 0;
      motor.message = !is_fresh ? "stale" : error ? "motor fault" : "ok";
      put(motor, "motorstate", error);
      put(motor, "temperature_0_c", temp[0]);
      put(motor, "temperature_1_c", temp[1]);
      array.status.push_back(motor);
    };

    const int arm_slots =
        options_.has_gripper ? g1d::kArmGripperJoints : g1d::kArmOnlyJoints;
    for (int j = 0; j < arm_slots; ++j) {
      append_motor(
          "g1d/motor/" + std::to_string(g1d::kMotors[j]),
          fresh,
          feedback.error[j],
          feedback.temperature[j]);
    }
    if (options_.has_head) {
      for (int h = 0; h < 2; ++h) {
        append_motor(
            "g1d/motor/" + std::to_string(g1d::kHeadSlots[h]),
            fresh,
            feedback.head_error[h],
            feedback.head_temperature[h]);
      }
    }
    append_motor(
        "g1d/motor/" + std::to_string(g1d::kWaistYawSlot),
        fresh,
        feedback.waist_yaw_error,
        feedback.waist_yaw_temperature);
    append_motor(
        "g1d/motor/waist_pitch",
        snapshot.waist_pitch_fresh(feedback, now_s),
        feedback.waist_pitch_error,
        feedback.waist_pitch_temperature);

    diagnostics_pub_->publish(array);
  }

  std::string interface_;
  std::string base_frame_;
  std::string lift_joint_name_;
  std::string waist_pitch_cmd_dds_topic_;
  g1d::Options options_;
  g1d::Feedback feedback_;
  std::array<bool, 2> allowed_arms_{};
  std::array<std::vector<std::string>, 2> arm_names_;
  std::vector<std::string> waist_names_;
  std::vector<std::string> head_names_;
  std::array<std::array<double, 8>, 2> arm_reset_targets_{};
  std::array<double, 2> waist_reset_target_{0.0, 0.0};
  std::array<double, 2> head_reset_target_{0.0, 0.0};
  double reset_goal_tolerance_rad_ = 0.08;
  double reset_gripper_goal_tolerance_rad_ = 0.15;
  double reset_timeout_s_ = 20.0;

  std::unique_ptr<g1d::Controller> control_;
  std::unique_ptr<g1d::LiftController> lift_control_;
  std::unique_ptr<g1d::ChassisController> chassis_control_;
  std::unique_ptr<g1d::Kinematics> fk_;

  std::mutex mutex_;
  std::condition_variable reset_cv_;
  std::array<std::shared_ptr<ResetExecution>, 2> arm_resets_{};
  std::shared_ptr<ResetExecution> waist_reset_;
  std::shared_ptr<ResetExecution> head_reset_;
  rclcpp::CallbackGroup::SharedPtr reset_callback_group_;

  std::mutex mobile_mutex_;
  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> released_{false};
  builtin_interfaces::msg::Time feedback_stamp_;
  uint64_t feedback_sequence_ = 0;
  uint64_t published_sequence_ = 0;
  bool broadcast_tf_ = true;
  bool release_motion_mode_ = false;
  bool ever_enabled_ = false;

  std::unique_ptr<unitree::robot::ChannelSubscriber<LowState>> lowstate_sub_;
  std::unique_ptr<unitree::robot::ChannelSubscriber<DdsMotorState>> waist_pitch_sub_;
  std::unique_ptr<unitree::robot::ChannelSubscriber<DdsOdometry>> odom_sub_;
  std::unique_ptr<unitree::robot::ChannelSubscriber<DdsPoint32>> lift_state_sub_;

  std::unique_ptr<unitree::robot::ChannelPublisher<LowCmd>> lowcmd_pub_;
  std::unique_ptr<unitree::robot::ChannelPublisher<DdsMotorCmd>> waist_pitch_pub_;
  std::unique_ptr<unitree::robot::ChannelPublisher<DdsTwist>> chassis_cmd_pub_;
  std::unique_ptr<unitree::robot::ChannelPublisher<DdsPoint32>> lift_cmd_pub_;

  std::array<rclcpp::Publisher<JointState>::SharedPtr, 2> arm_state_pubs_;
  std::array<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr, 2>
      arm_pose_pubs_;
  rclcpp::Publisher<JointState>::SharedPtr waist_state_pub_;
  rclcpp::Publisher<JointState>::SharedPtr head_state_pub_;
  rclcpp::Publisher<JointState>::SharedPtr lift_state_pub_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;

  std::array<rclcpp::Subscription<JointState>::SharedPtr, 2> arm_cmd_subs_;
  rclcpp::Subscription<JointState>::SharedPtr waist_cmd_sub_;
  rclcpp::Subscription<JointState>::SharedPtr head_cmd_sub_;
  rclcpp::Subscription<JointState>::SharedPtr lift_cmd_sub_;
  rclcpp::Subscription<Twist>::SharedPtr chassis_cmd_sub_;

  std::array<rclcpp::Service<Trigger>::SharedPtr, 2> arm_enable_srvs_;
  std::array<rclcpp::Service<Trigger>::SharedPtr, 2> arm_reset_srvs_;
  rclcpp::Service<Trigger>::SharedPtr waist_enable_srv_;
  rclcpp::Service<Trigger>::SharedPtr waist_reset_srv_;
  rclcpp::Service<Trigger>::SharedPtr head_enable_srv_;
  rclcpp::Service<Trigger>::SharedPtr head_reset_srv_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::TimerBase::SharedPtr mobile_timer_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      parameter_callback_handle_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::signal(SIGHUP, on_signal);
  int code = 0;
  try {
    auto node = std::make_shared<G1dDriver>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });
    while (rclcpp::ok() && !g_stop_requested.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    node->release();
    executor.cancel();
    if (spin_thread.joinable()) {
      spin_thread.join();
    }
    executor.remove_node(node);
    node.reset();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("g1d_driver"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}

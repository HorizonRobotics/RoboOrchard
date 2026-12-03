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

// Loopback G1-D stand-in for ROS integration tests.

#include <unitree/dds_wrapper/common/crc.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/MotorCmd_.hpp>
#include <unitree/idl/hg/MotorState_.hpp>
#include <unitree/idl/ros2/Odometry_.hpp>
#include <unitree/idl/ros2/Point32_.hpp>
#include <unitree/idl/ros2/Twist_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_api.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/server/server.hpp>

using Clock = std::chrono::steady_clock;
using State = unitree_hg::msg::dds_::LowState_;
using Cmd = unitree_hg::msg::dds_::LowCmd_;
using MotorState = unitree_hg::msg::dds_::MotorState_;
using MotorCmd = unitree_hg::msg::dds_::MotorCmd_;
using DdsOdom = nav_msgs::msg::dds_::Odometry_;
using DdsPoint32 = geometry_msgs::msg::dds_::Point32_;
using DdsTwist = geometry_msgs::msg::dds_::Twist_;

static State g_state;
static Cmd g_foreign;

class FakeMotionSwitcherServer : public unitree::robot::Server {
 public:
  explicit FakeMotionSwitcherServer(std::atomic<bool>& active)
      : Server(unitree::robot::b2::MOTION_SWITCHER_SERVICE_NAME), active_(active) {
    SetApiVersion(unitree::robot::b2::MOTION_SWITCHER_API_VERSION);
  }

  void Init() override {
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(
        unitree::robot::b2::MOTION_SWITCHER_API_ID_CHECK_MODE,
        &FakeMotionSwitcherServer::CheckMode);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(
        unitree::robot::b2::MOTION_SWITCHER_API_ID_RELEASE_MODE,
        &FakeMotionSwitcherServer::ReleaseMode);
  }

 private:
  int32_t CheckMode(const std::string&, std::string& data) {
    unitree::robot::b2::JsonizeModeName mode;
    if (active_.load()) {
      mode.form = "0";
      mode.name = "ai";
    }
    data = unitree::common::ToJsonString(mode);
    return 0;
  }

  int32_t ReleaseMode(const std::string&, std::string&) {
    active_.store(false);
    return 0;
  }

  std::atomic<bool>& active_;
};

int main(int argc, char** argv) {
  std::string iface = "lo";
  double seconds = 30.0;
  double stop_after = 1e9;
  bool foreign = false;
  bool motion_mode = false;
  bool g1d_no_head_no_gripper = false;
  int domain = 177;
  double corrupt_after = 1e9;
  double error_after = 1e9;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--interface") {
      iface = argv[++i];
    } else if (a == "--seconds") {
      seconds = std::stod(argv[++i]);
    } else if (a == "--stop-after") {
      stop_after = std::stod(argv[++i]);
    } else if (a == "--foreign") {
      foreign = true;
    } else if (a == "--motion-mode") {
      motion_mode = true;
    } else if (a == "--g1d-no-head-no-gripper") {
      g1d_no_head_no_gripper = true;
    } else if (a == "--domain") {
      domain = std::stoi(argv[++i]);
    } else if (a == "--corrupt-after") {
      corrupt_after = std::stod(argv[++i]);
    } else if (a == "--error-after") {
      error_after = std::stod(argv[++i]);
    }
  }
  if (iface != "lo" || domain != 177) {
    std::cerr << "fake robot only supports lo / domain 177";
    return 2;
  }
  unitree::robot::ChannelFactory::Instance()->Init(domain, iface);

  std::atomic<bool> motion_mode_active{motion_mode};
  std::unique_ptr<FakeMotionSwitcherServer> switcher_server;
  if (motion_mode) {
    switcher_server = std::make_unique<FakeMotionSwitcherServer>(motion_mode_active);
    switcher_server->Init();
    switcher_server->Start();
  }

  std::array<double, 35> q{}, dq{};
  const double right[7] = {0.0, -0.1, 0.2, 0.3, 0.1, 0.1, 0.0};
  const double left[7] = {0.0, 0.1, -0.2, 0.3, -0.1, 0.1, 0.0};
  for (int j = 0; j < 7; ++j) {
    q[15 + j] = left[j];
    q[22 + j] = right[j];
  }
  q[12] = 0.05;
  q[31] = 5.4;
  q[33] = 5.4;
  q[29] = 0.15;
  q[30] = 0.10;

  double waist_pitch_q = 0.08;
  double waist_pitch_dq = 0.0;
  double lift_height_m = 0.12;
  double lift_speed_cmd = 0.0;
  double chassis_vx = 0.0;
  double chassis_wz = 0.0;
  double chassis_x = 0.0;

  std::mutex m;
  Cmd last_cmd;
  MotorCmd last_wp_cmd;
  bool have_cmd = false;
  bool have_wp_cmd = false;
  uint64_t seen = 0;
  uint64_t crc_bad = 0;

  unitree::robot::ChannelSubscriber<Cmd> sub("rt/lowcmd");
  sub.InitChannel(
      [&](const void* raw) {
        const auto& c = *static_cast<const Cmd*>(raw);
        std::lock_guard<std::mutex> g(m);
        ++seen;
        if (crc32_core(
                reinterpret_cast<uint32_t*>(const_cast<Cmd*>(&c)),
                (sizeof(Cmd) >> 2) - 1) != c.crc()) {
          ++crc_bad;
          return;
        }
        last_cmd = c;
        have_cmd = true;
      },
      1);

  unitree::robot::ChannelSubscriber<MotorCmd> wp_sub("rt/waistpitchcmd");
  wp_sub.InitChannel(
      [&](const void* raw) {
        std::lock_guard<std::mutex> g(m);
        last_wp_cmd = *static_cast<const MotorCmd*>(raw);
        have_wp_cmd = true;
      },
      1);

  unitree::robot::ChannelSubscriber<DdsPoint32> lift_sub("rt/cmd_hispeed");
  lift_sub.InitChannel(
      [&](const void* raw) {
        std::lock_guard<std::mutex> g(m);
        lift_speed_cmd = static_cast<double>(static_cast<const DdsPoint32*>(raw)->z());
      },
      10);

  unitree::robot::ChannelSubscriber<DdsTwist> vel_sub("rt/cmd_vel_no_limit");
  vel_sub.InitChannel(
      [&](const void* raw) {
        const auto& tw = *static_cast<const DdsTwist*>(raw);
        std::lock_guard<std::mutex> g(m);
        chassis_vx = tw.linear().x();
        chassis_wz = tw.angular().z();
      },
      10);

  unitree::robot::ChannelPublisher<State> pub("rt/lowstate");
  pub.InitChannel();
  unitree::robot::ChannelPublisher<MotorState> wp_pub("rt/waistpitchstate");
  wp_pub.InitChannel();
  unitree::robot::ChannelPublisher<DdsPoint32> lift_pub("rt/hispeed_state");
  lift_pub.InitChannel();
  unitree::robot::ChannelPublisher<DdsOdom> odom_pub(
      "rt/slamware_ros_sdk_server_node/odom");
  odom_pub.InitChannel();

  std::unique_ptr<unitree::robot::ChannelPublisher<Cmd>> fpub;
  if (foreign || motion_mode) {
    fpub = std::make_unique<unitree::robot::ChannelPublisher<Cmd>>("rt/lowcmd");
    fpub->InitChannel();
  }

  const double dt = 0.002;
  const double inertia = 0.03;
  auto t0 = Clock::now();
  auto next = t0;
  uint32_t tick = 0;

  while (std::chrono::duration<double>(Clock::now() - t0).count() < seconds) {
    next += std::chrono::microseconds(2000);
    std::this_thread::sleep_until(next);

    Cmd c;
    MotorCmd wpc;
    bool hc = false;
    bool hwpc = false;
    double lcmd = 0.0;
    double vx = 0.0;
    double wz = 0.0;
    {
      std::lock_guard<std::mutex> g(m);
      c = last_cmd;
      wpc = last_wp_cmd;
      hc = have_cmd;
      hwpc = have_wp_cmd;
      lcmd = lift_speed_cmd;
      vx = chassis_vx;
      wz = chassis_wz;
    }

    for (int i :
         {12, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 33}) {
      double tau = -20.0 * dq[i];
      if (hc && c.motor_cmd()[i].mode() == 1) {
        const auto& mc = c.motor_cmd()[i];
        tau = mc.kp() * (mc.q() - q[i]) + mc.kd() * (mc.dq() - dq[i]) + mc.tau();
      }
      dq[i] += tau / inertia * dt;
      q[i] += dq[i] * dt;
    }

    if (hwpc && wpc.mode() == 1) {
      double wtau =
          wpc.kp() * (wpc.q() - waist_pitch_q) + wpc.kd() * (0.0 - waist_pitch_dq);
      waist_pitch_dq += wtau / 0.1 * dt;
      waist_pitch_q += waist_pitch_dq * dt;
    } else {
      waist_pitch_dq = 0.0;
    }

    lift_height_m = std::clamp(lift_height_m + lcmd * 0.08 * dt, 0.0, 0.42);
    chassis_x += vx * dt;

    if (foreign || motion_mode_active.load()) {
      fpub->Write(g_foreign);
    }
    const double elapsed = std::chrono::duration<double>(Clock::now() - t0).count();
    if (elapsed > stop_after) {
      continue;
    }

    g_state.tick() = ++tick;
    g_state.mode_machine() = 5;
    for (int i = 0; i < 35; ++i) {
      g_state.motor_state()[i].q() = static_cast<float>(q[i]);
      g_state.motor_state()[i].dq() = static_cast<float>(dq[i]);
      g_state.motor_state()[i].tau_est() = 0.125f;
      g_state.motor_state()[i].temperature() = {30, 31};
      g_state.motor_state()[i].motorstate() = 0;
    }
    if (g1d_no_head_no_gripper) {
      for (int absent : {29, 30, 31, 33}) {
        g_state.motor_state()[absent].q() = 99.0f;
        g_state.motor_state()[absent].motorstate() = 9;
      }
    }
    if (elapsed > error_after) {
      g_state.motor_state()[15].motorstate() = 7;
    }
    g_state.crc() = crc32_core(
        reinterpret_cast<uint32_t*>(&g_state), (sizeof(State) >> 2) - 1);
    if (elapsed > corrupt_after) {
      ++g_state.crc();
    }
    pub.Write(g_state);

    MotorState wps;
    wps.mode(1);
    wps.q(static_cast<float>(waist_pitch_q));
    wps.dq(static_cast<float>(waist_pitch_dq));
    wps.tau_est(-0.25f);
    wps.temperature({34, 32});
    wp_pub.Write(wps);

    if (tick % 25 == 0) {
      DdsPoint32 hs(0.0f, static_cast<float>(lift_height_m), 0.0f);
      lift_pub.Write(hs);

      DdsOdom odom;
      odom.header().frame_id("odom");
      odom.child_frame_id("base_link");
      odom.pose().pose().position().x(chassis_x);
      odom.pose().pose().orientation().w(1.0);
      odom.twist().twist().linear().x(vx);
      odom.twist().twist().angular().z(wz);
      odom_pub.Write(odom);
    }
  }
  return 0;
}

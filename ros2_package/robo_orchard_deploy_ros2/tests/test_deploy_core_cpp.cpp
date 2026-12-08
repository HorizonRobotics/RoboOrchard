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

#include <cmath>
#include <cstdio>
#include <fstream>
#include <unistd.h>
#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "robo_orchard_deploy_ros2/action_exec.hpp"
#include "robo_orchard_deploy_ros2/command_limiter.hpp"
#include "robo_orchard_deploy_ros2/config.hpp"
#include "robo_orchard_deploy_ros2/model_request.hpp"
#include "robo_orchard_deploy_ros2/npy_codec.hpp"
#include "robo_orchard_deploy_ros2/approx_time_sync.hpp"
#include "robo_orchard_deploy_ros2/obs_manager.hpp"
#include "robo_orchard_deploy_ros2/trajectory_stitcher.hpp"

namespace robo_orchard_deploy_ros2 {
namespace {

const char* kSampleConfigJson = R"({
  "server_url": "http://127.0.0.1:9999/act",
  "observation_config": {
    "channels": [
      {
        "kind": "image",
        "server_input_key": "cam_head",
        "topic": "/cam/head",
        "msg_type": "sensor_msgs/msg/CompressedImage",
        "transport_encoding": "jpeg",
        "jpeg_quality": 90
      },
      {
        "kind": "joint_state",
        "server_input_key": "left_arm",
        "topic": "/robot/left_arm/joint_state",
        "joint_names": ["j1", "j2"]
      }
    ],
    "sync_slop": 0.1,
    "sync_queue_size": 5,
    "timestamp_channel": "cam_head"
  },
  "control_config": {
    "channels": [
      {
        "kind": "joint_command",
        "server_output_key": "left_arm",
        "server_remaining_key": "left_arm_remaining",
        "topic": "/deploy/left_arm",
        "joint_names": ["j1", "j2"]
      },
      {
        "kind": "pose_command",
        "server_output_key": "mobile_traj",
        "topic": "/deploy/mobile_traj",
        "frame_id": "base_link"
      }
    ],
    "control_frequency": 200.0
  },
  "delay_horizon": 2,
  "max_command_velocity": 2.0
})";

TEST(DeployConfigCppTest, ParsesValidJsonWithJpegAndTimestamp) {
  const auto cfg = ParseDeployConfigJson(kSampleConfigJson);
  EXPECT_EQ(cfg.server_url, "http://127.0.0.1:9999/act");
  ASSERT_EQ(cfg.observation_config.channels.size(), 2u);
  EXPECT_EQ(
      cfg.observation_config.channels[0].transport_encoding,
      ImageTransportEncoding::kJpeg);
  EXPECT_EQ(cfg.observation_config.channels[0].jpeg_quality, 90);
  ASSERT_TRUE(cfg.observation_config.timestamp_channel.has_value());
  EXPECT_EQ(*cfg.observation_config.timestamp_channel, "cam_head");
  EXPECT_DOUBLE_EQ(cfg.control_config.control_frequency, 200.0);
}

TEST(NpyCodecTest, EncodesValidNpyV1HeaderAndPayload) {
  const std::vector<float> vals = {1.0f, 2.5f, -3.0f, 4.0f};
  const auto npy = EncodeNpy(vals.data(), vals.size() * sizeof(float), "<f4", {2, 2});
  ASSERT_GT(npy.size(), 10u + vals.size() * sizeof(float));
  EXPECT_EQ(npy[0], 0x93);
  EXPECT_EQ(npy[1], 'N');
  EXPECT_EQ(npy[5], 'Y');
  EXPECT_EQ(npy[6], 1);
  EXPECT_EQ(npy[7], 0);
  const uint16_t hlen = static_cast<uint16_t>(npy[8]) |
                        (static_cast<uint16_t>(npy[9]) << 8);
  EXPECT_EQ((10u + hlen) % 64u, 0u);
  EXPECT_EQ(npy.size(), 10u + hlen + vals.size() * sizeof(float));
}

TEST(CommandLimiterCppTest, ClampsExcessiveStepAndResets) {
  CommandLimiter limiter(2.0, 200.0);  // max_step = 0.01
  ASSERT_TRUE(limiter.enabled());
  EXPECT_DOUBLE_EQ(*limiter.max_step(), 0.01);

  auto out1 = limiter.Apply({0.0, 0.0}, "arm");
  EXPECT_DOUBLE_EQ(out1[0], 0.0);
  EXPECT_EQ(limiter.n_clamped(), 0);

  auto out2 = limiter.Apply({0.05, -0.05}, "arm");
  EXPECT_NEAR(out2[0], 0.01, 1e-12);
  EXPECT_NEAR(out2[1], -0.01, 1e-12);
  EXPECT_EQ(limiter.n_clamped(), 1);

  limiter.Reset();
  auto out3 = limiter.Apply({1.0, -1.0}, "arm");
  EXPECT_DOUBLE_EQ(out3[0], 1.0);
  EXPECT_EQ(limiter.n_clamped(), 1);
}

TEST(ObsCodecCppTest, JpegPassthroughAndJointSelection) {
  ObsChannelConfig img_ch;
  img_ch.kind = ObsChannelKind::kImage;
  img_ch.server_input_key = "cam";
  img_ch.transport_encoding = ImageTransportEncoding::kJpeg;

  sensor_msgs::msg::CompressedImage cmsg;
  cmsg.format = "jpeg";
  cmsg.data = {0xFF, 0xD8, 0x01, 0x02, 0xFF, 0xD9};
  const auto part = EncodeCompressedImageMessage(img_ch, cmsg);
  EXPECT_EQ(part.content_type, "image/jpeg");
  EXPECT_EQ(part.filename, "cam.jpg");
  EXPECT_EQ(part.bytes, cmsg.data);

  ObsChannelConfig j_ch;
  j_ch.kind = ObsChannelKind::kJointState;
  j_ch.server_input_key = "arm";
  j_ch.joint_names = std::vector<std::string>{"j2", "j1"};

  sensor_msgs::msg::JointState jmsg;
  jmsg.name = {"j1", "j2", "j3"};
  jmsg.position = {0.1, 0.2, 0.3};
  const auto jobs = DecodeJointStateMessage(j_ch, jmsg);
  ASSERT_EQ(jobs.names.size(), 2u);
  EXPECT_EQ(jobs.names[0], "j2");
  EXPECT_DOUBLE_EQ(jobs.positions[0], 0.2);
  EXPECT_DOUBLE_EQ(jobs.positions[1], 0.1);
}

TEST(ModelRequestCppTest, ValidatesResponseAndTimestampRoundTrip) {
  const auto cfg = ParseDeployConfigJson(kSampleConfigJson);
  ModelInferencer inferencer(cfg);

  const std::string valid_body = R"({
    "left_arm": [[0.1, 0.2], [0.2, 0.3]],
    "mobile_traj": [[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0], [0.1, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]],
    "timestamp_ns": 123456789
  })";
  auto ok = inferencer.ParseAndValidateResponse(valid_body, 123456789LL);
  ASSERT_TRUE(ok.has_value());
  ASSERT_TRUE(ok->timestamp_ns.has_value());
  EXPECT_EQ(*ok->timestamp_ns, 123456789LL);
  EXPECT_EQ(ok->actions.at("left_arm").size(), 2u);

  // Mismatched or omitted timestamp_ns warns but does not drop the response
  auto mismatch = inferencer.ParseAndValidateResponse(valid_body, 999999999LL);
  ASSERT_TRUE(mismatch.has_value());
  EXPECT_EQ(*mismatch->timestamp_ns, 123456789LL);

  const std::string omitted_ts_body = R"({
    "left_arm": [[0.1, 0.2]],
    "mobile_traj": [[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]]
  })";
  auto omitted = inferencer.ParseAndValidateResponse(omitted_ts_body, 123456789LL);
  ASSERT_TRUE(omitted.has_value());
  EXPECT_FALSE(omitted->timestamp_ns.has_value());

  // Missing required key must be rejected
  auto missing = inferencer.ParseAndValidateResponse(R"({"left_arm": [[0.1, 0.2]]})", std::nullopt);
  EXPECT_FALSE(missing.has_value());
}

TEST(ActionExecCppTest, ValidatesHorizonAndBuildsRemainingNpy) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  const auto cfg = ParseDeployConfigJson(kSampleConfigJson);
  auto node = std::make_shared<rclcpp::Node>("test_action_exec_node");
  ActionExecutor exec(node.get(), cfg);

  ActionChunk chunk;
  chunk["left_arm"] = {{0.1, 0.2}, {0.3, 0.4}, {0.5, 0.6}};
  chunk["mobile_traj"] = {
      {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0},
      {0.1, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0},
      {0.2, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0},
  };
  EXPECT_EQ(exec.ValidatedStepCount(chunk), 3);

  const auto rem = exec.RemainingActions(chunk, 0);
  ASSERT_EQ(rem.count("left_arm_remaining"), 1u);
  EXPECT_EQ(rem.at("left_arm_remaining").filename, "left_arm_remaining.bin");
  EXPECT_EQ(rem.at("left_arm_remaining").content_type, "application/octet-stream");

  // Invalid zero quaternion rejects whole chunk
  chunk["mobile_traj"][1] = {0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  EXPECT_EQ(exec.ValidatedStepCount(chunk), 0);

  rclcpp::shutdown();
}

TEST(ApproxTimeSyncCppTest, MixedRateAndTenChannelsConsumeMatchedFrames) {
  constexpr int64_t kMs = 1'000'000LL;
  // 10 channels (exceeds C++ message_filters 9-channel template limit), slop=50ms
  ApproximateTimeSynchronizer<int> sync(10, 10, 50 * kMs);

  // Feed 9 high-rate channels at t=100ms, 105ms, 110ms
  for (int t_ms : {100, 105, 110}) {
    for (std::size_t ch = 0; ch < 9; ++ch) {
      auto res = sync.Add(ch, t_ms * kMs, t_ms * 100 + static_cast<int>(ch));
      EXPECT_FALSE(res.has_value());
    }
  }
  // Feed 10th slow-rate channel at t=108ms -> should match closest (110ms) and consume
  auto matched = sync.Add(9, 108 * kMs, 10809);
  ASSERT_TRUE(matched.has_value());
  ASSERT_EQ(matched->size(), 10u);
  EXPECT_EQ((*matched)[0], 11000);
  EXPECT_EQ((*matched)[9], 10809);

  // Feeding an unrelated channel at t=500ms must not re-match consumed 110ms frames
  auto no_dup = sync.Add(0, 500 * kMs, 50000);
  EXPECT_FALSE(no_dup.has_value());

  // Feeding another slow-rate frame at t=104ms should match the remaining 105ms frames
  auto matched2 = sync.Add(9, 104 * kMs, 10409);
  ASSERT_TRUE(matched2.has_value());
  EXPECT_EQ((*matched2)[0], 10500);
  EXPECT_EQ((*matched2)[9], 10409);
}

TEST(ApproxTimeSyncCppTest, RejectsFramesOutsideSlopAndSupportsZeroSlop) {
  constexpr int64_t kMs = 1'000'000LL;
  ApproximateTimeSynchronizer<int> sync(2, 5, 20 * kMs);
  EXPECT_FALSE(sync.Add(0, 100 * kMs, 1).has_value());
  // Exceeds slop (delta == 21ms) is rejected
  EXPECT_FALSE(sync.Add(1, 121 * kMs, 2).has_value());
  // Within slop (delta == 20ms) matches
  auto ok = sync.Add(1, 120 * kMs, 3);
  ASSERT_TRUE(ok.has_value());
  EXPECT_EQ((*ok)[0], 1);
  EXPECT_EQ((*ok)[1], 3);

  // Zero slop performs exact timestamp matching
  ApproximateTimeSynchronizer<int> exact_sync(2, 5, 0);
  EXPECT_FALSE(exact_sync.Add(0, 100 * kMs, 10).has_value());
  EXPECT_FALSE(exact_sync.Add(1, 100 * kMs + 1, 20).has_value());
  auto exact_ok = exact_sync.Add(1, 100 * kMs, 30);
  ASSERT_TRUE(exact_ok.has_value());
  EXPECT_EQ((*exact_ok)[0], 10);
  EXPECT_EQ((*exact_ok)[1], 30);
}

TEST(ApproxTimeSyncCppTest, OutOfOrderEvictedMessageDoesNotCrash) {
  constexpr int64_t kMs = 1'000'000LL;
  ApproximateTimeSynchronizer<int> sync(2, 1, 20 * kMs);
  EXPECT_FALSE(sync.Add(0, 200 * kMs, 10).has_value());
  // Older than existing full queue entry -> immediately evicted, must return nullopt safely
  EXPECT_FALSE(sync.Add(0, 100 * kMs, 5).has_value());
  // Matching against the retained 200ms entry still works
  auto ok = sync.Add(1, 205 * kMs, 20);
  ASSERT_TRUE(ok.has_value());
  EXPECT_EQ((*ok)[0], 10);
  EXPECT_EQ((*ok)[1], 20);
}


TEST(TrajectoryStitcherCppTest, ConfigParsesTrajectoryStitch) {
  const std::string json_str = R"({
    "server_url": "http://127.0.0.1:8080/infer",
    "infer_frequency": 10.0,
    "observation_config": {
      "channels": [
        {"kind": "joint_state", "topic": "/j", "server_input_key": "joints"}
      ]
    },
    "control_config": {
      "control_frequency": 200.0,
      "channels": [
        {"kind": "joint_command", "topic": "/cmd", "server_output_key": "arm", "joint_names": ["j0"]}
      ]
    },
    "trajectory_stitch": {
      "max_velocity": 2.0,
      "max_acceleration": 10.0,
      "max_jerk": 100.0,
      "solver_dt": 0.02,
      "horizon_quantum": 5
    }
  })";
  const std::string path =
      "/tmp/test_deploy_stitch_config_" + std::to_string(getpid()) + ".json";
  {
    std::ofstream out(path);
    out << json_str;
  }
  const auto cfg = LoadDeployConfigFromJsonFile(path);
  std::remove(path.c_str());
  ASSERT_TRUE(cfg.trajectory_stitch.has_value());
  EXPECT_DOUBLE_EQ(cfg.trajectory_stitch->max_velocity, 2.0);
  EXPECT_DOUBLE_EQ(cfg.trajectory_stitch->max_acceleration, 10.0);
  EXPECT_DOUBLE_EQ(cfg.trajectory_stitch->max_jerk, 100.0);
  EXPECT_DOUBLE_EQ(cfg.trajectory_stitch->solver_dt, 0.02);
  EXPECT_EQ(cfg.trajectory_stitch->horizon_quantum, 5);
}

TEST(TrajectoryStitcherCppTest, DisabledOrNoOsqpPassesThroughUnchanged) {
  auto logger = rclcpp::get_logger("test_stitcher");
  ActionChunk chunk;
  chunk["arm"] = {{0.0, 0.1}, {0.2, 0.3}, {0.4, 0.5}};

  TrajectoryStitcher disabled_stitcher(std::nullopt, 200.0, {"arm"}, logger);
  EXPECT_FALSE(disabled_stitcher.enabled());
  auto out = disabled_stitcher.Stitch(chunk, 0, 0);
  EXPECT_EQ(out["arm"], chunk["arm"]);

  TrajectoryStitchConfig cfg;
  cfg.max_velocity = 2.0;
  cfg.max_acceleration = 10.0;
  cfg.max_jerk = 100.0;
  TrajectoryStitcher stitcher(cfg, 200.0, {"arm"}, logger);
#ifdef ROBO_ORCHARD_HAVE_OSQP
  EXPECT_TRUE(stitcher.enabled());
  auto stitched = stitcher.Stitch(chunk, 0, 0);
  EXPECT_EQ(stitcher.n_solved(), 1);
  EXPECT_EQ(stitched["arm"].size(), chunk["arm"].size());
  stitcher.Commit();
  ActionChunk chunk2;
  chunk2["arm"] = {{1.0, 1.0}, {1.0, 1.0}, {1.0, 1.0}, {1.0, 1.0}};
  auto stitched2 = stitcher.Stitch(chunk2, 0, 1);
  EXPECT_EQ(stitcher.n_solved(), 2);
  // Handover must start continuously near previous trajectory, not jump to 1.0
  EXPECT_LT(stitched2["arm"][0][0], 0.5);
  stitcher.Reset();
#else
  EXPECT_FALSE(stitcher.enabled());
  auto passthrough = stitcher.Stitch(chunk, 0, 0);
  EXPECT_EQ(passthrough["arm"], chunk["arm"]);
#endif
}


TEST(ConfigValidationCppTest, DefaultsAndStrictValidation) {
  const std::string minimal_json = R"({
    "observation_config": {
      "channels": [
        {"kind": "joint_state", "server_input_key": "joints", "topic": "/j"}
      ]
    },
    "control_config": {
      "channels": [
        {
          "kind": "joint_command",
          "server_output_key": "arm",
          "topic": "/cmd",
          "joint_names": ["j1"]
        }
      ]
    }
  })";
  const auto cfg = ParseDeployConfigJson(minimal_json);
  EXPECT_EQ(cfg.server_url, "http://localhost:2000/holobrain");
  EXPECT_DOUBLE_EQ(cfg.infer_frequency, 1.0);
  EXPECT_DOUBLE_EQ(cfg.control_config.control_frequency, 25.0);
  EXPECT_EQ(cfg.delay_horizon, 10);

  EXPECT_THROW(
      ParseDeployConfigJson(R"({
        "unknown_field": 1,
        "observation_config": {
          "channels": [{"kind": "joint_state", "server_input_key": "joints", "topic": "/j"}]
        },
        "control_config": {
          "channels": [{"kind": "joint_command", "server_output_key": "arm", "topic": "/cmd", "joint_names": ["j1"]}]
        }
      })"),
      std::invalid_argument);

  EXPECT_THROW(
      ParseDeployConfigJson(R"({
        "observation_config": {
          "channels": [{"kind": "image", "server_input_key": "img", "topic": "/img", "msg_type": "std_msgs/msg/String"}]
        },
        "control_config": {
          "channels": [{"kind": "joint_command", "server_output_key": "arm", "topic": "/cmd", "joint_names": ["j1"]}]
        }
      })"),
      std::invalid_argument);

  EXPECT_THROW(
      ParseDeployConfigJson(R"({
        "observation_config": {
          "channels": [{"kind": "joint_state", "server_input_key": "joints", "topic": "/j"}]
        },
        "control_config": {
          "channels": [{"kind": "joint_command", "server_output_key": "arm", "server_remaining_key": "timestamp_ns", "topic": "/cmd", "joint_names": ["j1"]}]
        }
      })"),
      std::invalid_argument);
}

TEST(ApproxTimeSyncCppTest, DuplicateTimestampsArePreserved) {
  ApproximateTimeSynchronizer<int> sync(2, 4, 10);
  EXPECT_FALSE(sync.Add(0, 100, 1).has_value());
  EXPECT_FALSE(sync.Add(0, 100, 2).has_value());
  auto m1 = sync.Add(1, 100, 10);
  ASSERT_TRUE(m1.has_value());
  EXPECT_EQ((*m1)[1], 10);
  auto m2 = sync.Add(1, 100, 20);
  ASSERT_TRUE(m2.has_value());
  EXPECT_EQ((*m2)[1], 20);
}

}  // namespace
}  // namespace robo_orchard_deploy_ros2

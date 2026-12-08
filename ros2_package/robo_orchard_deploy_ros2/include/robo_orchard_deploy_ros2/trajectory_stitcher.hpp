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

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "robo_orchard_deploy_ros2/config.hpp"
#include "robo_orchard_deploy_ros2/model_request.hpp"

namespace robo_orchard_deploy_ros2 {

struct CubicSegment {
  std::vector<double> x;
  std::vector<double> v;
  std::vector<double> a;
  std::vector<double> u;
};

class PiecewiseJerkQP;

class TrajectoryStitcher {
 public:
  TrajectoryStitcher(
      const std::optional<TrajectoryStitchConfig>& config,
      double control_frequency,
      std::vector<std::string> keys,
      rclcpp::Logger logger);
  ~TrajectoryStitcher();

  bool enabled() const { return enabled_; }

  void Reset();
  void DiscardPending();
  void Commit();

  ActionChunk Stitch(
      ActionChunk actions,
      int install_idx = 0,
      int prev_ran = 0,
      const ActionChunk* held_actions = nullptr);

  int n_solved() const { return n_solved_; }
  int n_failed() const { return n_failed_; }
  int n_overrun() const { return n_overrun_; }

 private:
  std::optional<TrajectoryStitchConfig> config_;
  std::vector<std::string> keys_;
  rclcpp::Logger logger_;
  bool enabled_ = false;
  double dt_ctrl_ = 0.005;

  std::unordered_map<int, std::unique_ptr<PiecewiseJerkQP>> qp_cache_;

  mutable std::mutex state_mutex_;
  uint64_t reset_generation_ = 0;
  std::optional<std::pair<std::vector<CubicSegment>, double>> live_;
  std::optional<std::pair<std::vector<CubicSegment>, double>> pending_;

  int n_solved_ = 0;
  int n_failed_ = 0;
  int n_overrun_ = 0;
};

}  // namespace robo_orchard_deploy_ros2

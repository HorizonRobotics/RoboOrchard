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
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace robo_orchard_deploy_ros2 {

class CommandLimiter {
 public:
  CommandLimiter(
      std::optional<double> max_velocity, double control_frequency);

  bool enabled() const { return max_step_.has_value(); }
  std::optional<double> max_step() const { return max_step_; }
  int n_clamped() const { return n_clamped_; }
  double worst_step() const { return worst_step_; }

  void Reset();
  std::vector<double> Apply(
      const std::vector<double>& target, const std::string& key);

 private:
  std::optional<double> max_step_;
  std::unordered_map<std::string, std::vector<double>> last_;
  int n_clamped_ = 0;
  double worst_step_ = 0.0;
};

}  // namespace robo_orchard_deploy_ros2

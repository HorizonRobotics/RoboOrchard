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

#include "robo_orchard_deploy_ros2/command_limiter.hpp"

#include <algorithm>
#include <cmath>

namespace robo_orchard_deploy_ros2 {

CommandLimiter::CommandLimiter(
    std::optional<double> max_velocity, double control_frequency) {
  if (max_velocity.has_value()) {
    max_step_ = *max_velocity / control_frequency;
  }
}

void CommandLimiter::Reset() { last_.clear(); }

std::vector<double> CommandLimiter::Apply(
    const std::vector<double>& target, const std::string& key) {
  if (!max_step_.has_value()) {
    return target;
  }

  std::vector<double> result = target;
  const auto it = last_.find(key);
  if (it != last_.end() && it->second.size() == target.size()) {
    const auto& prev = it->second;
    double worst = 0.0;
    for (std::size_t i = 0; i < target.size(); ++i) {
      worst = std::max(worst, std::abs(target[i] - prev[i]));
    }
    if (worst > *max_step_) {
      worst_step_ = std::max(worst_step_, worst);
      ++n_clamped_;
      for (std::size_t i = 0; i < target.size(); ++i) {
        const double step = std::clamp(target[i] - prev[i], -*max_step_, *max_step_);
        result[i] = prev[i] + step;
      }
    }
  }
  last_[key] = result;
  return result;
}

}  // namespace robo_orchard_deploy_ros2

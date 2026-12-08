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

#include <curl/curl.h>

#include <cstdint>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "robo_orchard_deploy_ros2/config.hpp"
#include "robo_orchard_deploy_ros2/obs_manager.hpp"

namespace robo_orchard_deploy_ros2 {

using ActionChunk = std::unordered_map<std::string, std::vector<std::vector<double>>>;

struct InferenceResponse {
  ActionChunk actions;
  std::optional<int64_t> timestamp_ns;
};

class ModelInferencer {
 public:
  explicit ModelInferencer(const DeployConfig& config);
  ~ModelInferencer();

  ModelInferencer(const ModelInferencer&) = delete;
  ModelInferencer& operator=(const ModelInferencer&) = delete;

  // Send observation + optional remaining_actions + instruction to server_url.
  // Returns std::nullopt on HTTP/JSON/validation error.
  std::optional<InferenceResponse> RequestInference(
      const DecodedObservation& obs,
      const std::string& instruction,
      const std::unordered_map<std::string, EncodedBinaryPart>& remaining_parts = {});

  // Parse and validate a raw JSON response body (exposed for unit testing).
  std::optional<InferenceResponse> ParseAndValidateResponse(
      const std::string& body,
      std::optional<int64_t> expected_timestamp_ns);

  const std::string& last_error() const { return last_error_; }

 private:
  DeployConfig config_;
  CURL* curl_ = nullptr;
  std::set<std::string> expected_response_keys_;
  std::set<std::string> warned_unexpected_keys_;
  std::string last_error_;
};

}  // namespace robo_orchard_deploy_ros2

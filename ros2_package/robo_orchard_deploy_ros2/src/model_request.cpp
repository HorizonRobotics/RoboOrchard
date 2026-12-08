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

#include "robo_orchard_deploy_ros2/model_request.hpp"

#include <mutex>
#include <sstream>
#include <stdexcept>

namespace robo_orchard_deploy_ros2 {
namespace {

std::size_t CurlWriteCallback(
    char* ptr, std::size_t size, std::size_t nmemb, void* userdata) {
  auto* out = static_cast<std::string*>(userdata);
  const std::size_t total = size * nmemb;
  out->append(ptr, total);
  return total;
}

void AddBinaryMimePart(
    curl_mime* mime,
    const std::string& field_name,
    const EncodedBinaryPart& part) {
  curl_mimepart* p = curl_mime_addpart(mime);
  curl_mime_name(p, field_name.c_str());
  curl_mime_filename(p, part.filename.c_str());
  curl_mime_type(p, part.content_type.c_str());
  curl_mime_data(
      p,
      reinterpret_cast<const char*>(part.bytes.data()),
      part.bytes.size());
}

void AddTextMimePart(
    curl_mime* mime, const std::string& field_name, const std::string& value) {
  curl_mimepart* p = curl_mime_addpart(mime);
  curl_mime_name(p, field_name.c_str());
  curl_mime_data(p, value.data(), value.size());
}

}  // namespace

ModelInferencer::ModelInferencer(const DeployConfig& config) : config_(config) {
  for (const auto& ch : config_.control_config.channels) {
    expected_response_keys_.insert(ch.server_output_key);
  }
  static std::once_flag curl_init_flag;
  std::call_once(curl_init_flag, []() { curl_global_init(CURL_GLOBAL_DEFAULT); });
  curl_ = curl_easy_init();
  if (!curl_) {
    throw std::runtime_error("Failed to initialize libcurl easy handle");
  }
}

ModelInferencer::~ModelInferencer() {
  if (curl_) {
    curl_easy_cleanup(curl_);
    curl_ = nullptr;
  }
}

std::optional<InferenceResponse> ModelInferencer::ParseAndValidateResponse(
    const std::string& body, std::optional<int64_t> expected_timestamp_ns) {
  last_error_.clear();
  nlohmann::json root;
  try {
    root = nlohmann::json::parse(body);
  } catch (const std::exception& exc) {
    last_error_ = std::string("Failed to decode JSON from server response: ") + exc.what();
    return std::nullopt;
  }
  if (!root.is_object()) {
    last_error_ = "Model server response must be a JSON object.";
    return std::nullopt;
  }

  for (const auto& key : expected_response_keys_) {
    if (!root.contains(key)) {
      last_error_ = "Model server did not return required action field '" + key + "'.";
      return std::nullopt;
    }
  }

  for (auto it = root.begin(); it != root.end(); ++it) {
    const std::string& key = it.key();
    if (key != "timestamp_ns" &&
        expected_response_keys_.count(key) == 0 &&
        warned_unexpected_keys_.insert(key).second) {
      RCLCPP_WARN(
          rclcpp::get_logger("robo_orchard_deploy_ros2.model_request"),
          "Model server returned unexpected field '%s'; ignoring.",
          key.c_str());
    }
  }

  InferenceResponse resp;
  if (root.contains("timestamp_ns") && !root["timestamp_ns"].is_null()) {
    try {
      if (root["timestamp_ns"].is_string()) {
        resp.timestamp_ns = std::stoll(root["timestamp_ns"].get<std::string>());
      } else {
        resp.timestamp_ns = root["timestamp_ns"].get<int64_t>();
      }
    } catch (const std::exception& exc) {
      last_error_ = std::string("Invalid timestamp_ns in response: ") + exc.what();
      return std::nullopt;
    }
    if (expected_timestamp_ns.has_value() &&
        *resp.timestamp_ns != *expected_timestamp_ns) {
      RCLCPP_WARN(
          rclcpp::get_logger("robo_orchard_deploy_ros2.model_request"),
          "Response timestamp_ns (%lld) does not match request timestamp_ns (%lld).",
          static_cast<long long>(*resp.timestamp_ns),
          static_cast<long long>(*expected_timestamp_ns));
    }
  } else if (expected_timestamp_ns.has_value()) {
    RCLCPP_WARN(
        rclcpp::get_logger("robo_orchard_deploy_ros2.model_request"),
        "Model server response omitted timestamp_ns (expected %lld); continuing without round-trip alignment.",
        static_cast<long long>(*expected_timestamp_ns));
  }

  for (const auto& key : expected_response_keys_) {
    try {
      resp.actions[key] = root.at(key).get<std::vector<std::vector<double>>>();
    } catch (const std::exception& exc) {
      last_error_ = "Invalid action array for '" + key + "': " + exc.what();
      return std::nullopt;
    }
  }
  return resp;
}

std::optional<InferenceResponse> ModelInferencer::RequestInference(
    const DecodedObservation& obs,
    const std::string& instruction,
    const std::unordered_map<std::string, EncodedBinaryPart>& remaining_parts) {
  last_error_.clear();
  if (obs.binary_parts.empty() && obs.joint_parts.empty()) {
    last_error_ = "No observations to send to model server.";
    return std::nullopt;
  }

  curl_mime* mime = curl_mime_init(curl_);
  if (!mime) {
    last_error_ = "Failed to allocate curl_mime.";
    return std::nullopt;
  }

  for (const auto& [key, part] : obs.binary_parts) {
    AddBinaryMimePart(mime, key, part);
  }
  for (const auto& [key, part] : remaining_parts) {
    AddBinaryMimePart(mime, key, part);
  }
  for (const auto& [key, joint] : obs.joint_parts) {
    nlohmann::json j = {{"name", joint.names}, {"position", joint.positions}};
    AddTextMimePart(mime, key, j.dump());
  }
  AddTextMimePart(mime, "instruction", instruction);
  if (config_.delay_horizon != 0) {
    AddTextMimePart(mime, "delay_horizon", std::to_string(config_.delay_horizon));
  }
  if (obs.timestamp_ns.has_value()) {
    AddTextMimePart(mime, "timestamp_ns", std::to_string(*obs.timestamp_ns));
  }

  std::string response_body;
  curl_easy_reset(curl_);
  curl_easy_setopt(curl_, CURLOPT_URL, config_.server_url.c_str());
  curl_easy_setopt(curl_, CURLOPT_MIMEPOST, mime);
  curl_easy_setopt(curl_, CURLOPT_TIMEOUT, 30L);
  curl_easy_setopt(curl_, CURLOPT_WRITEFUNCTION, CurlWriteCallback);
  curl_easy_setopt(curl_, CURLOPT_WRITEDATA, &response_body);

  const CURLcode rc = curl_easy_perform(curl_);
  long http_code = 0;
  curl_easy_getinfo(curl_, CURLINFO_RESPONSE_CODE, &http_code);
  curl_mime_free(mime);

  if (rc != CURLE_OK) {
    last_error_ = std::string("Request to model server failed: ") + curl_easy_strerror(rc);
    return std::nullopt;
  }
  if (http_code != 200) {
    last_error_ = "HTTP " + std::to_string(http_code) + ": " + response_body;
    return std::nullopt;
  }

  return ParseAndValidateResponse(response_body, obs.timestamp_ns);
}

}  // namespace robo_orchard_deploy_ros2

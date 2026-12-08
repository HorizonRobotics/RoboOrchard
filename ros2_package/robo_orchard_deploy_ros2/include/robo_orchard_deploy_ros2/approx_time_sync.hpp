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
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace robo_orchard_deploy_ros2 {

// Dynamic N-channel ApproximateTimeSynchronizer modeled 1:1 after ROS 2
// message_filters.ApproximateTimeSynchronizer (rclpy), supporting arbitrary
// channel counts (including > 9 channels, unlike C++ template message_filters).
template <typename T>
class ApproximateTimeSynchronizer {
 public:
  ApproximateTimeSynchronizer(
      std::size_t num_channels,
      std::size_t queue_size,
      int64_t slop_ns)
      : queues_(num_channels),
        queue_size_(std::max<std::size_t>(1, queue_size)),
        slop_ns_(std::max<int64_t>(0, slop_ns)) {}

  // Adds a message to channel `channel_idx` with timestamp `stamp_ns`.
  // Returns the matched N-tuple if a synchronized set is found, consuming
  // the matched entries from each channel queue.
  std::optional<std::vector<T>> Add(
      std::size_t channel_idx, int64_t stamp_ns, T msg) {
    if (channel_idx >= queues_.size()) {
      return std::nullopt;
    }

    auto& my_queue = queues_[channel_idx];
    my_queue.emplace(stamp_ns, std::move(msg));
    while (my_queue.size() > queue_size_) {
      my_queue.erase(my_queue.begin());
    }
    if (my_queue.find(stamp_ns) == my_queue.end()) {
      return std::nullopt;
    }

    const std::size_t n = queues_.size();
    if (n == 1) {
      std::vector<T> out;
      out.reserve(1);
      auto it = my_queue.find(stamp_ns);
      out.push_back(std::move(it->second));
      my_queue.erase(it);
      return out;
    }

    // Collect candidate timestamps within `slop_ns_` for every other channel,
    // sorted by |s - stamp_ns| ascending (matching rclpy message_filters).
    std::vector<std::vector<int64_t>> candidates(n);
    candidates[channel_idx].push_back(stamp_ns);

    for (std::size_t i = 0; i < n; ++i) {
      if (i == channel_idx) {
        continue;
      }
      std::vector<std::pair<int64_t, int64_t>> scored;
      for (const auto& kv : queues_[i]) {
        const int64_t delta = std::llabs(kv.first - stamp_ns);
        if (delta > slop_ns_) {
          continue;
        }
        scored.emplace_back(delta, kv.first);
      }
      if (scored.empty()) {
        return std::nullopt;
      }
      std::sort(
          scored.begin(),
          scored.end(),
          [](const auto& a, const auto& b) {
            if (a.first != b.first) {
              return a.first < b.first;
            }
            return a.second < b.second;
          });
      candidates[i].reserve(scored.size());
      for (const auto& item : scored) {
        candidates[i].push_back(item.second);
      }
    }

    // Backtracking search over the cartesian product of candidates in
    // best-first order, pruning any branch whose [min_t, max_t] span
    // exceeds `slop_ns_` (matching `(max(vv) - min(vv)) <= slop_ns_`).
    std::vector<int64_t> chosen(n, 0);
    if (!SearchMatch(0, candidates, stamp_ns, stamp_ns, chosen)) {
      return std::nullopt;
    }

    std::vector<T> matched;
    matched.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
      auto it = queues_[i].find(chosen[i]);
      matched.push_back(std::move(it->second));
      queues_[i].erase(it);
    }
    return matched;
  }

  void Clear() {
    for (auto& q : queues_) {
      q.clear();
    }
  }

  std::size_t NumChannels() const { return queues_.size(); }

 private:
  bool SearchMatch(
      std::size_t idx,
      const std::vector<std::vector<int64_t>>& candidates,
      int64_t cur_min,
      int64_t cur_max,
      std::vector<int64_t>& chosen) const {
    if (idx == candidates.size()) {
      return (cur_max - cur_min) <= slop_ns_;
    }
    for (int64_t t : candidates[idx]) {
      const int64_t next_min = std::min(cur_min, t);
      const int64_t next_max = std::max(cur_max, t);
      if ((next_max - next_min) > slop_ns_) {
        continue;
      }
      chosen[idx] = t;
      if (SearchMatch(idx + 1, candidates, next_min, next_max, chosen)) {
        return true;
      }
    }
    return false;
  }

  std::vector<std::multimap<int64_t, T>> queues_;
  std::size_t queue_size_;
  int64_t slop_ns_;
};

}  // namespace robo_orchard_deploy_ros2

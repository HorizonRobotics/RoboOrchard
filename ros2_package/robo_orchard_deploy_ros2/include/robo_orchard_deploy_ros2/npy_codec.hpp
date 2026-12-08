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

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robo_orchard_deploy_ros2 {

// Encode a contiguous C-order buffer into NumPy .npy v1.0 format.
// descr follows NumPy dtype strings, e.g. "|u1", "<u2", "<f4", "<f8".
std::vector<uint8_t> EncodeNpy(
    const void* data,
    std::size_t nbytes,
    const std::string& descr,
    const std::vector<std::size_t>& shape);

}  // namespace robo_orchard_deploy_ros2

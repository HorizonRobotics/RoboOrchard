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

#include "robo_orchard_deploy_ros2/npy_codec.hpp"

#include <cstring>
#include <sstream>
#include <stdexcept>

namespace robo_orchard_deploy_ros2 {

std::vector<uint8_t> EncodeNpy(
    const void* data,
    std::size_t nbytes,
    const std::string& descr,
    const std::vector<std::size_t>& shape) {
  std::ostringstream dict;
  dict << "{'descr': '" << descr << "', 'fortran_order': False, 'shape': (";
  for (std::size_t i = 0; i < shape.size(); ++i) {
    dict << shape[i];
    if (shape.size() == 1 || i + 1 < shape.size()) {
      dict << ", ";
    }
  }
  dict << "), }";

  std::string header = dict.str();
  // Magic (6) + version (2) + header_len (2) = 10 bytes preamble; align total header to 64 bytes.
  constexpr std::size_t kPreambleLen = 10;
  constexpr std::size_t kAlign = 64;
  const std::size_t unpadded = kPreambleLen + header.size() + 1;  // +1 for '\n'
  const std::size_t pad = (kAlign - (unpadded % kAlign)) % kAlign;
  header.append(pad, ' ');
  header.push_back('\n');

  if (header.size() > 65535) {
    throw std::runtime_error("NPY v1.0 header exceeds 65535 bytes");
  }

  std::vector<uint8_t> out(kPreambleLen + header.size() + nbytes);
  // Magic: \x93NUMPY, version 1.0
  out[0] = 0x93;
  out[1] = 'N';
  out[2] = 'U';
  out[3] = 'M';
  out[4] = 'P';
  out[5] = 'Y';
  out[6] = 1;
  out[7] = 0;
  const uint16_t hlen = static_cast<uint16_t>(header.size());
  out[8] = static_cast<uint8_t>(hlen & 0xFF);
  out[9] = static_cast<uint8_t>((hlen >> 8) & 0xFF);

  std::memcpy(out.data() + kPreambleLen, header.data(), header.size());
  if (nbytes > 0 && data != nullptr) {
    std::memcpy(out.data() + kPreambleLen + header.size(), data, nbytes);
  }
  return out;
}

}  // namespace robo_orchard_deploy_ros2

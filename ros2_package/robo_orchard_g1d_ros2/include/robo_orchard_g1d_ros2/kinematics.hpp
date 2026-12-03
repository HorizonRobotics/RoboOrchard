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
#include <array>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace g1d {

class Kinematics {
 public:
  Kinematics(const std::string& file, const std::string& base,
             const std::array<std::string, 2>& tips,
             const std::array<std::vector<std::string>, 2>& names)
      : base_(base) {
    KDL::Tree tree;
    if (file.empty() || !kdl_parser::treeFromFile(file, tree)) {
      throw std::invalid_argument("robot_description_file must be a valid G1-D URDF");
    }
    for (int side = 0; side < 2; ++side) {
      if (!tree.getChain(base, tips[side], chains_[side]) ||
          chains_[side].getNrOfJoints() != 7) {
        throw std::invalid_argument(
            "each FK chain must have exactly seven measured arm joints");
      }
      for (const auto& segment : chains_[side].segments) {
        if (segment.getJoint().getType() != KDL::Joint::None) {
          auto found = std::find(
              names[side].begin(), names[side].begin() + 7, segment.getJoint().getName());
          if (found == names[side].begin() + 7) {
            throw std::invalid_argument(
                "FK chain contains an unmeasured joint: " + segment.getJoint().getName());
          }
          indices_[side].push_back(static_cast<int>(std::distance(names[side].begin(), found)));
        }
      }
      solvers_[side] =
          std::make_unique<KDL::ChainFkSolverPos_recursive>(chains_[side]);
    }
  }

  geometry_msgs::msg::PoseStamped pose(
      int side, const std::vector<double>& q,
      const builtin_interfaces::msg::Time& stamp) const {
    KDL::JntArray joints(7);
    for (int j = 0; j < 7; ++j) {
      joints(j) = q.at(indices_[side][j]);
    }
    KDL::Frame frame;
    if (solvers_[side]->JntToCart(joints, frame) < 0) {
      throw std::runtime_error("FK failed");
    }
    geometry_msgs::msg::PoseStamped out;
    out.header.stamp = stamp;
    out.header.frame_id = base_;
    out.pose.position.x = frame.p.x();
    out.pose.position.y = frame.p.y();
    out.pose.position.z = frame.p.z();
    frame.M.GetQuaternion(
        out.pose.orientation.x,
        out.pose.orientation.y,
        out.pose.orientation.z,
        out.pose.orientation.w);
    return out;
  }

  std::vector<geometry_msgs::msg::TransformStamped> transforms(
      int side, const std::vector<double>& q,
      const builtin_interfaces::msg::Time& stamp) const {
    std::vector<geometry_msgs::msg::TransformStamped> out;
    std::string parent = base_;
    int joint = 0;
    for (const auto& segment : chains_[side].segments) {
      double value = segment.getJoint().getType() == KDL::Joint::None
                         ? 0.0
                         : q.at(indices_[side][joint++]);
      auto frame = segment.pose(value);
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = stamp;
      t.header.frame_id = parent;
      t.child_frame_id = segment.getName();
      t.transform.translation.x = frame.p.x();
      t.transform.translation.y = frame.p.y();
      t.transform.translation.z = frame.p.z();
      frame.M.GetQuaternion(
          t.transform.rotation.x,
          t.transform.rotation.y,
          t.transform.rotation.z,
          t.transform.rotation.w);
      parent = t.child_frame_id;
      out.push_back(t);
    }
    return out;
  }

 private:
  std::string base_;
  std::array<KDL::Chain, 2> chains_;
  std::array<std::vector<int>, 2> indices_;
  std::array<std::unique_ptr<KDL::ChainFkSolverPos_recursive>, 2> solvers_;
};

}  // namespace g1d

# Project RoboOrchard
#
# Copyright (c) 2024-2026 Horizon Robotics. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#       http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
# implied. See the License for the specific language governing
# permissions and limitations under the License.

"""Configuration and launch contract tests for robo_orchard_g1d_ros2."""

import importlib.util
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

PKG_DIR = Path(__file__).resolve().parents[1]


def test_default_driver_config_contract():
    cfg = yaml.safe_load((PKG_DIR / "config" / "g1d_driver.yaml").read_text())
    params = cfg["g1d_driver"]["ros__parameters"]
    assert params["has_gripper"] is True
    assert params["has_head"] is True
    assert params["release_motion_mode"] is False
    assert params["enabled_side"] == "both"
    assert params["auto_enable_side"] == "both"
    assert params["auto_enable_waist"] is False
    assert params["auto_enable_head"] is False
    assert params["gripper_velocity_rad_s"] == 20.0
    assert params["gripper_max_tracking_error_rad"] == 0.45
    assert params["gripper_kp"] == 5.0
    assert params["gripper_kd"] == 0.05
    assert params["gripper_lower_rad"] == [-0.3, -0.3]
    assert params["gripper_upper_rad"] == [5.4, 5.4]
    assert "left_reset_joint_position" not in params
    assert "right_reset_joint_position" not in params
    assert params["waist_reset_joint_position"] == [0.0, 0.0]
    assert params["head_reset_joint_position"] == [0.0, 0.0]
    assert params["reset_goal_tolerance_rad"] == 0.08
    assert params["reset_gripper_goal_tolerance_rad"] == 0.15
    assert params["reset_timeout_s"] == 20.0
    assert params["waist_joint_names"] == [
        "waist_yaw_joint",
        "waist_pitch_joint",
    ]
    assert params["head_joint_names"] == ["neck_pitch_joint", "neck_yaw_joint"]
    assert params["lift_joint_name"] == "lift_joint"
    assert params["lift_kp"] == 12.0


def test_driver_launch_declares_expected_arguments_and_node(monkeypatch):
    launch_path = PKG_DIR / "launch" / "g1d_driver.launch.py"
    spec = importlib.util.spec_from_file_location(
        "g1d_driver_launch", launch_path
    )
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setattr(
        "ament_index_python.packages.get_package_share_directory",
        lambda name: str(PKG_DIR),
    )
    spec.loader.exec_module(module)
    desc = module.generate_launch_description()
    assert isinstance(desc, LaunchDescription)

    declared = {
        entity.name
        for entity in desc.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert {
        "config_file",
        "interface",
        "robot_description_file",
        "has_gripper",
        "has_head",
        "release_motion_mode",
        "enabled_side",
        "auto_enable_side",
        "auto_enable_waist",
        "auto_enable_head",
    }.issubset(declared)

    nodes = [entity for entity in desc.entities if isinstance(entity, Node)]
    assert len(nodes) == 1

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

from __future__ import annotations
import math
import re
import sys
from pathlib import Path

import pytest
import yaml
from launch_stubs import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    Node,
    load_launch_module,
)

PACKAGE_DIR = Path(__file__).resolve().parents[1]
CONTROL_MANAGER_DIR = PACKAGE_DIR.parent / "robo_orchard_control_manager_ros2"
G1D_CONTROL_HEADER = (
    PACKAGE_DIR.parent
    / "robo_orchard_g1d_ros2"
    / "include"
    / "robo_orchard_g1d_ros2"
    / "control.hpp"
)
for _dir in (str(PACKAGE_DIR), str(CONTROL_MANAGER_DIR)):
    if _dir not in sys.path:
        sys.path.insert(0, _dir)

import test_feetech_teleop as teleop_test  # noqa: E402

from robo_orchard_control_manager_ros2.config import (  # noqa: E402
    load_control_manager_config,
)


class _Context(dict):
    def perform_substitution(self, substitution):
        return substitution.perform(self)


def _load_g1d_launch():
    launch_path = PACKAGE_DIR / "launch" / "g1d_feetech_teleop.launch.py"
    module = load_launch_module(launch_path, "g1d_feetech_teleop_launch")
    return module.generate_launch_description()


def _parse_driver_arm_limits() -> tuple[float, list[float], list[float]]:
    header_text = G1D_CONTROL_HEADER.read_text(encoding="utf-8")
    margin_match = re.search(
        r"kArmCommandMarginRad\s*=\s*([0-9.+-eE]+);", header_text
    )
    assert margin_match is not None
    margin = float(margin_match.group(1))

    def parse_array(name: str) -> list[float]:
        match = re.search(
            rf"{name}\{{([^}}]+)\}};", header_text, flags=re.DOTALL
        )
        assert match is not None
        return [float(tok.strip()) for tok in match.group(1).split(",")]

    return margin, parse_array("kLower"), parse_array("kUpper")


def test_g1d_feetech_launch_topology_and_optional_driver():
    desc = _load_g1d_launch()
    defaults = {
        entity.name: entity.default_value
        for entity in desc.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert defaults["start_driver"] == "true"
    assert defaults["enable_left"] == "true"
    assert defaults["enable_right"] == "true"
    assert defaults["has_gripper"] == "true"
    assert defaults["has_head"] == "true"
    assert defaults["release_motion_mode"] == "false"
    assert defaults["enabled_side"] == "both"
    assert defaults["auto_enable_side"] == "both"
    assert defaults["auto_enable_waist"] == "false"
    assert defaults["auto_enable_head"] == "false"
    assert defaults["left_reset_joint_position"] == ""
    assert defaults["right_reset_joint_position"] == ""
    assert defaults["waist_reset_joint_position"] == ""
    assert defaults["head_reset_joint_position"] == ""
    assert defaults["enable_keyboard"] == "false"

    for required in (
        "bridge_config_file",
        "left_teleop_config_file",
        "right_teleop_config_file",
        "control_manager_config_file",
    ):
        assert required in defaults
        assert defaults[required] is None

    assert not any(
        isinstance(entity, IncludeLaunchDescription)
        for entity in desc.entities
    )
    groups = [
        entity for entity in desc.entities if isinstance(entity, GroupAction)
    ]
    assert len(groups) == 2
    assert all(
        group.scoped is True and len(group.actions) == 1 for group in groups
    )

    driver_include, bridge_include = (group.actions[0] for group in groups)
    assert isinstance(driver_include, IncludeLaunchDescription)
    assert isinstance(bridge_include, IncludeLaunchDescription)
    driver_loc = driver_include.source.location.substitutions
    assert driver_loc[0].package == "robo_orchard_g1d_ros2"
    assert driver_loc[1:] == ["launch", "g1d_driver.launch.py"]
    assert driver_include.condition.evaluate(_Context(defaults))
    assert not driver_include.condition.evaluate(
        _Context(defaults, start_driver="false")
    )

    bridge_loc = bridge_include.source.location.substitutions
    assert bridge_loc[0].package == "robo_orchard_teleop_ros2"
    assert bridge_loc[1:] == ["launch", "feetech_bridge.launch.py"]
    assert bridge_include.condition is None

    nodes = [entity for entity in desc.entities if isinstance(entity, Node)]
    by_name = {node.kwargs["name"]: node for node in nodes}
    assert set(by_name) == {
        "feetech_left_g1d_teleop_node",
        "feetech_right_g1d_teleop_node",
        "control_manager",
    }

    for side in ("left", "right"):
        node = by_name[f"feetech_{side}_g1d_teleop_node"]
        assert node.kwargs["executable"] == "feetech_joint_teleop_node"
        assert node.kwargs["condition"].evaluate(_Context(defaults))
        assert not node.kwargs["condition"].evaluate(
            _Context(defaults, **{f"enable_{side}": "false"})
        )

    manager = by_name["control_manager"]
    assert manager.kwargs["package"] == "robo_orchard_control_manager_ros2"
    assert manager.kwargs["namespace"] == "/robot/control"


@pytest.mark.parametrize("side", ["left", "right"])
def test_g1d_teleop_example_configs_match_node_and_driver_schema(side: str):
    cfg_path = (
        PACKAGE_DIR / "config" / f"feetech_g1d_{side}_teleop.example.yaml"
    )
    raw = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    node_key = f"feetech_{side}_g1d_teleop_node"
    assert list(raw) == [node_key]
    params = raw[node_key]["ros__parameters"]

    teleop_mod = teleop_test._load_teleop_module()
    with teleop_test._teleop_node(
        teleop_mod, teleop_test._Clock()
    ) as teleop_node:
        assert set(params) == set(teleop_node._parameters)

    assert params["leader_topic"] == "/feetech_bridge/joint_state"
    assert params["follower_topic"] == f"/robot/{side}/joint_state"
    assert params["output_topic"] == f"/feetech_teleop/joint_{side}"
    assert params["state_topic"] == f"/feetech_teleop/{side}/state"
    assert params["has_gripper"] is True
    assert len(params["leader_joint_names"]) == 8
    assert params["follower_joint_names"] == [
        f"{side}_shoulder_pitch_joint",
        f"{side}_shoulder_roll_joint",
        f"{side}_shoulder_yaw_joint",
        f"{side}_elbow_joint",
        f"{side}_wrist_roll_joint",
        f"{side}_wrist_pitch_joint",
        f"{side}_wrist_yaw_joint",
        f"{side}_gripper_joint",
    ]
    assert all(math.isnan(v) for v in params["joint_offsets_rad"])

    margin, k_lower, k_upper = _parse_driver_arm_limits()
    arm_slice = slice(0, 7) if side == "left" else slice(7, 14)
    expected_lower = [val + margin for val in k_lower[arm_slice]]
    expected_upper = [val - margin for val in k_upper[arm_slice]]
    assert params["joint_lower_limits_rad"][:7] == pytest.approx(
        expected_lower
    )
    assert params["joint_upper_limits_rad"][:7] == pytest.approx(
        expected_upper
    )
    assert params["joint_lower_limits_rad"][-1] == pytest.approx(-0.3)
    assert params["joint_upper_limits_rad"][-1] == pytest.approx(5.4)
    assert params["gripper_max_step_rad"] == pytest.approx(6.0)
    assert params["gripper_max_velocity_rad_s"] == pytest.approx(20.0)
    assert params["gripper_max_acceleration_rad_s2"] == pytest.approx(120.0)
    assert (
        params["gripper_haptic_effort_topic"] == "/feetech_bridge/effort_cmd"
    )
    assert params["gripper_close_direction"] == pytest.approx(-1.0)
    assert params["gripper_haptic_deadband_rad"] == pytest.approx(0.25)
    assert params["gripper_haptic_stiffness_raw_per_rad"] == pytest.approx(
        730.0
    )
    assert params["gripper_haptic_max_effort_raw"] == pytest.approx(220.0)

    # Calibrating joint_offsets_rad must allow clean startup.
    calibrated = dict(params, joint_offsets_rad=[0.0] * 8)
    with teleop_test._teleop_node(
        teleop_mod, teleop_test._Clock(), **calibrated
    ) as running_node:
        assert running_node._mapper.arm_joint_count == 7


def test_g1d_control_manager_example_configs_validate_against_schema():
    pico_cfg = load_control_manager_config(
        PACKAGE_DIR / "config" / "g1d_pico_control_manager.example.yaml"
    )
    pico_by_name = {channel.name: channel for channel in pico_cfg.channels}
    assert set(pico_by_name) == {
        "left_arm",
        "right_arm",
        "lift",
        "chassis_teleop",
    }
    assert pico_by_name["left_arm"].override_topic == "/g1d_teleop/joint_left"
    assert (
        pico_by_name["right_arm"].override_topic == "/g1d_teleop/joint_right"
    )
    assert pico_by_name["left_arm"].output_topic == "/robot/left/joint_cmd"
    assert pico_by_name["right_arm"].output_topic == "/robot/right/joint_cmd"
    assert pico_by_name["lift"].output_topic == "/lift/joint_cmd"
    assert pico_by_name["chassis_teleop"].msg_type == "geometry_msgs/msg/Twist"
    assert pico_by_name["chassis_teleop"].output_topic == "/chassis/cmd_vel"

    feetech_cfg = load_control_manager_config(
        PACKAGE_DIR / "config" / "g1d_feetech_control_manager.example.yaml"
    )
    feetech_by_name = {
        channel.name: channel for channel in feetech_cfg.channels
    }
    assert set(feetech_by_name) == {"left_arm", "right_arm"}
    assert (
        feetech_by_name["left_arm"].override_topic
        == "/feetech_teleop/joint_left"
    )
    assert (
        feetech_by_name["right_arm"].override_topic
        == "/feetech_teleop/joint_right"
    )
    assert feetech_by_name["left_arm"].output_topic == "/robot/left/joint_cmd"
    assert (
        feetech_by_name["right_arm"].output_topic == "/robot/right/joint_cmd"
    )
    for cfg in (pico_cfg, feetech_cfg):
        assert cfg.enable_services == [
            "/robot/left/enable_ctrl",
            "/robot/right/enable_ctrl",
        ]
        assert cfg.reset_services == [
            "/robot/left/reset_ctrl",
            "/robot/right/reset_ctrl",
        ]


def test_g1d_feetech_launch_isolates_nested_config_file_arguments():
    desc = _load_g1d_launch()
    defaults = {
        entity.name: entity.default_value
        for entity in desc.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    parent_ctx = _Context(
        defaults,
        driver_config_file="/tmp/g1d_driver.yaml",
        bridge_config_file="/tmp/feetech_bridge.yaml",
        enable_keyboard="true",
        keyboard_config_file="/tmp/sayo_cm6k.yaml",
        left_teleop_config_file="/tmp/left_teleop.yaml",
        right_teleop_config_file="/tmp/right_teleop.yaml",
        control_manager_config_file="/tmp/control_manager.json",
    )

    groups = [
        entity for entity in desc.entities if isinstance(entity, GroupAction)
    ]
    driver_group, bridge_group = groups
    assert driver_group.scoped is True
    assert bridge_group.scoped is True

    driver_ctx = _Context(parent_ctx)
    for name, value in driver_group.actions[0].launch_arguments:
        driver_ctx[name] = value.perform(parent_ctx)

    bridge_ctx = _Context(parent_ctx)
    for name, value in bridge_group.actions[0].launch_arguments:
        bridge_ctx[name] = value.perform(parent_ctx)

    bridge_desc = load_launch_module(
        PACKAGE_DIR / "launch" / "feetech_bridge.launch.py",
        "feetech_bridge_nested_launch",
    ).generate_launch_description()
    keyboard_group = next(
        entity
        for entity in bridge_desc.entities
        if isinstance(entity, GroupAction)
    )
    assert keyboard_group.scoped is True
    keyboard_ctx = _Context(bridge_ctx)
    for name, value in keyboard_group.actions[0].launch_arguments:
        keyboard_ctx[name] = value.perform(bridge_ctx)

    keyboard_desc = load_launch_module(
        PACKAGE_DIR / "launch" / "teleop_keyboard.launch.py",
        "teleop_keyboard_nested_launch",
    ).generate_launch_description()
    keyboard_node = next(
        entity for entity in keyboard_desc.entities if isinstance(entity, Node)
    )
    bridge_node = next(
        entity for entity in bridge_desc.entities if isinstance(entity, Node)
    )

    assert driver_ctx["config_file"] == "/tmp/g1d_driver.yaml"
    assert driver_ctx["has_gripper"] == "true"
    assert driver_ctx["has_head"] == "true"
    assert driver_ctx["release_motion_mode"] == "false"
    assert (
        bridge_node.kwargs["parameters"][0].perform(bridge_ctx)
        == "/tmp/feetech_bridge.yaml"
    )
    assert (
        keyboard_node.kwargs["parameters"][0].perform(keyboard_ctx)
        == "/tmp/sayo_cm6k.yaml"
    )
    assert "config_file" not in parent_ctx


def test_g1d_feetech_launch_forwards_7dof_flange_only_driver_arguments():
    desc = _load_g1d_launch()
    defaults = {
        entity.name: entity.default_value
        for entity in desc.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    parent_ctx = _Context(
        defaults,
        interface="eth0",
        robot_description_file="/tmp/g1d_7dof.urdf",
        has_gripper="false",
        has_head="false",
        release_motion_mode="true",
        enabled_side="left",
        auto_enable_side="left",
        auto_enable_waist="true",
        auto_enable_head="true",
        left_reset_joint_position="[0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]",
        right_reset_joint_position="[0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]",
        waist_reset_joint_position="[0.05, 0.0]",
        head_reset_joint_position="[0.0, 0.1]",
    )
    driver_group = next(
        entity for entity in desc.entities if isinstance(entity, GroupAction)
    )
    forwarded = {
        name: value.perform(parent_ctx)
        for name, value in driver_group.actions[0].launch_arguments
    }
    assert forwarded["interface"] == "eth0"
    assert forwarded["robot_description_file"] == "/tmp/g1d_7dof.urdf"
    assert forwarded["has_gripper"] == "false"
    assert forwarded["has_head"] == "false"
    assert forwarded["release_motion_mode"] == "true"
    assert forwarded["enabled_side"] == "left"
    assert forwarded["auto_enable_side"] == "left"
    assert forwarded["auto_enable_waist"] == "true"
    assert forwarded["auto_enable_head"] == "true"
    assert (
        forwarded["left_reset_joint_position"]
        == "[0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]"
    )
    assert (
        forwarded["right_reset_joint_position"]
        == "[0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]"
    )
    assert forwarded["waist_reset_joint_position"] == "[0.05, 0.0]"
    assert forwarded["head_reset_joint_position"] == "[0.0, 0.1]"

    manager_node = next(
        entity
        for entity in desc.entities
        if isinstance(entity, Node)
        and entity.kwargs["executable"] == "control_manager_node"
    )
    assert defaults["start_control_manager"] == "true"
    assert manager_node.kwargs["condition"].evaluate(_Context(defaults))
    assert not manager_node.kwargs["condition"].evaluate(
        _Context(defaults, start_control_manager="false")
    )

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
from pathlib import Path
from typing import List

from launch_stubs import (
    DeclareLaunchArgument,
    Node,
    OpaqueFunction,
    load_launch_module,
)

LAUNCH_PATH = (
    Path(__file__).resolve().parents[1]
    / "launch"
    / "marvin_pico_teleop.launch.py"
)


def _driver_node(**overrides):
    description = load_launch_module(
        LAUNCH_PATH, "marvin_pico_driver_launch"
    ).generate_launch_description()
    context = {
        entity.name: entity.default_value
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    context.update(overrides)
    expanded = []
    for entity in description.entities:
        if isinstance(entity, OpaqueFunction):
            expanded.extend(entity.function(context, *entity.args))
        else:
            expanded.append(entity)
    return next(
        entity
        for entity in expanded
        if isinstance(entity, Node)
        and entity.kwargs.get("executable") == "marvin_driver_node"
    )


def test_marvin_launch_starts_driver_node_directly():
    default_driver = _driver_node()
    assert default_driver.kwargs["package"] == "robo_orchard_marvin_ros2"
    assert default_driver.kwargs["name"] == "marvin_driver_node"
    assert default_driver.kwargs["parameters"][0].name == "driver_config_file"
    default_overrides = default_driver.kwargs["parameters"][1]
    assert default_overrides["auto_enable_side"].name == "auto_enable_side"
    assert default_overrides["auto_enable_mode"].name == "auto_enable_mode"
    assert "left_reset_joint_position" not in default_overrides
    assert "right_reset_joint_position" not in default_overrides

    driver = _driver_node(
        left_reset_joint_position="[0.1, 0.2, 0.3, -1.5, 0.5, -0.1, 0.0]",
        right_reset_joint_position="[-0.1, 0.2, -0.3, -1.5, -0.5, -0.1, 0.0]",
    )
    overrides = driver.kwargs["parameters"][1]
    left_reset = overrides["left_reset_joint_position"]
    right_reset = overrides["right_reset_joint_position"]
    assert left_reset.value.name == "left_reset_joint_position"
    assert left_reset.value_type == List[float]
    assert right_reset.value.name == "right_reset_joint_position"
    assert right_reset.value_type == List[float]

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
import importlib.util
import json
import sys
import types
from pathlib import Path
from typing import List

import pytest
import yaml
from launch_stubs import (
    IncludeLaunchDescription as _IncludeLaunchDescription,
    PythonLaunchDescriptionSource as _PythonLaunchDescriptionSource,
)

LAUNCH_PATH = (
    Path(__file__).resolve().parents[1]
    / "launch"
    / "piper_pico_teleop_compat.launch.py"
)


class _LaunchDescription:
    def __init__(self, entities):
        self.entities = list(entities)


class _DeclareLaunchArgument:
    def __init__(self, name, default_value=None, description=""):
        self.name = name
        self.default_value = default_value
        self.description = description


class _LaunchConfiguration:
    def __init__(self, name):
        self.name = name

    def perform(self, context):
        return context[self.name]


class _OpaqueFunction:
    def __init__(self, function, args=()):
        self.function = function
        self.args = args


class _PathJoinSubstitution:
    def __init__(self, substitutions):
        self.substitutions = list(substitutions)


class _FindPackageShare:
    def __init__(self, package):
        self.package = package


class _ParameterValue:
    def __init__(self, value, value_type=None):
        self.value = value
        self.value_type = value_type


class _Node:
    def __init__(self, **kwargs):
        self.kwargs = kwargs


def _load_module(launch_path=LAUNCH_PATH):
    launch_module = types.ModuleType("launch")
    launch_module.LaunchDescription = _LaunchDescription
    launch_actions = types.ModuleType("launch.actions")
    launch_actions.DeclareLaunchArgument = _DeclareLaunchArgument
    launch_actions.IncludeLaunchDescription = _IncludeLaunchDescription
    launch_actions.OpaqueFunction = _OpaqueFunction
    launch_sources = types.ModuleType("launch.launch_description_sources")
    launch_sources.PythonLaunchDescriptionSource = (
        _PythonLaunchDescriptionSource
    )
    launch_substitutions = types.ModuleType("launch.substitutions")
    launch_substitutions.LaunchConfiguration = _LaunchConfiguration
    launch_substitutions.PathJoinSubstitution = _PathJoinSubstitution
    launch_ros_module = types.ModuleType("launch_ros")
    launch_ros_actions = types.ModuleType("launch_ros.actions")
    launch_ros_actions.Node = _Node
    launch_ros_substitutions = types.ModuleType("launch_ros.substitutions")
    launch_ros_substitutions.FindPackageShare = _FindPackageShare
    launch_ros_param_desc = types.ModuleType(
        "launch_ros.parameter_descriptions"
    )
    launch_ros_param_desc.ParameterValue = _ParameterValue

    saved_modules = {
        name: sys.modules.get(name)
        for name in (
            "launch",
            "launch.actions",
            "launch.launch_description_sources",
            "launch.substitutions",
            "launch_ros",
            "launch_ros.actions",
            "launch_ros.substitutions",
            "launch_ros.parameter_descriptions",
        )
    }
    sys.modules["launch"] = launch_module
    sys.modules["launch.actions"] = launch_actions
    sys.modules["launch.launch_description_sources"] = launch_sources
    sys.modules["launch.substitutions"] = launch_substitutions
    sys.modules["launch_ros"] = launch_ros_module
    sys.modules["launch_ros.actions"] = launch_ros_actions
    sys.modules["launch_ros.substitutions"] = launch_ros_substitutions
    sys.modules["launch_ros.parameter_descriptions"] = launch_ros_param_desc

    spec = importlib.util.spec_from_file_location(
        "piper_pico_teleop_compat_launch", launch_path
    )
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)

    for name, saved in saved_modules.items():
        if saved is None:
            sys.modules.pop(name, None)
        else:
            sys.modules[name] = saved

    return module


def _expand_entities(description, **overrides):
    context = {
        entity.name: entity.default_value
        for entity in description.entities
        if isinstance(entity, _DeclareLaunchArgument)
    }
    context.update(overrides)
    expanded = []
    for entity in description.entities:
        if isinstance(entity, _OpaqueFunction):
            expanded.extend(entity.function(context, *entity.args))
        else:
            expanded.append(entity)
    return expanded


@pytest.mark.parametrize(
    "launch_name",
    [
        "piper_control_compat.launch.py",
        "piper_aloha_compat.launch.py",
        "piper_aloha_raw_compat.launch.py",
        "piper_dagger_compat.launch.py",
        "piper_pico_dagger_compat.launch.py",
        "piper_pico_teleop_compat.launch.py",
    ],
)
def test_all_piper_launches_share_each_sides_joint_names(launch_name):
    description = _load_module(
        LAUNCH_PATH.with_name(launch_name)
    ).generate_launch_description()
    arguments = {
        entity.name: entity
        for entity in description.entities
        if isinstance(entity, _DeclareLaunchArgument)
    }
    for side in ("left", "right"):
        names = yaml.safe_load(arguments[f"{side}_joint_names"].default_value)
        assert names == [f"{side}_joint{index}" for index in range(1, 7)] + [
            f"{side}_gripper"
        ]
    includes = [
        entity
        for entity in description.entities
        if isinstance(entity, _IncludeLaunchDescription)
    ]
    if launch_name == "piper_aloha_compat.launch.py":
        assert len(includes) == 1
        assert includes[0].source.location.substitutions[-1] == (
            "piper_dagger_compat.launch.py"
        )
        forwarded = dict(includes[0].launch_arguments)
        for side in ("left", "right"):
            assert forwarded[f"{side}_joint_names"].name == (
                f"{side}_joint_names"
            )
        description = _load_module(
            LAUNCH_PATH.with_name("piper_dagger_compat.launch.py")
        ).generate_launch_description()
    drivers = [
        entity
        for entity in _expand_entities(description)
        if isinstance(entity, _Node)
        and entity.kwargs["package"] == "robo_orchard_piper_ros2"
    ]
    assert len(drivers) >= 2
    for driver in drivers:
        side = "left" if "left" in driver.kwargs["namespace"] else "right"
        names = driver.kwargs["parameters"][0]["joint_names"]
        assert isinstance(names, _ParameterValue)
        assert names.value_type == List[str]
        assert names.value.name == f"{side}_joint_names"
    for entity in description.entities:
        if (
            isinstance(entity, _Node)
            and entity.kwargs["executable"] == "piper_pico_vr_teleop"
        ):
            for side in ("left", "right"):
                names = entity.kwargs["parameters"][0][f"{side}_joint_names"]
                assert isinstance(names, _ParameterValue)
                assert names.value_type == List[str]
                assert names.value.name == f"{side}_joint_names"


@pytest.mark.parametrize(
    "names",
    [
        ["shoulder", "upper", "elbow", "forearm", "wrist", "tool", "opening"],
        ["true", "false", "123", "null", "on", "off", "axis: tool"],
        ["joint6", "joint5", "joint4", "joint3", "joint2", "joint1", "joint7"],
    ],
)
def test_joint_names_survive_ros_parameter_evaluation(names):
    launch = pytest.importorskip("launch")
    descriptions = pytest.importorskip("launch_ros.parameter_descriptions")
    substitutions = pytest.importorskip("launch.substitutions")
    if not getattr(launch, "__file__", None):
        pytest.skip("Requires the real ROS launch runtime, not test doubles")
    context = launch.LaunchContext()
    context.launch_configurations["joint_names"] = json.dumps(names)
    value = descriptions.ParameterValue(
        substitutions.LaunchConfiguration("joint_names"),
        value_type=List[str],
    )

    assert list(value.evaluate(context)) == names


def test_launch_starts_bridge_teleop_and_both_arm_controllers():
    module = _load_module()

    description = module.generate_launch_description()

    nodes = [
        entity
        for entity in _expand_entities(description)
        if isinstance(entity, _Node)
    ]
    names = [node.kwargs["name"] for node in nodes]

    assert "pico_bridge" in names
    assert "piper_pico_vr_teleop" in names
    assert "robot_right_single_controller" in names
    assert "robot_left_single_controller" in names
    assert names.count("control_manager") == 1

    arguments = {
        entity.name: entity
        for entity in description.entities
        if isinstance(entity, _DeclareLaunchArgument)
    }
    assert arguments["operator_input_source"].default_value == "pico"
    assert arguments["keyboard_control_side"].default_value == "both"
    assert arguments["keyboard_activation_topic"].default_value == (
        "/teleop/activation/state"
    )
    assert arguments["keyboard_reset_topic"].default_value == "/teleop/reset"
    assert arguments["keyboard_activation_timeout_s"].default_value == "0.2"
    assert "control_manager_config_file" in arguments


def test_launch_wires_reset_joint_position_to_controllers():
    module = _load_module()

    description = module.generate_launch_description()
    arguments = {
        entity.name: entity
        for entity in description.entities
        if isinstance(entity, _DeclareLaunchArgument)
    }
    assert arguments["left_reset_joint_position"].default_value == ""
    assert arguments["right_reset_joint_position"].default_value == ""
    default_nodes = [
        entity
        for entity in _expand_entities(description)
        if isinstance(entity, _Node)
    ]
    for name in (
        "robot_left_single_controller",
        "robot_right_single_controller",
    ):
        controller = next(
            node for node in default_nodes if node.kwargs["name"] == name
        )
        assert "reset_joint_position" not in controller.kwargs["parameters"][0]

    nodes = [
        entity
        for entity in _expand_entities(
            description,
            left_reset_joint_position="[0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]",
            right_reset_joint_position="[0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]",
        )
        if isinstance(entity, _Node)
    ]
    left = next(
        node
        for node in nodes
        if node.kwargs["name"] == "robot_left_single_controller"
    )
    right = next(
        node
        for node in nodes
        if node.kwargs["name"] == "robot_right_single_controller"
    )

    left_reset = left.kwargs["parameters"][0]["reset_joint_position"]
    right_reset = right.kwargs["parameters"][0]["reset_joint_position"]

    assert left_reset.value.name == "left_reset_joint_position"
    assert left_reset.value_type == List[float]
    assert right_reset.value.name == "right_reset_joint_position"
    assert right_reset.value_type == List[float]


def test_launch_routes_pico_override_through_control_manager():
    module = _load_module()

    description = module.generate_launch_description()
    nodes = [
        entity
        for entity in _expand_entities(description)
        if isinstance(entity, _Node)
    ]
    teleop_node = next(
        node for node in nodes if node.kwargs["name"] == "piper_pico_vr_teleop"
    )
    right_controller = next(
        node
        for node in nodes
        if node.kwargs["name"] == "robot_right_single_controller"
    )
    left_controller = next(
        node
        for node in nodes
        if node.kwargs["name"] == "robot_left_single_controller"
    )
    manager = next(
        node for node in nodes if node.kwargs["name"] == "control_manager"
    )

    assert (
        "/robot/left/joint_cmd",
        "/pico_teleop/joint_left",
    ) in teleop_node.kwargs["remappings"]
    assert (
        "/robot/right/joint_cmd",
        "/pico_teleop/joint_right",
    ) in teleop_node.kwargs["remappings"]
    assert not any(
        source == "/robot/right/joint_cmd"
        for source, _ in right_controller.kwargs["remappings"]
    )
    assert not any(
        source == "/robot/left/joint_cmd"
        for source, _ in left_controller.kwargs["remappings"]
    )
    assert manager.kwargs["package"] == ("robo_orchard_control_manager_ros2")
    parameters = teleop_node.kwargs["parameters"]
    assert parameters[0]["ee_link_name"] == "link6"
    assert parameters[0]["reset_service"] == "/robot/control/reset"
    assert parameters[0]["operator_input_source"].name == (
        "operator_input_source"
    )
    assert parameters[0]["keyboard_control_side"].name == (
        "keyboard_control_side"
    )
    assert parameters[0]["keyboard_activation_topic"].name == (
        "keyboard_activation_topic"
    )
    assert parameters[0]["keyboard_reset_topic"].name == (
        "keyboard_reset_topic"
    )
    keyboard_timeout = parameters[0]["keyboard_activation_timeout_s"]
    assert keyboard_timeout.value.name == "keyboard_activation_timeout_s"
    assert keyboard_timeout.value_type is float


def test_launch_routes_arm_feedback_to_puppet_topics():
    module = _load_module()

    description = module.generate_launch_description()
    nodes = [
        entity
        for entity in _expand_entities(description)
        if isinstance(entity, _Node)
    ]
    teleop_node = next(
        node for node in nodes if node.kwargs["name"] == "piper_pico_vr_teleop"
    )
    right_controller = next(
        node
        for node in nodes
        if node.kwargs["name"] == "robot_right_single_controller"
    )
    left_controller = next(
        node
        for node in nodes
        if node.kwargs["name"] == "robot_left_single_controller"
    )

    left_remappings = left_controller.kwargs["remappings"]
    right_remappings = right_controller.kwargs["remappings"]
    teleop_remappings = teleop_node.kwargs["remappings"]

    assert (
        "/robot/left/status",
        "/puppet/status_left",
    ) in left_remappings
    assert (
        "/robot/left/ee_pose",
        "/puppet/end_pose_left",
    ) in left_remappings
    assert (
        "/robot/left/joint_state",
        "/puppet/joint_left",
    ) in left_remappings
    assert (
        "/robot/right/status",
        "/puppet/status_right",
    ) in right_remappings
    assert (
        "/robot/right/ee_pose",
        "/puppet/end_pose_right",
    ) in right_remappings
    assert (
        "/robot/right/joint_state",
        "/puppet/joint_right",
    ) in right_remappings

    assert (
        "/robot/left/ee_pose",
        "/puppet/end_pose_left",
    ) in teleop_remappings
    assert (
        "/robot/left/joint_state",
        "/puppet/joint_left",
    ) in teleop_remappings
    assert (
        "/robot/right/ee_pose",
        "/puppet/end_pose_right",
    ) in teleop_remappings
    assert (
        "/robot/right/joint_state",
        "/puppet/joint_right",
    ) in teleop_remappings

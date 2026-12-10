# Project RoboOrchard
#
# Copyright (c) 2026 Horizon Robotics. All Rights Reserved.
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

import importlib.util
import sys
import types
from pathlib import Path
from typing import List

import yaml

PACKAGE_PATH = Path(__file__).parents[1]


class _Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class _LaunchConfiguration(_Action):
    def perform(self, context):
        return context.get(self.args[0], "")


def test_control_manager_example_wires_enable_and_reset_services():
    example = yaml.safe_load(
        (PACKAGE_PATH / "config/control_manager.example.yaml").read_text(
            encoding="utf-8"
        )
    )
    assert example["enable_services"] == [
        "/robot/left/enable_ctrl",
        "/robot/right/enable_ctrl",
    ]
    assert example["reset_services"] == [
        "/robot/left/reset_ctrl",
        "/robot/right/reset_ctrl",
    ]


def test_marvin_launch_declares_and_wires_reset_joint_positions(monkeypatch):
    modules = {
        "launch": {"LaunchDescription": _Action},
        "launch.actions": {
            "DeclareLaunchArgument": type(
                "DeclareLaunchArgument", (_Action,), {}
            ),
            "OpaqueFunction": type("OpaqueFunction", (_Action,), {}),
        },
        "launch.substitutions": {"LaunchConfiguration": _LaunchConfiguration},
        "launch_ros": {},
        "launch_ros.actions": {"Node": type("Node", (_Action,), {})},
        "launch_ros.parameter_descriptions": {"ParameterValue": _Action},
        "ament_index_python": {},
        "ament_index_python.packages": {
            "get_package_share_directory": lambda name: f"/share/{name}"
        },
    }
    for name, members in modules.items():
        stub = types.ModuleType(name)
        stub.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, stub)

    launch_path = PACKAGE_PATH / "launch/marvin_driver.launch.py"
    spec = importlib.util.spec_from_file_location("marvin_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    actions = module.generate_launch_description().args[0]
    declared = {
        action.args[0]: action.kwargs["default_value"]
        for action in actions
        if isinstance(action, module.DeclareLaunchArgument)
    }
    assert declared["left_reset_joint_position"] == ""
    assert declared["right_reset_joint_position"] == ""

    opaque = next(
        action
        for action in actions
        if isinstance(action, module.OpaqueFunction)
    )
    [default_node] = opaque.kwargs["function"](dict(declared))
    default_overrides = default_node.kwargs["parameters"][1]
    assert "left_reset_joint_position" not in default_overrides
    assert "right_reset_joint_position" not in default_overrides

    custom_context = dict(declared)
    custom_context["left_reset_joint_position"] = (
        "[0.0, 0.1, 0.0, -1.0, 0.0, 0.0, 0.0]"
    )
    custom_context["right_reset_joint_position"] = (
        "[0.0, 0.1, 0.0, -1.0, 0.0, 0.0, 0.0]"
    )
    [custom_node] = opaque.kwargs["function"](custom_context)
    overrides = custom_node.kwargs["parameters"][1]
    for param_name in (
        "left_reset_joint_position",
        "right_reset_joint_position",
    ):
        param_value = overrides[param_name]
        assert param_value.args[0].args == (param_name,)
        assert param_value.kwargs["value_type"] == List[float]

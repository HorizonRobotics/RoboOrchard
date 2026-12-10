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
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch_ros.actions import Node as LaunchNode

from robo_orchard_revo2_ros2.kinematics import (
    REVO2_JOINT_LIMITS_RAD,
    default_joint_names,
)

PKG_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = PKG_ROOT / "config" / "revo2_driver.example.yaml"
SINGLE_LAUNCH_PATH = PKG_ROOT / "launch" / "revo2_driver.launch.py"
DUAL_LAUNCH_PATH = PKG_ROOT / "launch" / "revo2_dual_driver.launch.py"
README_PATH = PKG_ROOT / "README.md"


def _load_launch_module(path: Path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_example_yaml_matches_driver_parameter_defaults() -> None:
    data = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))
    params = data["/**"]["ros__parameters"]
    assert params["hand_side"] == "left"
    assert params["baudrate"] == 460800
    assert params["slave_id"] == 0
    assert params["use_fake"] is False
    assert params["auto_enable"] is True
    assert params["poll_frequency_hz"] == 100.0
    assert params["command_speed"] == 800
    assert params["command_timeout_s"] == 0.4
    assert params["io_timeout_s"] == 0.05
    assert params["disconnect_after_failures"] == 3
    assert params["max_current_ma"] == 800
    assert params["turbo"] is True
    assert "reset_positions_rad" not in params
    assert params["joint_state_topic"] == "joint_states"
    assert params["joint_command_topic"] == "joint_cmd"
    assert params["status_topic"] == "status"


def test_single_launch_evaluates_default_and_custom_arguments() -> None:
    mod = _load_launch_module(SINGLE_LAUNCH_PATH)
    ld = mod.generate_launch_description()
    declared = {
        entity.name: entity.default_value[0].text
        for entity in ld.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert set(declared) == {
        "namespace",
        "hand_side",
        "serial_port",
        "baudrate",
        "slave_id",
        "use_fake",
        "auto_enable",
        "reset_joint_position",
        "config_file",
    }
    assert declared["reset_joint_position"] == ""

    opaque = next(e for e in ld.entities if isinstance(e, OpaqueFunction))
    ctx = LaunchContext()
    for name, default in declared.items():
        ctx.launch_configurations[name] = default
    ctx.launch_configurations["hand_side"] = "right"
    ctx.launch_configurations["serial_port"] = "/dev/ttyUSB0"
    ctx.launch_configurations["use_fake"] = "true"

    actions = opaque.execute(ctx)
    assert len(actions) == 1
    assert isinstance(actions[0], LaunchNode)
    actions[0]._perform_substitutions(ctx)
    default_loaded = yaml.safe_load(
        Path(actions[0]._Node__expanded_parameter_arguments[1][0]).read_text(
            encoding="utf-8"
        )
    )
    default_overrides = next(iter(default_loaded.values()))["ros__parameters"]
    assert "reset_joint_position" not in default_overrides

    # Non-empty baudrate/slave_id/reset_joint_position override config values.
    ctx_override = LaunchContext()
    for name, default in declared.items():
        ctx_override.launch_configurations[name] = default
    ctx_override.launch_configurations["baudrate"] = "1000000"
    ctx_override.launch_configurations["slave_id"] = "127"
    ctx_override.launch_configurations["reset_joint_position"] = (
        "[0.1, 0.4, 0.2, 0.2, 0.2, 0.2]"
    )
    override_actions = opaque.execute(ctx_override)
    assert len(override_actions) == 1
    override_actions[0]._perform_substitutions(ctx_override)
    override_loaded = yaml.safe_load(
        Path(
            override_actions[0]._Node__expanded_parameter_arguments[1][0]
        ).read_text(encoding="utf-8")
    )
    override_params = next(iter(override_loaded.values()))["ros__parameters"]
    assert override_params["reset_joint_position"] == [
        0.1,
        0.4,
        0.2,
        0.2,
        0.2,
        0.2,
    ]

    ctx_bad = LaunchContext()
    for name, default in declared.items():
        ctx_bad.launch_configurations[name] = default
    ctx_bad.launch_configurations["hand_side"] = "invalid"
    with pytest.raises(ValueError, match="hand_side"):
        opaque.execute(ctx_bad)

    for bad_reset in ("not_a_list", "[1.0, 'bad']"):
        ctx_bad_reset = LaunchContext()
        for name, default in declared.items():
            ctx_bad_reset.launch_configurations[name] = default
        ctx_bad_reset.launch_configurations["reset_joint_position"] = bad_reset
        bad_actions = opaque.execute(ctx_bad_reset)
        with pytest.raises((TypeError, ValueError)):
            bad_actions[0]._perform_substitutions(ctx_bad_reset)


def test_dual_launch_declares_left_and_right_namespaces() -> None:
    mod = _load_launch_module(DUAL_LAUNCH_PATH)
    ld = mod.generate_launch_description()
    declared = {
        entity.name: entity.default_value[0].text
        for entity in ld.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert declared["left_namespace"] == "/robot/left_hand"
    assert declared["right_namespace"] == "/robot/right_hand"
    assert declared["left_slave_id"] == "126"
    assert declared["right_slave_id"] == "127"
    assert declared["left_reset_joint_position"] == ""
    assert declared["right_reset_joint_position"] == ""

    includes = [
        e for e in ld.entities if isinstance(e, IncludeLaunchDescription)
    ]
    assert len(includes) == 2

    def _resolve_arg(include: IncludeLaunchDescription, key: str) -> str:
        ctx_check = LaunchContext()
        for name, default in declared.items():
            ctx_check.launch_configurations[name] = default
        ctx_check.launch_configurations["left_reset_joint_position"] = (
            "[0.1, 0.5, 0.0, 0.0, 0.0, 0.0]"
        )
        ctx_check.launch_configurations["right_reset_joint_position"] = (
            "[0.2, 0.6, 0.0, 0.0, 0.0, 0.0]"
        )
        for arg_name, subst in include.launch_arguments:
            resolved_name = (
                arg_name
                if isinstance(arg_name, str)
                else "".join(s.perform(ctx_check) for s in arg_name)
            )
            if resolved_name == key:
                if isinstance(subst, (list, tuple)):
                    return "".join(s.perform(ctx_check) for s in subst)
                return subst.perform(ctx_check)
        raise KeyError(key)

    assert (
        _resolve_arg(includes[0], "reset_joint_position")
        == "[0.1, 0.5, 0.0, 0.0, 0.0, 0.0]"
    )
    assert (
        _resolve_arg(includes[1], "reset_joint_position")
        == "[0.2, 0.6, 0.0, 0.0, 0.0, 0.0]"
    )

    opaque = next(e for e in ld.entities if isinstance(e, OpaqueFunction))
    ctx_missing = LaunchContext()
    for name, default in declared.items():
        ctx_missing.launch_configurations[name] = default
    with pytest.raises(RuntimeError, match="left_serial_port"):
        opaque.execute(ctx_missing)

    ctx_same = LaunchContext()
    for name, default in declared.items():
        ctx_same.launch_configurations[name] = default
    ctx_same.launch_configurations["left_serial_port"] = "/dev/ttyUSB0"
    ctx_same.launch_configurations["right_serial_port"] = "/dev/ttyUSB0"
    with pytest.raises(RuntimeError, match="distinct"):
        opaque.execute(ctx_same)

    ctx_fake = LaunchContext()
    for name, default in declared.items():
        ctx_fake.launch_configurations[name] = default
    ctx_fake.launch_configurations["use_fake"] = "true"
    assert opaque.execute(ctx_fake) == []


def test_readme_documents_sdk_launch_and_joint_conventions() -> None:
    readme = README_PATH.read_text(encoding="utf-8")
    assert "bc-stark-sdk==2.0.9" in readme
    assert "revo2_driver.launch.py" in readme
    assert "revo2_dual_driver.launch.py" in readme
    assert "config/revo2_driver.example.yaml" in readme
    assert "reset_joint_position" in readme
    assert "reset_positions_rad" not in readme
    for suffix in (
        name.removeprefix("left_") for name in default_joint_names("left")
    ):
        assert suffix in readme
    for upper in REVO2_JOINT_LIMITS_RAD:
        assert f"{upper:.5f}".rstrip("0").rstrip(".") in readme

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
import re
import sys
from pathlib import Path

import yaml
from launch_stubs import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    Node,
    load_launch_module,
)

PACKAGE_DIR = Path(__file__).resolve().parents[1]
if str(PACKAGE_DIR) not in sys.path:
    sys.path.insert(0, str(PACKAGE_DIR))

import test_feetech_bridge as bridge_test  # noqa: E402
import test_feetech_teleop as teleop_test  # noqa: E402


class _Context(dict):
    def perform_substitution(self, substitution):
        return substitution.perform(self)


def test_feetech_bridge_launch_wiring_and_optional_keyboard():
    launch_path = PACKAGE_DIR / "launch" / "feetech_bridge.launch.py"
    module = load_launch_module(launch_path, "feetech_bridge_launch")
    entities = module.generate_launch_description().entities
    defaults = {
        entity.name: entity.default_value
        for entity in entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert defaults["enable_keyboard"] == "false"
    assert "config_file" in defaults

    nodes = [entity for entity in entities if isinstance(entity, Node)]
    assert len(nodes) == 1
    assert nodes[0].kwargs["executable"] == "feetech_bridge_node"
    assert nodes[0].kwargs["name"] == "feetech_bridge_node"

    # Included launches must sit inside a scoped GroupAction so forwarding
    # config_file to teleop_keyboard.launch.py does not overwrite the bridge
    # config_file in the parent LaunchContext.
    assert not any(
        isinstance(entity, IncludeLaunchDescription) for entity in entities
    )
    groups = [entity for entity in entities if isinstance(entity, GroupAction)]
    assert len(groups) == 1
    assert groups[0].scoped is True
    assert len(groups[0].actions) == 1
    keyboard_include = groups[0].actions[0]
    assert isinstance(keyboard_include, IncludeLaunchDescription)

    default_ctx = _Context(defaults, config_file="/tmp/bridge.yaml")
    assert not keyboard_include.condition.evaluate(default_ctx)
    enabled_ctx = _Context(
        defaults,
        config_file="/tmp/bridge.yaml",
        enable_keyboard="true",
        keyboard_config_file="/tmp/keyboard.yaml",
    )
    assert keyboard_include.condition.evaluate(enabled_ctx)

    keyboard_module = load_launch_module(
        PACKAGE_DIR / "launch" / "teleop_keyboard.launch.py",
        "teleop_keyboard_launch",
    )
    child_ctx = _Context(enabled_ctx)
    if not groups[0].scoped:
        target_ctx = enabled_ctx
    else:
        target_ctx = child_ctx
    for arg_name, arg_value in keyboard_include.launch_arguments:
        target_ctx[arg_name] = arg_value.perform(enabled_ctx)
    keyboard_nodes = [
        entity
        for entity in keyboard_module.generate_launch_description().entities
        if isinstance(entity, Node)
    ]
    assert len(keyboard_nodes) == 1
    assert (
        keyboard_nodes[0].kwargs["parameters"][0].perform(target_ctx)
        == "/tmp/keyboard.yaml"
    )
    assert (
        nodes[0].kwargs["parameters"][0].perform(enabled_ctx)
        == "/tmp/bridge.yaml"
    )


def test_example_configs_match_declared_node_parameters():
    bridge_yaml = yaml.safe_load(
        (PACKAGE_DIR / "config" / "feetech_bridge.example.yaml").read_text(
            encoding="utf-8"
        )
    )
    assert list(bridge_yaml) == ["feetech_bridge_node"]
    bridge_params = set(bridge_yaml["feetech_bridge_node"]["ros__parameters"])

    bridge_mod = bridge_test._load_bridge_node_module()
    with bridge_test._bridge_node(bridge_mod) as (bridge_node, _):
        assert bridge_params == set(bridge_node._parameters)

    teleop_yaml = yaml.safe_load(
        (
            PACKAGE_DIR / "config" / "feetech_joint_teleop.example.yaml"
        ).read_text(encoding="utf-8")
    )
    assert list(teleop_yaml) == ["feetech_joint_teleop_node"]
    teleop_params = set(
        teleop_yaml["feetech_joint_teleop_node"]["ros__parameters"]
    )

    teleop_mod = teleop_test._load_teleop_module()
    with teleop_test._teleop_node(
        teleop_mod, teleop_test._Clock()
    ) as teleop_node:
        assert teleop_params == set(teleop_node._parameters)


def test_cmake_entrypoints_and_readme_links_are_consistent():
    cmake_text = (PACKAGE_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
    entrypoints = dict(
        re.findall(r'"([a-z0-9_]+)\|([a-z0-9_.]+)"', cmake_text)
    )
    assert entrypoints["feetech_bridge_node"] == (
        "robo_orchard_teleop_ros2.bridge.feetech.node"
    )
    assert entrypoints["feetech_joint_teleop_node"] == (
        "robo_orchard_teleop_ros2.bridge.feetech.teleop"
    )

    readme_path = PACKAGE_DIR / "README.md"
    readme_text = readme_path.read_text(encoding="utf-8")
    assert "feetech_bridge_node" in readme_text
    assert "feetech_joint_teleop_node" in readme_text
    assert "/feetech_bridge/joint_state" in readme_text

    # Every local markdown link in README.md must resolve on disk.
    for target in re.findall(r"\]\(([^)#]+)(?:#[^)]*)?\)", readme_text):
        if target.startswith(("http://", "https://")):
            continue
        resolved = (readme_path.parent / target).resolve()
        assert resolved.exists(), f"Broken README link target: {target}"

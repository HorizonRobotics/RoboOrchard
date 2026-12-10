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
from typing import Any, List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _parse_bool(raw: str) -> bool:
    normalized = raw.strip().lower()
    if normalized in ("true", "1", "yes", "on"):
        return True
    if normalized in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"Expected boolean launch value, got {raw!r}")


def _create_driver_node(context: Any) -> list[Node]:
    hand_side = LaunchConfiguration("hand_side").perform(context).strip()
    if hand_side not in ("left", "right"):
        raise ValueError("hand_side must be 'left' or 'right'")

    namespace = LaunchConfiguration("namespace").perform(context).strip()
    if not namespace:
        namespace = f"/robot/{hand_side}_hand"

    config_file = LaunchConfiguration("config_file").perform(context).strip()
    overrides: dict[str, Any] = {
        "hand_side": hand_side,
        "use_fake": _parse_bool(
            LaunchConfiguration("use_fake").perform(context)
        ),
        "auto_enable": _parse_bool(
            LaunchConfiguration("auto_enable").perform(context)
        ),
    }

    serial_port = LaunchConfiguration("serial_port").perform(context).strip()
    if serial_port:
        overrides["serial_port"] = serial_port

    baudrate = LaunchConfiguration("baudrate").perform(context).strip()
    if baudrate:
        overrides["baudrate"] = int(baudrate)

    slave_id = LaunchConfiguration("slave_id").perform(context).strip()
    if slave_id:
        overrides["slave_id"] = int(slave_id)

    if LaunchConfiguration("reset_joint_position").perform(context).strip():
        overrides["reset_joint_position"] = ParameterValue(
            LaunchConfiguration("reset_joint_position"),
            value_type=List[float],
        )

    parameters: list[Any] = []
    if config_file:
        parameters.append(config_file)
    parameters.append(overrides)

    return [
        Node(
            package="robo_orchard_revo2_ros2",
            executable="revo2_driver_node",
            name="revo2_driver_node",
            namespace=namespace,
            output="screen",
            emulate_tty=True,
            parameters=parameters,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Launch a single BrainCo Revo2 ROS 2 driver node."""
    default_config = str(
        Path(get_package_share_directory("robo_orchard_revo2_ros2"))
        / "config"
        / "revo2_driver.example.yaml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description=(
                    "Driver namespace. Empty defaults to "
                    "/robot/<hand_side>_hand."
                ),
            ),
            DeclareLaunchArgument(
                "hand_side",
                default_value="left",
                description="Target hand side: left or right.",
            ),
            DeclareLaunchArgument(
                "serial_port",
                default_value="",
                description=(
                    "RS-485 serial device path (e.g. /dev/ttyUSB0). "
                    "Empty uses config_file or SDK auto-detection."
                ),
            ),
            DeclareLaunchArgument(
                "baudrate",
                default_value="",
                description=(
                    "Modbus RS-485 baudrate in bps; empty uses config_file."
                ),
            ),
            DeclareLaunchArgument(
                "slave_id",
                default_value="",
                description=(
                    "Modbus slave ID; empty uses config_file, "
                    "0 selects 126/127."
                ),
            ),
            DeclareLaunchArgument(
                "use_fake",
                default_value="false",
                description="Use in-memory FakeRevo2Client without hardware.",
            ),
            DeclareLaunchArgument(
                "auto_enable",
                default_value="true",
                description="Accept JointState commands immediately on start.",
            ),
            DeclareLaunchArgument(
                "reset_joint_position",
                default_value="",
                description=(
                    "Optional 6-element reset joint target in radians for "
                    "reset_ctrl; empty preserves the node/YAML default."
                ),
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="YAML parameter file loaded before launch args.",
            ),
            OpaqueFunction(function=_create_driver_node),
        ]
    )

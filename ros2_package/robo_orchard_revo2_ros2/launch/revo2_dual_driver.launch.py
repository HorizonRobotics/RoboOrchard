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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _parse_bool(raw: str) -> bool:
    normalized = raw.strip().lower()
    if normalized in ("true", "1", "yes", "on"):
        return True
    if normalized in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"Expected boolean launch value, got {raw!r}")


def _validate_dual_selectors(context: LaunchContext) -> list:
    use_fake = _parse_bool(LaunchConfiguration("use_fake").perform(context))
    if use_fake:
        return []
    left_port = (
        LaunchConfiguration("left_serial_port").perform(context).strip()
    )
    right_port = (
        LaunchConfiguration("right_serial_port").perform(context).strip()
    )
    if not left_port or not right_port:
        raise RuntimeError(
            "Dual Revo2 launch requires explicit left_serial_port and "
            "right_serial_port when use_fake:=false; automatic serial-port "
            "discovery is only supported by the single-hand launch."
        )
    if left_port == right_port:
        raise RuntimeError(
            "left_serial_port and right_serial_port must refer to distinct "
            f"RS-485 serial devices, got {left_port!r} for both hands."
        )
    return []


def generate_launch_description() -> LaunchDescription:
    """Launch left and right BrainCo Revo2 ROS 2 driver nodes."""
    share_dir = Path(get_package_share_directory("robo_orchard_revo2_ros2"))
    single_launch = str(share_dir / "launch" / "revo2_driver.launch.py")
    default_config = str(share_dir / "config" / "revo2_driver.example.yaml")

    arguments = [
        DeclareLaunchArgument(
            "left_namespace",
            default_value="/robot/left_hand",
            description="Namespace for the left Revo2 driver.",
        ),
        DeclareLaunchArgument(
            "right_namespace",
            default_value="/robot/right_hand",
            description="Namespace for the right Revo2 driver.",
        ),
        DeclareLaunchArgument(
            "left_serial_port",
            default_value="",
            description=(
                "Serial device path for the left Revo2 hand "
                "(required when use_fake:=false)."
            ),
        ),
        DeclareLaunchArgument(
            "right_serial_port",
            default_value="",
            description=(
                "Serial device path for the right Revo2 hand "
                "(required when use_fake:=false)."
            ),
        ),
        DeclareLaunchArgument(
            "baudrate",
            default_value="460800",
            description="Modbus RS-485 baudrate in bps for both hands.",
        ),
        DeclareLaunchArgument(
            "left_slave_id",
            default_value="126",
            description="Modbus slave ID for the left hand.",
        ),
        DeclareLaunchArgument(
            "right_slave_id",
            default_value="127",
            description="Modbus slave ID for the right hand.",
        ),
        DeclareLaunchArgument(
            "use_fake",
            default_value="false",
            description="Use in-memory FakeRevo2Client for both hands.",
        ),
        DeclareLaunchArgument(
            "auto_enable",
            default_value="true",
            description="Enable command execution on startup for both hands.",
        ),
        DeclareLaunchArgument(
            "left_reset_joint_position",
            default_value="",
            description=(
                "Optional 6-element reset joint target in radians for left; "
                "empty preserves the node/YAML default."
            ),
        ),
        DeclareLaunchArgument(
            "right_reset_joint_position",
            default_value="",
            description=(
                "Optional 6-element reset joint target in radians for right; "
                "empty preserves the node/YAML default."
            ),
        ),
        DeclareLaunchArgument(
            "config_file",
            default_value=default_config,
            description="Shared YAML parameter file for both hands.",
        ),
    ]

    left_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(single_launch),
        launch_arguments={
            "namespace": LaunchConfiguration("left_namespace"),
            "hand_side": "left",
            "serial_port": LaunchConfiguration("left_serial_port"),
            "baudrate": LaunchConfiguration("baudrate"),
            "slave_id": LaunchConfiguration("left_slave_id"),
            "use_fake": LaunchConfiguration("use_fake"),
            "auto_enable": LaunchConfiguration("auto_enable"),
            "reset_joint_position": LaunchConfiguration(
                "left_reset_joint_position"
            ),
            "config_file": LaunchConfiguration("config_file"),
        }.items(),
    )

    right_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(single_launch),
        launch_arguments={
            "namespace": LaunchConfiguration("right_namespace"),
            "hand_side": "right",
            "serial_port": LaunchConfiguration("right_serial_port"),
            "baudrate": LaunchConfiguration("baudrate"),
            "slave_id": LaunchConfiguration("right_slave_id"),
            "use_fake": LaunchConfiguration("use_fake"),
            "auto_enable": LaunchConfiguration("auto_enable"),
            "reset_joint_position": LaunchConfiguration(
                "right_reset_joint_position"
            ),
            "config_file": LaunchConfiguration("config_file"),
        }.items(),
    )

    return LaunchDescription(
        [
            *arguments,
            OpaqueFunction(function=_validate_dual_selectors),
            left_driver,
            right_driver,
        ]
    )

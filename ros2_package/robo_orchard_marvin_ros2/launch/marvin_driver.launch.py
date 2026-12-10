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

"""Launch the Tianji/Fuxi Marvin dual-arm ROS 2 driver node."""

import os
from typing import Any, List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _create_driver_node(context: Any) -> list[Node]:
    overrides: dict[str, Any] = {
        "auto_enable_side": LaunchConfiguration("auto_enable_side"),
        "auto_enable_mode": LaunchConfiguration("auto_enable_mode"),
    }
    for reset_arg in (
        "left_reset_joint_position",
        "right_reset_joint_position",
    ):
        if LaunchConfiguration(reset_arg).perform(context).strip():
            overrides[reset_arg] = ParameterValue(
                LaunchConfiguration(reset_arg),
                value_type=List[float],
            )
    return [
        Node(
            package="robo_orchard_marvin_ros2",
            executable="marvin_driver_node",
            name="marvin_driver_node",
            output="screen",
            parameters=[
                LaunchConfiguration("config_file"),
                overrides,
            ],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Create the Marvin driver launch description."""
    package_share = get_package_share_directory("robo_orchard_marvin_ros2")
    default_config = os.path.join(package_share, "config", "marvin_m6s.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_config),
            DeclareLaunchArgument("auto_enable_side", default_value="none"),
            DeclareLaunchArgument("auto_enable_mode", default_value=""),
            DeclareLaunchArgument(
                "left_reset_joint_position",
                default_value="",
                description=(
                    "Optional seven-element left arm reset joint target in "
                    "radians for /robot/left/reset_ctrl; empty preserves the "
                    "node/YAML default."
                ),
            ),
            DeclareLaunchArgument(
                "right_reset_joint_position",
                default_value="",
                description=(
                    "Optional seven-element right arm reset joint target in "
                    "radians for /robot/right/reset_ctrl; empty preserves the "
                    "node/YAML default."
                ),
            ),
            OpaqueFunction(function=_create_driver_node),
        ]
    )

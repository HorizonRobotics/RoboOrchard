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

"""Launch Feetech serial bus bridge node with optional keyboard activation."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    keyboard = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("robo_orchard_teleop_ros2"),
                            "launch",
                            "teleop_keyboard.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "config_file": LaunchConfiguration("keyboard_config_file"),
                }.items(),
                condition=IfCondition(LaunchConfiguration("enable_keyboard")),
            )
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                description=(
                    "Feetech bus configuration file (see "
                    "config/feetech_bridge.example.yaml)."
                ),
            ),
            DeclareLaunchArgument(
                "enable_keyboard",
                default_value="false",
                description=(
                    "Start teleop_keyboard_node alongside the bridge when "
                    "evaluating active friction assist."
                ),
            ),
            DeclareLaunchArgument(
                "keyboard_config_file",
                default_value="",
                description=(
                    "Keyboard activation configuration file required when "
                    "enable_keyboard is true."
                ),
            ),
            keyboard,
            Node(
                package="robo_orchard_teleop_ros2",
                executable="feetech_bridge_node",
                name="feetech_bridge_node",
                output="screen",
                emulate_tty=True,
                parameters=[LaunchConfiguration("config_file")],
            ),
        ]
    )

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

"""Launch Feetech dual-arm teleoperation for the Unitree G1-D robot."""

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

TELEOP_NODE_NAMES = {
    "left": "feetech_left_g1d_teleop_node",
    "right": "feetech_right_g1d_teleop_node",
}


def _teleop_node(
    side: str,
    enabled: LaunchConfiguration,
    config_file: LaunchConfiguration,
) -> Node:
    return Node(
        package="robo_orchard_teleop_ros2",
        executable="feetech_joint_teleop_node",
        name=TELEOP_NODE_NAMES[side],
        output="screen",
        emulate_tty=True,
        parameters=[config_file],
        condition=IfCondition(enabled),
    )


def generate_launch_description() -> LaunchDescription:
    start_driver = LaunchConfiguration("start_driver")
    enable_left = LaunchConfiguration("enable_left")
    enable_right = LaunchConfiguration("enable_right")

    driver = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("robo_orchard_g1d_ros2"),
                            "launch",
                            "g1d_driver.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "config_file": LaunchConfiguration("driver_config_file"),
                    "interface": LaunchConfiguration("interface"),
                    "robot_description_file": LaunchConfiguration(
                        "robot_description_file"
                    ),
                    "has_gripper": LaunchConfiguration("has_gripper"),
                    "has_head": LaunchConfiguration("has_head"),
                    "release_motion_mode": LaunchConfiguration(
                        "release_motion_mode"
                    ),
                    "enabled_side": LaunchConfiguration("enabled_side"),
                    "auto_enable_side": LaunchConfiguration(
                        "auto_enable_side"
                    ),
                    "auto_enable_waist": LaunchConfiguration(
                        "auto_enable_waist"
                    ),
                    "auto_enable_head": LaunchConfiguration(
                        "auto_enable_head"
                    ),
                    "left_reset_joint_position": LaunchConfiguration(
                        "left_reset_joint_position"
                    ),
                    "right_reset_joint_position": LaunchConfiguration(
                        "right_reset_joint_position"
                    ),
                    "waist_reset_joint_position": LaunchConfiguration(
                        "waist_reset_joint_position"
                    ),
                    "head_reset_joint_position": LaunchConfiguration(
                        "head_reset_joint_position"
                    ),
                }.items(),
                condition=IfCondition(start_driver),
            )
        ],
    )

    bridge = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("robo_orchard_teleop_ros2"),
                            "launch",
                            "feetech_bridge.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "config_file": LaunchConfiguration("bridge_config_file"),
                    "enable_keyboard": LaunchConfiguration("enable_keyboard"),
                    "keyboard_config_file": LaunchConfiguration(
                        "keyboard_config_file"
                    ),
                }.items(),
            )
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_driver", default_value="true"),
            DeclareLaunchArgument(
                "start_control_manager", default_value="true"
            ),
            DeclareLaunchArgument("enable_left", default_value="true"),
            DeclareLaunchArgument("enable_right", default_value="true"),
            DeclareLaunchArgument(
                "driver_config_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("robo_orchard_g1d_ros2"),
                        "config",
                        "g1d_driver.yaml",
                    ]
                ),
                description="G1-D driver configuration file.",
            ),
            DeclareLaunchArgument("interface", default_value=""),
            DeclareLaunchArgument("robot_description_file", default_value=""),
            DeclareLaunchArgument("has_gripper", default_value="true"),
            DeclareLaunchArgument("has_head", default_value="true"),
            DeclareLaunchArgument(
                "release_motion_mode", default_value="false"
            ),
            DeclareLaunchArgument("enabled_side", default_value="both"),
            DeclareLaunchArgument("auto_enable_side", default_value="both"),
            DeclareLaunchArgument("auto_enable_waist", default_value="false"),
            DeclareLaunchArgument("auto_enable_head", default_value="false"),
            DeclareLaunchArgument(
                "left_reset_joint_position", default_value=""
            ),
            DeclareLaunchArgument(
                "right_reset_joint_position", default_value=""
            ),
            DeclareLaunchArgument(
                "waist_reset_joint_position", default_value=""
            ),
            DeclareLaunchArgument(
                "head_reset_joint_position", default_value=""
            ),
            DeclareLaunchArgument(
                "bridge_config_file",
                description=(
                    "Feetech bus configuration file (see "
                    "config/feetech_bridge.example.yaml)."
                ),
            ),
            DeclareLaunchArgument("enable_keyboard", default_value="false"),
            DeclareLaunchArgument("keyboard_config_file", default_value=""),
            DeclareLaunchArgument(
                "left_teleop_config_file",
                description=(
                    "Left arm mapping configuration file (see "
                    "config/feetech_g1d_left_teleop.example.yaml)."
                ),
            ),
            DeclareLaunchArgument(
                "right_teleop_config_file",
                description=(
                    "Right arm mapping configuration file (see "
                    "config/feetech_g1d_right_teleop.example.yaml)."
                ),
            ),
            DeclareLaunchArgument(
                "control_manager_config_file",
                description=(
                    "Control Manager configuration file (see "
                    "config/g1d_feetech_control_manager.example.yaml)."
                ),
            ),
            driver,
            bridge,
            _teleop_node(
                "left",
                enable_left,
                LaunchConfiguration("left_teleop_config_file"),
            ),
            _teleop_node(
                "right",
                enable_right,
                LaunchConfiguration("right_teleop_config_file"),
            ),
            Node(
                package="robo_orchard_control_manager_ros2",
                executable="control_manager_node",
                condition=IfCondition(
                    LaunchConfiguration("start_control_manager")
                ),
                name="control_manager",
                namespace="/robot/control",
                output="screen",
                parameters=[
                    {
                        "config_file": LaunchConfiguration(
                            "control_manager_config_file"
                        )
                    }
                ],
            ),
        ]
    )

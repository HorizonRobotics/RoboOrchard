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

"""Launch the Unitree G1-D / G1-D Plus ROS 2 driver node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    default_config = os.path.join(
        get_package_share_directory("robo_orchard_g1d_ros2"),
        "config",
        "g1d_driver.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_config),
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
            Node(
                package="robo_orchard_g1d_ros2",
                executable="g1d_driver_node",
                name="g1d_driver",
                output="screen",
                parameters=[
                    LaunchConfiguration("config_file"),
                    {
                        "interface": LaunchConfiguration("interface"),
                        "robot_description_file": LaunchConfiguration(
                            "robot_description_file"
                        ),
                        "has_gripper": ParameterValue(
                            LaunchConfiguration("has_gripper"),
                            value_type=bool,
                        ),
                        "has_head": ParameterValue(
                            LaunchConfiguration("has_head"),
                            value_type=bool,
                        ),
                        "release_motion_mode": ParameterValue(
                            LaunchConfiguration("release_motion_mode"),
                            value_type=bool,
                        ),
                        "enabled_side": LaunchConfiguration("enabled_side"),
                        "auto_enable_side": LaunchConfiguration(
                            "auto_enable_side"
                        ),
                        "auto_enable_waist": ParameterValue(
                            LaunchConfiguration("auto_enable_waist"),
                            value_type=bool,
                        ),
                        "auto_enable_head": ParameterValue(
                            LaunchConfiguration("auto_enable_head"),
                            value_type=bool,
                        ),
                    },
                ],
            ),
        ]
    )

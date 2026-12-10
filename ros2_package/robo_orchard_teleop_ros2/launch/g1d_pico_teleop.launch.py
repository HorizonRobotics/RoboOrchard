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

"""Launch Pico VR teleoperation for Unitree G1-D and G1-D Plus."""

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
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    vr_topic = LaunchConfiguration("vr_topic")
    control_status_topic = LaunchConfiguration("control_status_topic")
    teleop_frequency_hz = ParameterValue(
        LaunchConfiguration("teleop_frequency_hz"), value_type=float
    )
    has_gripper = ParameterValue(
        LaunchConfiguration("has_gripper"), value_type=bool
    )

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
                    "robot_description_file": LaunchConfiguration("urdf_path"),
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
                condition=IfCondition(LaunchConfiguration("start_driver")),
            )
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_driver", default_value="true"),
            DeclareLaunchArgument("start_pico_bridge", default_value="true"),
            DeclareLaunchArgument(
                "start_control_manager", default_value="true"
            ),
            DeclareLaunchArgument("enable_chassis", default_value="true"),
            DeclareLaunchArgument("enable_lift", default_value="true"),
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
            DeclareLaunchArgument(
                "urdf_path",
                default_value="",
                description="G1-D or G1-D Plus URDF path for IK and FK.",
            ),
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
                "vr_topic", default_value="/pico_bridge/vr_state"
            ),
            DeclareLaunchArgument(
                "control_status_topic", default_value="/robot/control/status"
            ),
            DeclareLaunchArgument(
                "base_link_name", default_value="torso_link"
            ),
            DeclareLaunchArgument(
                "left_ee_link_name", default_value="left_wrist_yaw_link"
            ),
            DeclareLaunchArgument(
                "right_ee_link_name", default_value="right_wrist_yaw_link"
            ),
            DeclareLaunchArgument(
                "gripper_open_position", default_value="5.4"
            ),
            DeclareLaunchArgument(
                "gripper_closed_position", default_value="0.0"
            ),
            DeclareLaunchArgument("match_tolerance", default_value="0.15"),
            DeclareLaunchArgument("teleop_frequency_hz", default_value="30.0"),
            DeclareLaunchArgument("stale_timeout_s", default_value="0.3"),
            DeclareLaunchArgument(
                "translation_scale_factor", default_value="1.0"
            ),
            DeclareLaunchArgument("pose_low_pass_alpha", default_value="0.25"),
            DeclareLaunchArgument(
                "operator_input_source",
                default_value="pico",
                description="Operator input source: pico or keyboard.",
            ),
            DeclareLaunchArgument(
                "keyboard_control_side",
                default_value="both",
                description="Keyboard-controlled arm: left, right, or both.",
            ),
            DeclareLaunchArgument(
                "keyboard_activation_topic",
                default_value="/teleop/activation/state",
            ),
            DeclareLaunchArgument(
                "keyboard_reset_topic", default_value="/teleop/reset"
            ),
            DeclareLaunchArgument(
                "keyboard_activation_timeout_s", default_value="0.2"
            ),
            DeclareLaunchArgument(
                "chassis_override_topic",
                default_value="/g1d_teleop/cmd_vel",
            ),
            DeclareLaunchArgument(
                "chassis_stale_timeout_s", default_value="0.5"
            ),
            DeclareLaunchArgument("max_linear_x", default_value="0.2"),
            DeclareLaunchArgument("max_angular_z", default_value="0.2"),
            DeclareLaunchArgument(
                "lift_override_topic",
                default_value="/g1d_teleop/lift_joint_cmd",
            ),
            DeclareLaunchArgument(
                "lift_state_topic", default_value="/lift/motor_states"
            ),
            DeclareLaunchArgument(
                "lift_joint_name", default_value="lift_joint"
            ),
            DeclareLaunchArgument("lift_stale_timeout_s", default_value="0.5"),
            DeclareLaunchArgument("lift_min_position", default_value="0.0"),
            DeclareLaunchArgument("lift_max_position", default_value="0.42"),
            DeclareLaunchArgument("position_rate", default_value="0.08"),
            DeclareLaunchArgument(
                "lift_target_lead_limit",
                default_value="0.10",
                description=(
                    "Max distance in meters that lift target can lead "
                    "measured lift position."
                ),
            ),
            DeclareLaunchArgument(
                "control_manager_config_file",
                description=(
                    "Control Manager configuration file (see "
                    "config/g1d_pico_control_manager.example.yaml)."
                ),
            ),
            driver,
            Node(
                package="robo_orchard_teleop_ros2",
                executable="pico_bridge",
                condition=IfCondition(
                    LaunchConfiguration("start_pico_bridge")
                ),
                name="pico_bridge",
                namespace="/pico_bridge",
                output="screen",
                emulate_tty=True,
                remappings=[("vr_state", vr_topic)],
            ),
            Node(
                package="robo_orchard_teleop_ros2",
                executable="g1d_pico_vr_teleop",
                name="g1d_pico_vr_teleop",
                namespace="/pico_bridge",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "urdf_path": LaunchConfiguration("urdf_path"),
                        "base_link_name": LaunchConfiguration(
                            "base_link_name"
                        ),
                        "left_ee_link_name": LaunchConfiguration(
                            "left_ee_link_name"
                        ),
                        "right_ee_link_name": LaunchConfiguration(
                            "right_ee_link_name"
                        ),
                        "has_gripper": has_gripper,
                        "gripper_open_position": ParameterValue(
                            LaunchConfiguration("gripper_open_position"),
                            value_type=float,
                        ),
                        "gripper_closed_position": ParameterValue(
                            LaunchConfiguration("gripper_closed_position"),
                            value_type=float,
                        ),
                        "match_tolerance": ParameterValue(
                            LaunchConfiguration("match_tolerance"),
                            value_type=float,
                        ),
                        "teleop_frequency_hz": teleop_frequency_hz,
                        "stale_timeout_s": ParameterValue(
                            LaunchConfiguration("stale_timeout_s"),
                            value_type=float,
                        ),
                        "translation_scale_factor": ParameterValue(
                            LaunchConfiguration("translation_scale_factor"),
                            value_type=float,
                        ),
                        "pose_low_pass_alpha": ParameterValue(
                            LaunchConfiguration("pose_low_pass_alpha"),
                            value_type=float,
                        ),
                        "operator_input_source": LaunchConfiguration(
                            "operator_input_source"
                        ),
                        "keyboard_control_side": LaunchConfiguration(
                            "keyboard_control_side"
                        ),
                        "keyboard_activation_topic": LaunchConfiguration(
                            "keyboard_activation_topic"
                        ),
                        "keyboard_reset_topic": LaunchConfiguration(
                            "keyboard_reset_topic"
                        ),
                        "control_status_topic": control_status_topic,
                        "reset_service": "/robot/control/reset",
                        "keyboard_activation_timeout_s": ParameterValue(
                            LaunchConfiguration(
                                "keyboard_activation_timeout_s"
                            ),
                            value_type=float,
                        ),
                    }
                ],
                remappings=[
                    ("vr_state", vr_topic),
                    ("/robot/left/joint_cmd", "/g1d_teleop/joint_left"),
                    ("/robot/right/joint_cmd", "/g1d_teleop/joint_right"),
                ],
            ),
            Node(
                package="robo_orchard_teleop_ros2",
                executable="g1d_chassis_pico_vr_teleop",
                condition=IfCondition(LaunchConfiguration("enable_chassis")),
                name="g1d_chassis_pico_vr_teleop",
                namespace="/pico_bridge",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "vr_topic": vr_topic,
                        "cmd_vel_topic": LaunchConfiguration(
                            "chassis_override_topic"
                        ),
                        "control_status_topic": control_status_topic,
                        "stale_timeout_s": ParameterValue(
                            LaunchConfiguration("chassis_stale_timeout_s"),
                            value_type=float,
                        ),
                        "max_linear_x": ParameterValue(
                            LaunchConfiguration("max_linear_x"),
                            value_type=float,
                        ),
                        "max_angular_z": ParameterValue(
                            LaunchConfiguration("max_angular_z"),
                            value_type=float,
                        ),
                        "teleop_frequency_hz": teleop_frequency_hz,
                    }
                ],
            ),
            Node(
                package="robo_orchard_teleop_ros2",
                executable="g1d_lift_pico_vr_teleop",
                condition=IfCondition(LaunchConfiguration("enable_lift")),
                name="g1d_lift_pico_vr_teleop",
                namespace="/pico_bridge",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "vr_topic": vr_topic,
                        "joint_cmd_topic": LaunchConfiguration(
                            "lift_override_topic"
                        ),
                        "state_topic": LaunchConfiguration("lift_state_topic"),
                        "control_status_topic": control_status_topic,
                        "joint_name": LaunchConfiguration("lift_joint_name"),
                        "stale_timeout_s": ParameterValue(
                            LaunchConfiguration("lift_stale_timeout_s"),
                            value_type=float,
                        ),
                        "min_position": ParameterValue(
                            LaunchConfiguration("lift_min_position"),
                            value_type=float,
                        ),
                        "max_position": ParameterValue(
                            LaunchConfiguration("lift_max_position"),
                            value_type=float,
                        ),
                        "position_rate": ParameterValue(
                            LaunchConfiguration("position_rate"),
                            value_type=float,
                        ),
                        "target_lead_limit": ParameterValue(
                            LaunchConfiguration("lift_target_lead_limit"),
                            value_type=float,
                        ),
                        "axis_y_sign": 1.0,
                        "teleop_frequency_hz": teleop_frequency_hz,
                    }
                ],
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

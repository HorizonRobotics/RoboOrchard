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

from typing import Any, List

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _single_controller_node(context: Any, side: str) -> Node:
    parameters: dict[str, Any] = {
        "joint_names": ParameterValue(
            LaunchConfiguration(f"{side}_joint_names"),
            value_type=List[str],
        ),
        "can_port": LaunchConfiguration(f"{side}_slave_can_port"),
        "base_frame_id": ParameterValue(
            LaunchConfiguration(f"{side}_base_frame_id"), value_type=str
        ),
        "ee_frame_id": ParameterValue(
            LaunchConfiguration(f"{side}_ee_frame_id"), value_type=str
        ),
        "publish_ee_tf": ParameterValue(
            LaunchConfiguration("publish_ee_tf"), value_type=bool
        ),
        "auto_enable_arm_ctrl": True,
        "gripper_exist": True,
        "enable_mit_ctrl": LaunchConfiguration("enable_mit_control_mode"),
    }
    reset_arg = f"{side}_reset_joint_position"
    if LaunchConfiguration(reset_arg).perform(context).strip():
        parameters["reset_joint_position"] = ParameterValue(
            LaunchConfiguration(reset_arg),
            value_type=List[float],
        )
    return Node(
        package="robo_orchard_piper_ros2",
        executable="single_ctrl",
        name=f"robot_{side}_controller",
        namespace=f"/robot/{side}",
        output="screen",
        emulate_tty=True,
        parameters=[parameters],
        remappings=[
            (f"/robot/{side}/status", f"/puppet/status_{side}"),
            (f"/robot/{side}/ee_pose", f"/puppet/end_pose_{side}"),
            (f"/robot/{side}/joint_state", f"/puppet/joint_{side}"),
        ],
    )


def _create_controller_nodes(context: Any) -> list[Node]:
    return [
        _single_controller_node(context, "left"),
        _single_controller_node(context, "right"),
    ]


def generate_launch_description():
    """Launch the complete VR + Dagger takeover system."""
    joint_names_args = [
        DeclareLaunchArgument(
            f"{side}_joint_names",
            default_value=(
                f"[{side}_joint1, {side}_joint2, {side}_joint3, "
                f"{side}_joint4, {side}_joint5, {side}_joint6, "
                f"{side}_gripper]"
            ),
            description="Names in hardware order: six joints, then gripper.",
        )
        for side in ("left", "right")
    ]
    left_algo_topic_arg = DeclareLaunchArgument(
        "left_algo_topic",
        default_value="/left_algo_cmd",
        description="Algorithm command topic for the left arm.",
    )
    right_algo_topic_arg = DeclareLaunchArgument(
        "right_algo_topic",
        default_value="/right_algo_cmd",
        description="Algorithm command topic for the right arm.",
    )
    left_slave_can_port_arg = DeclareLaunchArgument(
        "left_slave_can_port",
        default_value="can_left",
        description="CAN port for the left slave arm.",
    )
    right_slave_can_port_arg = DeclareLaunchArgument(
        "right_slave_can_port",
        default_value="can_right",
        description="CAN port for the right slave arm.",
    )
    left_base_frame_id_arg = DeclareLaunchArgument(
        "left_base_frame_id",
        default_value="left_base_link",
        description="Base frame of the left follower arm.",
    )
    left_ee_frame_id_arg = DeclareLaunchArgument(
        "left_ee_frame_id",
        default_value="left_end_effector",
        description="End-effector frame of the left follower arm.",
    )
    right_base_frame_id_arg = DeclareLaunchArgument(
        "right_base_frame_id",
        default_value="right_base_link",
        description="Base frame of the right follower arm.",
    )
    right_ee_frame_id_arg = DeclareLaunchArgument(
        "right_ee_frame_id",
        default_value="right_end_effector",
        description="End-effector frame of the right follower arm.",
    )
    publish_ee_tf_arg = DeclareLaunchArgument(
        "publish_ee_tf",
        default_value="true",
        description="Publish dynamic end-effector TF for follower arms.",
    )
    enable_mit_control_mode_arg = DeclareLaunchArgument(
        "enable_mit_control_mode",
        default_value="true",
        description="Whether enable mit control mode or not.",
    )
    control_manager_config_file_arg = DeclareLaunchArgument(
        "control_manager_config_file",
        description="Control Manager configuration file.",
    )
    urdf_path_arg = DeclareLaunchArgument(
        "urdf_path",
        default_value="",
        description="URDF path used by the Pico VR teleop IK solver.",
    )
    teleop_frequency_arg = DeclareLaunchArgument(
        "teleop_frequency_hz",
        default_value="30.0",
        description="IK and command publication frequency in Hz.",
    )
    operator_input_source_arg = DeclareLaunchArgument(
        "operator_input_source",
        default_value="pico",
        description="Operator input source: pico or keyboard.",
    )
    keyboard_control_side_arg = DeclareLaunchArgument(
        "keyboard_control_side",
        default_value="both",
        description="Keyboard-controlled arm side: left, right, or both.",
    )
    keyboard_activation_topic_arg = DeclareLaunchArgument(
        "keyboard_activation_topic",
        default_value="/teleop/activation/state",
    )
    keyboard_reset_topic_arg = DeclareLaunchArgument(
        "keyboard_reset_topic",
        default_value="/teleop/reset",
    )
    keyboard_activation_timeout_arg = DeclareLaunchArgument(
        "keyboard_activation_timeout_s",
        default_value="0.2",
    )
    match_tolerance_arg = DeclareLaunchArgument(
        "match_tolerance",
        default_value="0.1",
        description=(
            "Normalised trigger-vs-gripper match tolerance for "
            "match-before-engage handoff."
        ),
    )
    left_reset_joint_position_arg = DeclareLaunchArgument(
        "left_reset_joint_position",
        default_value="",
        description=(
            "Optional left arm reset target: 6 joint angles (rad) + gripper; "
            "empty preserves the single_ctrl node default."
        ),
    )
    right_reset_joint_position_arg = DeclareLaunchArgument(
        "right_reset_joint_position",
        default_value="",
        description=(
            "Optional right arm reset target: 6 joint angles (rad) + gripper; "
            "empty preserves the single_ctrl node default."
        ),
    )

    control_manager_node = Node(
        package="robo_orchard_control_manager_ros2",
        executable="control_manager_node",
        name="control_manager",
        namespace="/robot/control",
        output="screen",
        emulate_tty=True,
        parameters=[
            {"config_file": LaunchConfiguration("control_manager_config_file")}
        ],
        remappings=[
            ("/left_algo_cmd", LaunchConfiguration("left_algo_topic")),
            ("/right_algo_cmd", LaunchConfiguration("right_algo_topic")),
        ],
    )

    pico_bridge_node = Node(
        package="robo_orchard_teleop_ros2",
        executable="pico_bridge",
        name="pico_bridge",
        namespace="/pico_bridge",
        output="screen",
        emulate_tty=True,
    )

    piper_pico_vr_teleop_node = Node(
        package="robo_orchard_teleop_ros2",
        executable="piper_pico_vr_teleop",
        name="piper_pico_vr_teleop",
        namespace="/pico_bridge",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "left_joint_names": ParameterValue(
                    LaunchConfiguration("left_joint_names"),
                    value_type=List[str],
                ),
                "right_joint_names": ParameterValue(
                    LaunchConfiguration("right_joint_names"),
                    value_type=List[str],
                ),
                "urdf_path": LaunchConfiguration("urdf_path"),
                "teleop_frequency_hz": ParameterValue(
                    LaunchConfiguration("teleop_frequency_hz"),
                    value_type=float,
                ),
                "ee_link_name": "link6",
                "base_link_name": "base_link",
                "reset_service": "/robot/control/reset",
                "match_tolerance": LaunchConfiguration("match_tolerance"),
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
                "keyboard_activation_timeout_s": ParameterValue(
                    LaunchConfiguration("keyboard_activation_timeout_s"),
                    value_type=float,
                ),
            }
        ],
        remappings=[
            ("/robot/left/joint_cmd", "/pico_teleop/joint_left"),
            ("/robot/right/joint_cmd", "/pico_teleop/joint_right"),
            ("/robot/left/ee_pose", "/puppet/end_pose_left"),
            ("/robot/left/joint_state", "/puppet/joint_left"),
            ("/robot/right/ee_pose", "/puppet/end_pose_right"),
            ("/robot/right/joint_state", "/puppet/joint_right"),
        ],
    )

    return LaunchDescription(
        [
            *joint_names_args,
            left_algo_topic_arg,
            right_algo_topic_arg,
            left_slave_can_port_arg,
            right_slave_can_port_arg,
            left_base_frame_id_arg,
            left_ee_frame_id_arg,
            right_base_frame_id_arg,
            right_ee_frame_id_arg,
            publish_ee_tf_arg,
            enable_mit_control_mode_arg,
            control_manager_config_file_arg,
            urdf_path_arg,
            teleop_frequency_arg,
            match_tolerance_arg,
            operator_input_source_arg,
            keyboard_control_side_arg,
            keyboard_activation_topic_arg,
            keyboard_reset_topic_arg,
            keyboard_activation_timeout_arg,
            left_reset_joint_position_arg,
            right_reset_joint_position_arg,
            control_manager_node,
            OpaqueFunction(function=_create_controller_nodes),
            pico_bridge_node,
            piper_pico_vr_teleop_node,
        ]
    )

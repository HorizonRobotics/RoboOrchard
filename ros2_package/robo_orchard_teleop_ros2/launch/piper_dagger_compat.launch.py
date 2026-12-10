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


def _controller_node(
    context: Any,
    *,
    role: str,
    side: str,
    can_port_arg: str,
    publish_tf_arg: str,
    mit_arg: str,
    remappings: list[tuple[str, str]],
) -> Node:
    parameters: dict[str, Any] = {
        "joint_names": ParameterValue(
            LaunchConfiguration(f"{side}_joint_names"),
            value_type=List[str],
        ),
        "can_port": LaunchConfiguration(can_port_arg),
        "base_frame_id": ParameterValue(
            LaunchConfiguration(f"{role}_base_frame_id"),
            value_type=str,
        ),
        "ee_frame_id": ParameterValue(
            LaunchConfiguration(f"{role}_ee_frame_id"),
            value_type=str,
        ),
        "publish_ee_tf": ParameterValue(
            LaunchConfiguration(publish_tf_arg),
            value_type=bool,
        ),
        "auto_enable_arm_ctrl": True,
        "gripper_exist": True,
        "enable_mit_ctrl": LaunchConfiguration(mit_arg),
    }
    reset_arg = f"{role}_reset_joint_position"
    if LaunchConfiguration(reset_arg).perform(context).strip():
        parameters["reset_joint_position"] = ParameterValue(
            LaunchConfiguration(reset_arg),
            value_type=List[float],
        )
    return Node(
        package="robo_orchard_piper_ros2",
        executable="single_ctrl",
        name=f"robot_{role}_controller",
        namespace=f"/robot/{role}",
        output="screen",
        emulate_tty=True,
        parameters=[parameters],
        remappings=remappings,
    )


def _create_controller_nodes(context: Any) -> list[Node]:
    return [
        _controller_node(
            context,
            role="left_master",
            side="left",
            can_port_arg="left_master_can_port",
            publish_tf_arg="publish_master_ee_tf",
            mit_arg="enable_master_mit_control_mode",
            remappings=[
                ("/robot/left_master/joint_cmd", "/robot/left/joint_cmd"),
                ("/robot/left_master/status", "/master/status_left"),
                ("/robot/left_master/ee_pose", "/master/end_pose_left"),
                ("/robot/left_master/joint_state", "/master/joint_left"),
            ],
        ),
        _controller_node(
            context,
            role="left",
            side="left",
            can_port_arg="left_slave_can_port",
            publish_tf_arg="publish_ee_tf",
            mit_arg="enable_mit_control_mode",
            remappings=[
                ("/robot/left/status", "/puppet/status_left"),
                ("/robot/left/ee_pose", "/puppet/end_pose_left"),
                ("/robot/left/joint_state", "/puppet/joint_left"),
            ],
        ),
        _controller_node(
            context,
            role="right_master",
            side="right",
            can_port_arg="right_master_can_port",
            publish_tf_arg="publish_master_ee_tf",
            mit_arg="enable_master_mit_control_mode",
            remappings=[
                ("/robot/right_master/joint_cmd", "/robot/right/joint_cmd"),
                ("/robot/right_master/status", "/master/status_right"),
                ("/robot/right_master/ee_pose", "/master/end_pose_right"),
                ("/robot/right_master/joint_state", "/master/joint_right"),
            ],
        ),
        _controller_node(
            context,
            role="right",
            side="right",
            can_port_arg="right_slave_can_port",
            publish_tf_arg="publish_ee_tf",
            mit_arg="enable_mit_control_mode",
            remappings=[
                ("/robot/right/status", "/puppet/status_right"),
                ("/robot/right/ee_pose", "/puppet/end_pose_right"),
                ("/robot/right/joint_state", "/puppet/joint_right"),
            ],
        ),
    ]


def generate_launch_description():
    """Launch Aloha DAgger control through one Control Manager."""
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
    left_master_can_port_arg = DeclareLaunchArgument(
        "left_master_can_port",
        default_value="can_left_mst",
        description="CAN port for the left master arm.",
    )
    left_slave_can_port_arg = DeclareLaunchArgument(
        "left_slave_can_port",
        default_value="can_left",
        description="CAN port for the left slave arm.",
    )
    right_algo_topic_arg = DeclareLaunchArgument(
        "right_algo_topic",
        default_value="/right_algo_cmd",
        description="Algorithm command topic for the right arm.",
    )
    right_master_can_port_arg = DeclareLaunchArgument(
        "right_master_can_port",
        default_value="can_right_mst",
        description="CAN port for the right master arm.",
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
    left_master_base_frame_id_arg = DeclareLaunchArgument(
        "left_master_base_frame_id",
        default_value="left_master_base_link",
        description="Base frame of the left master arm.",
    )
    left_master_ee_frame_id_arg = DeclareLaunchArgument(
        "left_master_ee_frame_id",
        default_value="left_master_end_effector",
        description="End-effector frame of the left master arm.",
    )
    right_master_base_frame_id_arg = DeclareLaunchArgument(
        "right_master_base_frame_id",
        default_value="right_master_base_link",
        description="Base frame of the right master arm.",
    )
    right_master_ee_frame_id_arg = DeclareLaunchArgument(
        "right_master_ee_frame_id",
        default_value="right_master_end_effector",
        description="End-effector frame of the right master arm.",
    )
    publish_ee_tf_arg = DeclareLaunchArgument(
        "publish_ee_tf",
        default_value="true",
        description="Publish dynamic end-effector TF for follower arms.",
    )
    publish_master_ee_tf_arg = DeclareLaunchArgument(
        "publish_master_ee_tf",
        default_value="false",
        description="Publish dynamic end-effector TF for master arms.",
    )
    enable_mit_control_mode_arg = DeclareLaunchArgument(
        "enable_mit_control_mode",
        default_value="true",
        description="Whether enable mit control mode or not.",
    )
    enable_master_mit_control_mode_arg = DeclareLaunchArgument(
        "enable_master_mit_control_mode",
        default_value="true",
        description="Whether enable mit control mode or not.",
    )
    left_reset_joint_position_arg = DeclareLaunchArgument(
        "left_reset_joint_position",
        default_value="",
        description=(
            "Optional left follower arm reset target: 6 joint angles (rad) + "
            "gripper; empty preserves the single_ctrl node default."
        ),
    )
    right_reset_joint_position_arg = DeclareLaunchArgument(
        "right_reset_joint_position",
        default_value="",
        description=(
            "Optional right follower arm reset target: 6 joint angles (rad) + "
            "gripper; empty preserves the single_ctrl node default."
        ),
    )
    left_master_reset_joint_position_arg = DeclareLaunchArgument(
        "left_master_reset_joint_position",
        default_value="",
        description=(
            "Optional left master arm reset target: 6 joint angles (rad) + "
            "gripper; empty preserves the single_ctrl node default."
        ),
    )
    right_master_reset_joint_position_arg = DeclareLaunchArgument(
        "right_master_reset_joint_position",
        default_value="",
        description=(
            "Optional right master arm reset target: 6 joint angles (rad) + "
            "gripper; empty preserves the single_ctrl node default."
        ),
    )
    control_manager_config_file_arg = DeclareLaunchArgument(
        "control_manager_config_file",
        description="Control Manager configuration file.",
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

    return LaunchDescription(
        [
            *joint_names_args,
            left_algo_topic_arg,
            left_master_can_port_arg,
            left_slave_can_port_arg,
            right_algo_topic_arg,
            right_master_can_port_arg,
            right_slave_can_port_arg,
            left_base_frame_id_arg,
            left_ee_frame_id_arg,
            right_base_frame_id_arg,
            right_ee_frame_id_arg,
            left_master_base_frame_id_arg,
            left_master_ee_frame_id_arg,
            right_master_base_frame_id_arg,
            right_master_ee_frame_id_arg,
            publish_ee_tf_arg,
            publish_master_ee_tf_arg,
            enable_mit_control_mode_arg,
            enable_master_mit_control_mode_arg,
            control_manager_config_file_arg,
            left_reset_joint_position_arg,
            right_reset_joint_position_arg,
            left_master_reset_joint_position_arg,
            right_master_reset_joint_position_arg,
            control_manager_node,
            OpaqueFunction(function=_create_controller_nodes),
        ]
    )

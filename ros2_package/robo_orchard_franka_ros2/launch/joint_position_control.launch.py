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

import ast
import atexit
import math
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events.process import ProcessExited
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _parse_reset_joint_position(raw: str) -> list[float]:
    try:
        parsed = ast.literal_eval(raw)
    except (SyntaxError, ValueError) as exc:
        raise ValueError(
            f"Expected float list for reset_joint_position, got {raw!r}"
        ) from exc
    if not isinstance(parsed, (list, tuple)) or not parsed:
        raise ValueError(
            "Expected non-empty float list for reset_joint_position, "
            f"got {raw!r}"
        )
    values: list[float] = []
    for item in parsed:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise ValueError(
                "Expected numeric elements in reset_joint_position, "
                f"got {raw!r}"
            )
        numeric = float(item)
        if not math.isfinite(numeric):
            raise ValueError(
                f"Expected finite floats in reset_joint_position, got {raw!r}"
            )
        values.append(numeric)
    return values


def _write_scoped_reset_params(values: list[float]) -> str:
    payload = {
        "/**/joint_position_command_controller": {
            "ros__parameters": {
                "reset_joint_position": values,
            }
        }
    }
    with tempfile.NamedTemporaryFile(
        mode="w",
        prefix="franka_reset_params_",
        suffix=".yaml",
        delete=False,
        encoding="utf-8",
    ) as handle:
        yaml.safe_dump(payload, handle, sort_keys=False)
        path = handle.name
    atexit.register(lambda p=path: os.path.exists(p) and os.unlink(p))
    return path


def _create_robot_nodes(
    context: LaunchContext,
    robot_ip: LaunchConfiguration,
    arm_id: LaunchConfiguration,
    load_gripper: LaunchConfiguration,
) -> list:
    arm_id_value = context.perform_substitution(arm_id)
    gripper_enabled = IfCondition(load_gripper).evaluate(context)
    robot_description_path = os.path.join(
        get_package_share_directory("franka_description"),
        "robots",
        arm_id_value,
        f"{arm_id_value}.urdf.xacro",
    )
    robot_description = xacro.process_file(
        robot_description_path,
        mappings={
            "arm_id": arm_id_value,
            "robot_ip": context.perform_substitution(robot_ip),
            "hand": "true" if gripper_enabled else "false",
            "ros2_control": "true",
            "use_fake_hardware": "false",
            "fake_sensor_commands": "false",
        },
    ).toprettyxml(indent="  ")
    controllers_path = os.path.join(
        get_package_share_directory("robo_orchard_franka_ros2"),
        "config",
        f"{arm_id_value}_controllers.yaml",
    )
    raw_reset = context.perform_substitution(
        LaunchConfiguration("reset_joint_position")
    ).strip()
    reset_params_path = (
        _write_scoped_reset_params(_parse_reset_joint_position(raw_reset))
        if raw_reset
        else ""
    )

    joint_state_sources = ["franka/joint_states"]
    if gripper_enabled:
        joint_state_sources.append(f"{arm_id_value}_gripper/joint_states")

    control_parameters: list[object] = [
        controllers_path,
        {"robot_description": robot_description},
        {"arm_id": arm_id},
    ]
    if reset_params_path:
        control_parameters.append(reset_params_path)

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=control_parameters,
            remappings=[("joint_states", "franka/joint_states")],
            output={"stdout": "screen", "stderr": "screen"},
            on_exit=Shutdown(),
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            parameters=[{"source_list": joint_state_sources, "rate": 30}],
        ),
    ]
    if gripper_enabled:
        nodes.append(
            Node(
                package="franka_gripper",
                executable="franka_gripper_node",
                name=f"{arm_id_value}_gripper",
                parameters=[
                    os.path.join(
                        get_package_share_directory("franka_gripper"),
                        "config",
                        "franka_gripper_node.yaml",
                    ),
                    {
                        "robot_ip": context.perform_substitution(robot_ip),
                        "joint_names": [
                            f"{arm_id_value}_finger_joint1",
                            f"{arm_id_value}_finger_joint2",
                        ],
                    },
                ],
                output="screen",
            )
        )
    return nodes


def generate_launch_description() -> LaunchDescription:
    robot_ip = LaunchConfiguration("robot_ip")
    arm_id = LaunchConfiguration("arm_id")
    use_rviz = LaunchConfiguration("use_rviz")
    load_gripper = LaunchConfiguration("load_gripper")
    robot_setup = Node(
        package="robo_orchard_franka_ros2",
        executable="configure_franka.py",
        parameters=[
            {
                "joint_stiffness": ParameterValue(
                    LaunchConfiguration("joint_stiffness"), value_type=str
                ),
                "robot_config_file": ParameterValue(
                    LaunchConfiguration("robot_config_file"), value_type=str
                ),
            }
        ],
        output="screen",
    )

    def register_controller_start(
        context: LaunchContext,
    ) -> list[RegisterEventHandler]:
        # The including launch's namespace scope may end before setup exits.
        namespace = context.launch_configurations.get("ros_namespace", "")
        manager = namespace.removesuffix("/") + "/controller_manager"
        # The robot-state broadcaster publishes the TCP Pico caches on startup.
        spawners = [
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[controller, "--controller-manager", manager],
                output="screen",
            )
            for controller in (
                "franka_robot_state_broadcaster",
                "joint_position_command_controller",
            )
        ]

        def start_configured_controllers(
            event: ProcessExited, context: LaunchContext
        ) -> list[Node]:
            if context.is_shutdown:
                return []
            if event.returncode != 0:
                raise RuntimeError(
                    "Franka robot configuration setup failed "
                    f"(exit code {event.returncode})"
                )
            return spawners

        return [
            RegisterEventHandler(
                OnProcessExit(
                    target_action=robot_setup,
                    on_exit=start_configured_controllers,
                )
            )
        ]

    rviz_config = os.path.join(
        get_package_share_directory("franka_description"),
        "rviz",
        "visualize_franka.rviz",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_ip",
                description="Hostname or IP address of the Franka robot.",
            ),
            DeclareLaunchArgument(
                "arm_id",
                default_value="fr3",
                description="Franka robot model and joint name prefix.",
            ),
            DeclareLaunchArgument(
                "load_gripper",
                default_value="false",
                description="Load the native Franka gripper and its driver.",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="Visualize the robot in RViz.",
            ),
            DeclareLaunchArgument(
                "joint_stiffness",
                default_value=(
                    "[3000.0, 3000.0, 3000.0, 2500.0, 2500.0, 2000.0, 2000.0]"
                ),
                description=(
                    "Seven joint stiffness gains in joint1..joint7 order "
                    "(Nm/rad); applied before position-controller activation."
                ),
            ),
            DeclareLaunchArgument(
                "reset_joint_position",
                default_value="",
                description=(
                    "Optional seven-element reset joint target in radians "
                    "for reset_ctrl; empty preserves the controller/YAML "
                    "default."
                ),
            ),
            DeclareLaunchArgument(
                "robot_config_file",
                default_value="",
                description=(
                    "Optional YAML file of official Franka robot settings; "
                    "YAML joint stiffness overrides the launch gains."
                ),
            ),
            OpaqueFunction(
                function=_create_robot_nodes,
                args=[robot_ip, arm_id, load_gripper],
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster"],
                output="screen",
            ),
            OpaqueFunction(function=register_controller_start),
            robot_setup,
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["--display-config", rviz_config],
                condition=IfCondition(use_rviz),
            ),
        ]
    )

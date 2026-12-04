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
import math
import os
import time
from collections.abc import Callable
from functools import partial
from typing import Literal

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Header
from std_srvs.srv import Trigger

from robo_orchard_pico_msg_ros2.msg import VRState
from robo_orchard_teleop_msg_ros2.msg import ControlMode, TeleopActivationState
from robo_orchard_teleop_ros2.bridge.pico.intent import (
    DisabledResetIntent,
    InactiveActivationIntent,
    PicoActivationIntent,
    ResetIntent,
    TopicActivationIntent,
)
from robo_orchard_teleop_ros2.bridge.pico.teleop import Action, VRTeleOp
from robo_orchard_teleop_ros2.robot.common.pico_utils import (
    ArmEngageState,
    ordered_joint_positions,
    valid_pose,
)

ArmSide = Literal["left", "right"]

G1D_ARM_AXES = (
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow",
    "wrist_roll",
    "wrist_pitch",
    "wrist_yaw",
)
G1D_ARM_JOINT_NAMES: dict[ArmSide, list[str]] = {
    "left": [f"left_{axis}_joint" for axis in G1D_ARM_AXES],
    "right": [f"right_{axis}_joint" for axis in G1D_ARM_AXES],
}
G1D_GRIPPER_JOINT_NAMES: dict[ArmSide, str] = {
    "left": "left_gripper_joint",
    "right": "right_gripper_joint",
}
G1D_EE_LINK_NAMES: dict[ArmSide, str] = {
    "left": "left_wrist_yaw_link",
    "right": "right_wrist_yaw_link",
}
G1D_RESET_BUTTONS: dict[ArmSide, str] = {
    "left": "X",
    "right": "A",
}


class G1dPicoVRTeleOpNode(Node):
    """Convert dual Pico controller motion into G1-D / G1-D Plus targets."""

    def __init__(
        self,
        *,
        monotonic_fn: Callable[[], float] = time.monotonic,
        **kwargs,
    ):
        super().__init__("g1d_pico_vr_teleop", **kwargs)
        self._monotonic = monotonic_fn

        self.declare_parameter("urdf_path", "")
        self.declare_parameter("base_link_name", "torso_link")
        self.declare_parameter("left_ee_link_name", G1D_EE_LINK_NAMES["left"])
        self.declare_parameter(
            "right_ee_link_name", G1D_EE_LINK_NAMES["right"]
        )
        self.declare_parameter("has_gripper", True)
        self.declare_parameter("gripper_open_position", 5.4)
        self.declare_parameter("gripper_closed_position", 0.0)
        self.declare_parameter("match_tolerance", 0.15)
        self.declare_parameter("teleop_frequency_hz", 30.0)
        self.declare_parameter("stale_timeout_s", 0.3)
        self.declare_parameter("translation_scale_factor", 1.0)
        self.declare_parameter("pose_low_pass_alpha", 0.25)
        self.declare_parameter("operator_input_source", "pico")
        self.declare_parameter("keyboard_control_side", "both")
        self.declare_parameter(
            "keyboard_activation_topic", "/teleop/activation/state"
        )
        self.declare_parameter("keyboard_reset_topic", "/teleop/reset")
        self.declare_parameter("control_status_topic", "/robot/control/status")
        self.declare_parameter("reset_service", "/robot/control/reset")
        self.declare_parameter("keyboard_activation_timeout_s", 0.2)

        self.urdf_path = str(self.get_parameter("urdf_path").value)
        if not os.path.isfile(self.urdf_path):
            raise FileNotFoundError(
                f"G1-D URDF does not exist: {self.urdf_path}"
            )

        self.base_link_name = str(self.get_parameter("base_link_name").value)
        ee_link_names: dict[ArmSide, str] = {
            "left": str(self.get_parameter("left_ee_link_name").value),
            "right": str(self.get_parameter("right_ee_link_name").value),
        }
        self.has_gripper = bool(self.get_parameter("has_gripper").value)
        self.gripper_open_position = float(
            self.get_parameter("gripper_open_position").value
        )
        self.gripper_closed_position = float(
            self.get_parameter("gripper_closed_position").value
        )
        self._match_tolerance = float(
            self.get_parameter("match_tolerance").value
        )
        teleop_frequency_hz = float(
            self.get_parameter("teleop_frequency_hz").value
        )
        self.stale_timeout_s = float(
            self.get_parameter("stale_timeout_s").value
        )
        translation_scale_factor = float(
            self.get_parameter("translation_scale_factor").value
        )
        pose_low_pass_alpha = float(
            self.get_parameter("pose_low_pass_alpha").value
        )
        self._operator_input_source = str(
            self.get_parameter("operator_input_source").value
        )
        self._keyboard_control_side = str(
            self.get_parameter("keyboard_control_side").value
        )
        self._keyboard_activation_topic = str(
            self.get_parameter("keyboard_activation_topic").value
        )
        self._keyboard_reset_topic = str(
            self.get_parameter("keyboard_reset_topic").value
        )
        self._control_status_topic = str(
            self.get_parameter("control_status_topic").value
        ).strip()
        self._reset_service = str(self.get_parameter("reset_service").value)
        self._keyboard_activation_timeout_s = float(
            self.get_parameter("keyboard_activation_timeout_s").value
        )

        if not math.isfinite(teleop_frequency_hz) or teleop_frequency_hz <= 0:
            raise ValueError("teleop_frequency_hz must be positive and finite")
        if (
            not math.isfinite(self.stale_timeout_s)
            or self.stale_timeout_s <= 0.0
        ):
            raise ValueError("stale_timeout_s must be positive and finite")
        if (
            not math.isfinite(translation_scale_factor)
            or translation_scale_factor <= 0
        ):
            raise ValueError(
                "translation_scale_factor must be positive and finite"
            )
        if (
            not math.isfinite(pose_low_pass_alpha)
            or not 0 < pose_low_pass_alpha <= 1
        ):
            raise ValueError("pose_low_pass_alpha must be in (0, 1]")
        if self.has_gripper:
            if (
                not math.isfinite(self.gripper_open_position)
                or not math.isfinite(self.gripper_closed_position)
                or math.isclose(
                    self.gripper_open_position, self.gripper_closed_position
                )
            ):
                raise ValueError(
                    "gripper_open_position and gripper_closed_position must "
                    "be distinct finite numbers"
                )
            if (
                not math.isfinite(self._match_tolerance)
                or not 0.0 < self._match_tolerance <= 1.0
            ):
                raise ValueError("match_tolerance must be in (0, 1]")
        if self._operator_input_source not in {"pico", "keyboard"}:
            raise ValueError(
                "operator_input_source must be 'pico' or 'keyboard'"
            )
        if self._keyboard_control_side not in {"left", "right", "both"}:
            raise ValueError(
                "keyboard_control_side must be 'left', 'right', or 'both'"
            )
        if not self._keyboard_activation_topic:
            raise ValueError("keyboard_activation_topic must not be empty")
        if not self._keyboard_reset_topic:
            raise ValueError("keyboard_reset_topic must not be empty")
        if not self._control_status_topic:
            raise ValueError("control_status_topic must not be empty")
        if not self._reset_service:
            raise ValueError("reset_service must not be empty")
        if (
            not math.isfinite(self._keyboard_activation_timeout_s)
            or self._keyboard_activation_timeout_s <= 0.0
        ):
            raise ValueError(
                "keyboard_activation_timeout_s must be positive and finite"
            )

        self._topic_activation_intent = (
            TopicActivationIntent(
                self._keyboard_activation_timeout_s,
                monotonic=self._monotonic,
            )
            if self._operator_input_source == "keyboard"
            else None
        )

        self.arm_joint_names: dict[ArmSide, list[str]] = {}
        self.output_joint_names: dict[ArmSide, list[str]] = {}
        self.teleops: dict[ArmSide, VRTeleOp] = {}
        for side in ("left", "right"):
            arm_names = list(G1D_ARM_JOINT_NAMES[side])
            self.declare_parameter(f"{side}_arm_joint_names", arm_names)
            configured_arm = [
                str(name).strip()
                for name in self.get_parameter(f"{side}_arm_joint_names").value
            ]
            if len(configured_arm) != 7 or len(set(configured_arm)) != 7:
                raise ValueError(
                    f"{side}_arm_joint_names must contain 7 unique names"
                )
            self.declare_parameter(
                f"{side}_gripper_joint_name", G1D_GRIPPER_JOINT_NAMES[side]
            )
            gripper_name = str(
                self.get_parameter(f"{side}_gripper_joint_name").value
            ).strip()
            if self.has_gripper and (
                not gripper_name or gripper_name in configured_arm
            ):
                raise ValueError(
                    f"{side}_gripper_joint_name must be a unique non-empty "
                    "joint name"
                )
            self.arm_joint_names[side] = configured_arm
            self.output_joint_names[side] = (
                [*configured_arm, gripper_name]
                if self.has_gripper
                else list(configured_arm)
            )
            self.teleops[side] = VRTeleOp(
                source_type=side,
                urdf_path=self.urdf_path,
                base_link_name=self.base_link_name,
                ee_link_name=ee_link_names[side],
                scale_factor=translation_scale_factor,
                pose_low_pass_alpha=pose_low_pass_alpha,
                trigger_intent=self._activation_intent_for_side(side),
                reset_intent=self._reset_intent_for_side(side),
                reset_callback=None,
                logger=self.get_logger(),
            )
            actual_joint_names = self.teleops[side].ik_solver.get_joint_names()
            if actual_joint_names != configured_arm:
                raise ValueError(
                    f"G1-D {side} IK chain joints must be "
                    f"{configured_arm}, got {actual_joint_names}"
                )

        self.current_joint_positions: dict[ArmSide, list[float] | None] = {
            "left": None,
            "right": None,
        }
        self.current_gripper_positions: dict[ArmSide, float | None] = {
            "left": None,
            "right": None,
        }
        self._arm_state: dict[ArmSide, ArmEngageState] = {
            "left": ArmEngageState.DEACTIVE,
            "right": ArmEngageState.DEACTIVE,
        }
        self._last_input_times: dict[ArmSide, dict[str, float | None]] = {
            "left": dict.fromkeys(("vr", "joints", "pose")),
            "right": dict.fromkeys(("vr", "joints", "pose")),
        }
        self._last_stamp_ns = 0
        self.reset_future = None
        self._manager_resetting = False
        self._reset_generation = 0
        self._destroying = False
        self.last_joint_warning_ns = {"left": 0, "right": 0}

        self.reset_client = self.create_client(Trigger, self._reset_service)
        self.command_publishers = {
            side: self.create_publisher(
                JointState, f"/robot/{side}/joint_cmd", 1
            )
            for side in ("left", "right")
        }
        self.target_pose_publishers = {
            side: self.create_publisher(
                PoseStamped, f"/robot/{side}/ee_pose_target", 1
            )
            for side in ("left", "right")
        }

        self.create_subscription(
            VRState,
            "vr_state",
            self._vr_state_callback,
            1,
        )
        self.create_subscription(
            ControlMode,
            self._control_status_topic,
            self._on_control_status,
            10,
        )
        self.keyboard_activation_sub = None
        self.keyboard_reset_sub = None
        if self._operator_input_source == "keyboard":
            self.keyboard_activation_sub = self.create_subscription(
                TeleopActivationState,
                self._keyboard_activation_topic,
                self._on_keyboard_activation,
                1,
            )
            self.keyboard_reset_sub = self.create_subscription(
                Empty,
                self._keyboard_reset_topic,
                self._on_keyboard_reset,
                1,
            )
        for side in ("left", "right"):
            self.create_subscription(
                JointState,
                f"/robot/{side}/joint_state",
                partial(self._joint_state_callback, side),
                1,
            )
            self.create_subscription(
                PoseStamped,
                f"/robot/{side}/ee_pose",
                partial(self._ee_pose_callback, side),
                1,
            )

        self.timer = self.create_timer(
            1.0 / teleop_frequency_hz,
            self._control_callback,
        )
        self.get_logger().info(
            "G1-D Pico teleop ready: rate=%.1f Hz, stale=%.2f s, base=%s, "
            "has_gripper=%s, input=%s, urdf=%s"
            % (
                teleop_frequency_hz,
                self.stale_timeout_s,
                self.base_link_name,
                self.has_gripper,
                self._operator_input_source,
                self.urdf_path,
            )
        )

    def _clock_ns(self) -> int:
        return round(self._monotonic() * 1e9)

    def _keyboard_sides(self) -> tuple[ArmSide, ...]:
        if self._keyboard_control_side == "both":
            return ("left", "right")
        return (self._keyboard_control_side,)

    def _activation_intent_for_side(self, side: ArmSide):
        if self._operator_input_source == "pico":
            return PicoActivationIntent(
                source_type=side,
                value_thresh=0.5,
                thresh=1.0,
                clock_ns=self._clock_ns,
            )
        if side in self._keyboard_sides():
            return self._topic_activation_intent
        return InactiveActivationIntent()

    def _reset_intent_for_side(self, side: ArmSide):
        if self._operator_input_source == "keyboard":
            return DisabledResetIntent()
        return ResetIntent(
            source_type=G1D_RESET_BUTTONS[side],
            thresh=1.0,
            clock_ns=self._clock_ns,
        )

    def _trigger_to_gripper(self, trigger: float) -> float:
        clamped = min(max(float(trigger), 0.0), 1.0)
        return self.gripper_open_position + clamped * (
            self.gripper_closed_position - self.gripper_open_position
        )

    def _disengage_side(self, side: ArmSide, *, require_rearm: bool) -> None:
        if (
            require_rearm
            and self._topic_activation_intent is not None
            and side in self._keyboard_sides()
        ):
            self._topic_activation_intent.require_rearm()
        self.teleops[side].reset_session(require_rearm=require_rearm)
        if self._arm_state[side] != ArmEngageState.ARM_RESETTING:
            self._arm_state[side] = ArmEngageState.DEACTIVE

    def _check_side_freshness(self, side: ArmSide, now: float) -> bool:
        times = self._last_input_times[side]
        fresh = all(
            received is not None and now - received <= self.stale_timeout_s
            for received in times.values()
        )
        if not fresh:
            if (
                self._arm_state[side] != ArmEngageState.DEACTIVE
                or self.teleops[side].control_state.is_active
            ):
                self._disengage_side(side, require_rearm=True)
            return False
        if (
            self._topic_activation_intent is not None
            and side in self._keyboard_sides()
        ):
            active, _ = self._topic_activation_intent.status()
            if not active and (
                self._arm_state[side] != ArmEngageState.DEACTIVE
                or self.teleops[side].control_state.is_active
            ):
                self.teleops[side].reset_session(require_rearm=False)
                if self._arm_state[side] != ArmEngageState.ARM_RESETTING:
                    self._arm_state[side] = ArmEngageState.DEACTIVE
                return False
        return True

    def _new_header(self) -> Header:
        stamp = self.get_clock().now().to_msg()
        sec = int(getattr(stamp, "sec", 0))
        nanosec = int(getattr(stamp, "nanosec", 0))
        stamp_ns = sec * 1_000_000_000 + nanosec
        self._last_stamp_ns = max(stamp_ns, self._last_stamp_ns + 1)
        if hasattr(stamp, "sec") and hasattr(stamp, "nanosec"):
            stamp.sec, stamp.nanosec = divmod(
                self._last_stamp_ns, 1_000_000_000
            )
        return Header(stamp=stamp, frame_id=self.base_link_name)

    def _on_keyboard_activation(self, message: TeleopActivationState) -> None:
        if self._topic_activation_intent is not None:
            self._topic_activation_intent.update(message)

    def _on_keyboard_reset(self, _message: Empty) -> None:
        if self._topic_activation_intent is None:
            return
        self._topic_activation_intent.require_rearm()
        self._request_reset()

    def _on_control_status(self, message: ControlMode) -> None:
        resetting = message.data == ControlMode.RESETTING
        if resetting == self._manager_resetting:
            return
        self._manager_resetting = resetting
        if resetting:
            if self._topic_activation_intent is not None:
                self._topic_activation_intent.require_rearm()
            self._begin_reset_state()
        elif self.reset_future is None:
            self._finish_reset_state()

    def _begin_reset_state(self) -> None:
        for side in ("left", "right"):
            self._arm_state[side] = ArmEngageState.ARM_RESETTING
            self.teleops[side].begin_reset()

    def _finish_reset_state(self) -> None:
        if self._manager_resetting:
            return
        for side in ("left", "right"):
            positions = self.current_joint_positions[side]
            if positions is not None:
                self.teleops[side].update_robot_joint_state(positions)
            self._arm_state[side] = ArmEngageState.DEACTIVE
            self.teleops[side].finish_reset()

    def _vr_state_callback(self, message: VRState) -> None:
        now = self._monotonic()
        reset_requested = False
        actions: dict[ArmSide, Action] = {}
        for side in ("left", "right"):
            controller = (
                message.left_controller
                if side == "left"
                else message.right_controller
            )
            ctrl_valid = (
                controller.status != 0
                and valid_pose(controller.pose)
                and math.isfinite(controller.gripper)
            )
            if not ctrl_valid:
                self.teleops[side].control_state.reset_intent.reset()
                self._last_input_times[side]["vr"] = None
                actions[side] = Action.INVALID_VR_MSG
                continue
            self._last_input_times[side]["vr"] = now
            action = self.teleops[side].update_vr_state(message)
            actions[side] = action
            if action == Action.RESET:
                self.get_logger().info(f"G1-D {side} reset gesture received.")
                reset_requested = True
        if reset_requested:
            self._request_reset()
            return
        for side in ("left", "right"):
            self._advance_arm_engage(side, actions[side], message)

    def _advance_arm_engage(
        self, side: ArmSide, action: Action, message: VRState
    ) -> None:
        state = self._arm_state[side]
        if state == ArmEngageState.ARM_RESETTING:
            return
        if action == Action.INVALID_VR_MSG:
            if state != ArmEngageState.DEACTIVE or (
                self.teleops[side].control_state.is_active
            ):
                self._disengage_side(side, require_rearm=True)
            return
        if not self.has_gripper:
            self._arm_state[side] = (
                ArmEngageState.ACTIVE
                if action == Action.ACTIVE
                else ArmEngageState.DEACTIVE
            )
            return

        if state == ArmEngageState.DEACTIVE:
            if action == Action.ACTIVE:
                if self.current_gripper_positions[side] is None:
                    return
                self._arm_state[side] = ArmEngageState.WAITING_FOR_MATCH
            return

        if state == ArmEngageState.WAITING_FOR_MATCH:
            if action != Action.ACTIVE:
                self._arm_state[side] = ArmEngageState.DEACTIVE
                return
            gripper_val = self.current_gripper_positions[side]
            if gripper_val is None:
                return
            controller = (
                message.left_controller
                if side == "left"
                else message.right_controller
            )
            if not math.isfinite(controller.trigger):
                return
            span = abs(
                self.gripper_open_position - self.gripper_closed_position
            )
            target_gripper = self._trigger_to_gripper(controller.trigger)
            if (
                abs(target_gripper - gripper_val) / span
                >= self._match_tolerance
            ):
                return
            if not self.teleops[side].recapture_baseline():
                return
            self._arm_state[side] = ArmEngageState.ACTIVE
            return

        if state == ArmEngageState.ACTIVE and action != Action.ACTIVE:
            self._arm_state[side] = ArmEngageState.DEACTIVE

    def _joint_state_callback(
        self, side: ArmSide, message: JointState
    ) -> None:
        positions = ordered_joint_positions(
            message, self.output_joint_names[side]
        )
        if positions is None:
            self._last_input_times[side]["joints"] = None
            self.current_joint_positions[side] = None
            if self.has_gripper:
                self.current_gripper_positions[side] = None
            self._disengage_side(side, require_rearm=True)
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self.last_joint_warning_ns[side] > 2_000_000_000:
                self.get_logger().warning(
                    f"G1-D {side} joint state is incomplete or invalid."
                )
                self.last_joint_warning_ns[side] = now_ns
            return
        self._last_input_times[side]["joints"] = self._monotonic()
        arm_positions = positions[:7]
        self.current_joint_positions[side] = arm_positions
        if self.has_gripper:
            self.current_gripper_positions[side] = positions[7]
        self.teleops[side].update_robot_joint_state(arm_positions)

    def _ee_pose_callback(self, side: ArmSide, message: PoseStamped) -> None:
        if message.header.frame_id not in ("", self.base_link_name):
            self.get_logger().warning(
                f"Ignoring G1-D {side} EE pose in frame "
                f"'{message.header.frame_id}', expected "
                f"'{self.base_link_name}'."
            )
            return
        if not valid_pose(message.pose):
            self._last_input_times[side]["pose"] = None
            self._disengage_side(side, require_rearm=True)
            return
        self._last_input_times[side]["pose"] = self._monotonic()
        self.teleops[side].update_robot_ee_pose(message.pose)

    def _control_callback(self) -> None:
        now = self._monotonic()
        for side in ("left", "right"):
            fresh = self._check_side_freshness(side, now)
            if (
                not fresh
                or self.reset_future is not None
                or self._manager_resetting
                or self._arm_state[side] != ArmEngageState.ACTIVE
                or self.current_joint_positions[side] is None
            ):
                continue

            self.teleops[side].update_robot_joint_state(
                self.current_joint_positions[side]
            )
            result = self.teleops[side]()
            if result is None:
                continue

            header = self._new_header()
            self.target_pose_publishers[side].publish(
                PoseStamped(header=header, pose=result.target_ee_pose)
            )
            if result.solution is None:
                continue
            if len(result.solution) != 7 or not all(
                math.isfinite(value) for value in result.solution
            ):
                self.get_logger().error(
                    f"G1-D {side} IK returned an invalid joint solution."
                )
                continue

            positions = [float(value) for value in result.solution]
            if self.has_gripper:
                vr_msg = self.teleops[side].latest_vr_state
                if vr_msg is None:
                    continue
                controller = (
                    vr_msg.left_controller
                    if side == "left"
                    else vr_msg.right_controller
                )
                if not math.isfinite(controller.trigger):
                    continue
                positions.append(self._trigger_to_gripper(controller.trigger))

            self.command_publishers[side].publish(
                JointState(
                    header=self._new_header(),
                    name=self.output_joint_names[side],
                    position=positions,
                )
            )

    def _request_reset(self) -> None:
        if self.reset_future is not None or self._manager_resetting:
            self.get_logger().warning("G1-D reset is already in progress.")
            return
        self._begin_reset_state()
        if not self.reset_client.service_is_ready():
            self.get_logger().warning("G1-D reset service is unavailable.")
            self._finish_reset_state()
            return

        self.get_logger().info("Requesting G1-D aggregate reset.")
        try:
            future = self.reset_client.call_async(Trigger.Request())
        except Exception as error:
            self.get_logger().error(f"G1-D reset request failed: {error}")
            self._finish_reset_state()
            return
        self._reset_generation += 1
        generation = self._reset_generation
        self.reset_future = future
        future.add_done_callback(partial(self._reset_result, generation))

    def _reset_result(self, generation: int, future) -> None:
        if self._destroying or generation != self._reset_generation:
            return
        try:
            response = future.result()
            if response.success:
                self.get_logger().info("G1-D reset completed successfully.")
            else:
                self.get_logger().warning(
                    f"G1-D reset failed: {response.message}"
                )
        except Exception as error:
            self.get_logger().error(f"G1-D reset service failed: {error}")
        finally:
            self._finish_reset_state()
            self.reset_future = None

    def destroy_node(self) -> bool:
        """Invalidate pending reset callbacks before node teardown."""
        self._destroying = True
        self._reset_generation += 1
        self.reset_future = None
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = G1dPicoVRTeleOpNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

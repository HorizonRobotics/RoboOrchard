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
import time
from collections.abc import Callable, Sequence
from typing import Literal

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from robo_orchard_pico_msg_ros2.msg import VRState
from robo_orchard_revo2_ros2.kinematics import (
    REVO2_DOF,
    REVO2_JOINT_LIMITS_RAD,
    default_joint_names,
    validate_joint_names,
)
from robo_orchard_teleop_msg_ros2.msg import ControlMode, TeleopActivationState
from robo_orchard_teleop_ros2.activation.intent import TopicActivationMonitor
from robo_orchard_teleop_ros2.bridge.pico.intent import PicoActivationIntent

HandSide = Literal["left", "right"]

PICO_GRIP_VALUE_THRESH = 0.5
PICO_HOLD_DURATION_S = 1.0

DEFAULT_OPEN_POSE_RAD: tuple[float, ...] = (
    0.0,
    1.242672,
    0.0,
    0.0,
    0.0,
    0.0,
)
DEFAULT_CLOSE_POSE_RAD: tuple[float, ...] = (
    0.57596,
    1.55334,
    1.41,
    1.41,
    1.41,
    1.41,
)


def _validate_pose_rad(name: str, values: Sequence[float]) -> list[float]:
    if len(values) != REVO2_DOF:
        raise ValueError(
            f"{name} must contain {REVO2_DOF} joint angles, got {len(values)}"
        )
    pose: list[float] = []
    for idx, (val, upper) in enumerate(
        zip(values, REVO2_JOINT_LIMITS_RAD, strict=True)
    ):
        numeric = float(val)
        if not math.isfinite(numeric) or not 0.0 <= numeric <= upper:
            raise ValueError(
                f"{name}[{idx}] must be finite and within [0.0, {upper}], "
                f"got {val}"
            )
        pose.append(numeric)
    return pose


def interpolate_power_grasp(
    trigger: float,
    open_pose_rad: Sequence[float] = DEFAULT_OPEN_POSE_RAD,
    close_pose_rad: Sequence[float] = DEFAULT_CLOSE_POSE_RAD,
) -> list[float]:
    """Interpolate a single-stage linear power grasp over ``trigger``.

    With ``open_pose_rad`` pre-abducting ``thumb_metacarpal_joint`` into
    opposition, ``0 <= trigger <= 1`` maps linearly from open to closed with
    zero deadzone while keeping the thumb clear of the index finger.
    """
    if not math.isfinite(trigger) or not 0.0 <= trigger <= 1.0:
        raise ValueError("trigger must be finite and within [0.0, 1.0]")

    return [
        float(start + trigger * (end - start))
        for start, end in zip(open_pose_rad, close_pose_rad, strict=True)
    ]


class Revo2PicoVRTeleOpNode(Node):
    """Map Pico VR controller trigger to BrainCo Revo2 power-grasp targets."""

    def __init__(
        self,
        *,
        monotonic_fn: Callable[[], float] = time.monotonic,
        **kwargs,
    ) -> None:
        super().__init__("revo2_pico_vr_teleop", **kwargs)
        self._monotonic = monotonic_fn

        self.declare_parameter("hand_sides", ["left", "right"])
        self.declare_parameter("vr_topic", "/pico_bridge/vr_state")
        self.declare_parameter("control_status_topic", "/robot/control/status")
        self.declare_parameter("operator_input_source", "pico")
        self.declare_parameter("keyboard_control_side", "both")
        self.declare_parameter(
            "keyboard_activation_topic", "/teleop/activation/state"
        )
        self.declare_parameter("keyboard_activation_timeout_s", 0.2)
        self.declare_parameter("teleop_frequency_hz", 30.0)
        self.declare_parameter("stale_timeout_s", 0.3)
        self.declare_parameter("open_pose_rad", list(DEFAULT_OPEN_POSE_RAD))
        self.declare_parameter("close_pose_rad", list(DEFAULT_CLOSE_POSE_RAD))
        self.declare_parameter(
            "left_joint_command_topic", "/robot/left_hand/joint_cmd"
        )
        self.declare_parameter(
            "right_joint_command_topic", "/robot/right_hand/joint_cmd"
        )
        self.declare_parameter("left_joint_names", default_joint_names("left"))
        self.declare_parameter(
            "right_joint_names", default_joint_names("right")
        )

        raw_sides = [
            str(s).strip() for s in self.get_parameter("hand_sides").value
        ]
        if (
            not raw_sides
            or any(s not in ("left", "right") for s in raw_sides)
            or len(set(raw_sides)) != len(raw_sides)
        ):
            raise ValueError(
                "hand_sides must be a non-empty unique subset of "
                "['left', 'right']"
            )
        self.hand_sides: tuple[HandSide, ...] = tuple(raw_sides)  # type: ignore[assignment]

        self.vr_topic = str(self.get_parameter("vr_topic").value).strip()
        self.control_status_topic = str(
            self.get_parameter("control_status_topic").value
        ).strip()
        if not self.vr_topic or not self.control_status_topic:
            raise ValueError(
                "vr_topic and control_status_topic must not be empty"
            )

        self.operator_input_source = str(
            self.get_parameter("operator_input_source").value
        ).strip()
        if self.operator_input_source not in ("pico", "keyboard"):
            raise ValueError(
                "operator_input_source must be 'pico' or 'keyboard'"
            )

        self.keyboard_control_side = str(
            self.get_parameter("keyboard_control_side").value
        ).strip()
        if self.keyboard_control_side not in ("left", "right", "both"):
            raise ValueError(
                "keyboard_control_side must be 'left', 'right', or 'both'"
            )

        self.keyboard_activation_topic = str(
            self.get_parameter("keyboard_activation_topic").value
        ).strip()
        if not self.keyboard_activation_topic:
            raise ValueError("keyboard_activation_topic must not be empty")

        self.keyboard_activation_timeout_s = float(
            self.get_parameter("keyboard_activation_timeout_s").value
        )
        if (
            not math.isfinite(self.keyboard_activation_timeout_s)
            or self.keyboard_activation_timeout_s <= 0.0
        ):
            raise ValueError(
                "keyboard_activation_timeout_s must be positive and finite"
            )

        self.teleop_frequency_hz = float(
            self.get_parameter("teleop_frequency_hz").value
        )
        if (
            not math.isfinite(self.teleop_frequency_hz)
            or self.teleop_frequency_hz <= 0.0
        ):
            raise ValueError("teleop_frequency_hz must be positive and finite")

        self.stale_timeout_s = float(
            self.get_parameter("stale_timeout_s").value
        )
        if (
            not math.isfinite(self.stale_timeout_s)
            or self.stale_timeout_s <= 0
        ):
            raise ValueError("stale_timeout_s must be positive and finite")

        self.open_pose_rad = _validate_pose_rad(
            "open_pose_rad", self.get_parameter("open_pose_rad").value
        )
        self.close_pose_rad = _validate_pose_rad(
            "close_pose_rad", self.get_parameter("close_pose_rad").value
        )

        self.joint_names: dict[HandSide, list[str]] = {}
        self.command_publishers = {}
        for side in self.hand_sides:
            raw_names = list(self.get_parameter(f"{side}_joint_names").value)
            self.joint_names[side] = validate_joint_names(raw_names)
            topic = str(
                self.get_parameter(f"{side}_joint_command_topic").value
            ).strip()
            if not topic:
                raise ValueError(
                    f"{side}_joint_command_topic must not be empty"
                )
            self.command_publishers[side] = self.create_publisher(
                JointState, topic, 1
            )

        self._pico_intents: dict[HandSide, PicoActivationIntent] = {
            side: PicoActivationIntent(
                source_type=side,
                value_thresh=PICO_GRIP_VALUE_THRESH,
                thresh=PICO_HOLD_DURATION_S,
            )
            for side in self.hand_sides
        }
        self._keyboard_monitor: TopicActivationMonitor | None = (
            TopicActivationMonitor(
                self.keyboard_activation_timeout_s,
                monotonic=self._monotonic,
            )
            if self.operator_input_source == "keyboard"
            else None
        )

        self._latest_vr: VRState | None = None
        self._latest_vr_monotonic: float | None = None
        self._resetting = False
        self._pico_press_start_monotonic: dict[HandSide, float | None] = {
            side: None for side in self.hand_sides
        }
        self._pico_active: dict[HandSide, bool] = {
            side: False for side in self.hand_sides
        }
        self._pico_rearm_required: dict[HandSide, bool] = {
            side: False for side in self.hand_sides
        }

        self.create_subscription(VRState, self.vr_topic, self._on_vr_state, 1)
        self.create_subscription(
            ControlMode,
            self.control_status_topic,
            self._on_control_status,
            10,
        )
        if self._keyboard_monitor is not None:
            self.create_subscription(
                TeleopActivationState,
                self.keyboard_activation_topic,
                self._on_keyboard_activation,
                1,
            )

        self._timer = self.create_timer(
            1.0 / self.teleop_frequency_hz, self._on_timer
        )

    def _keyboard_side_enabled(self, side: HandSide) -> bool:
        return self.keyboard_control_side in ("both", side)

    def _disengage_side(self, side: HandSide, *, require_rearm: bool) -> None:
        self._pico_intents[side].reset()
        self._pico_press_start_monotonic[side] = None
        self._pico_active[side] = False
        if require_rearm:
            self._pico_rearm_required[side] = True

    def _on_keyboard_activation(self, message: TeleopActivationState) -> None:
        if self._keyboard_monitor is not None:
            self._keyboard_monitor.update(message)

    def _on_control_status(self, message: ControlMode) -> None:
        is_resetting = message.data == ControlMode.RESETTING
        if is_resetting:
            self._resetting = True
            if self._keyboard_monitor is not None:
                self._keyboard_monitor.require_rearm()
            for side in self.hand_sides:
                self._disengage_side(side, require_rearm=True)
        else:
            self._resetting = False

    def _on_vr_state(self, message: VRState) -> None:
        now = self._monotonic()
        self._latest_vr = message
        self._latest_vr_monotonic = now
        if self._resetting:
            return

        for side in self.hand_sides:
            controller = (
                message.left_controller
                if side == "left"
                else message.right_controller
            )
            if (
                controller.status == 0
                or not math.isfinite(controller.trigger)
                or not 0.0 <= controller.trigger <= 1.0
                or not math.isfinite(controller.gripper)
            ):
                self._disengage_side(side, require_rearm=False)
                if (
                    self._keyboard_monitor is not None
                    and self._keyboard_side_enabled(side)
                ):
                    self._keyboard_monitor.require_rearm()
                continue

            if self.operator_input_source != "pico":
                continue

            intent = self._pico_intents[side]
            pressed = intent.is_pressed(message)
            if self._pico_rearm_required[side]:
                if not pressed:
                    self._pico_rearm_required[side] = False
                    self._pico_press_start_monotonic[side] = None
                    intent.reset()
                self._pico_active[side] = False
                continue
            if not pressed:
                self._pico_press_start_monotonic[side] = None
                self._pico_active[side] = False
                continue
            press_start = self._pico_press_start_monotonic[side]
            if press_start is None:
                self._pico_press_start_monotonic[side] = now
                press_start = now
            self._pico_active[side] = now - press_start >= PICO_HOLD_DURATION_S

    def _side_active(self, side: HandSide, now: float) -> bool:
        if self.operator_input_source == "pico":
            if self._pico_rearm_required[side]:
                return False
            return self._pico_active[side]

        assert self._keyboard_monitor is not None
        if not self._keyboard_side_enabled(side):
            return False
        active, _ = self._keyboard_monitor.status(now)
        return active

    def _on_timer(self) -> None:
        if self._resetting:
            return
        now = self._monotonic()
        if self._latest_vr is None or self._latest_vr_monotonic is None:
            for side in self.hand_sides:
                self._disengage_side(side, require_rearm=False)
            return
        if now - self._latest_vr_monotonic > self.stale_timeout_s:
            if self._keyboard_monitor is not None:
                self._keyboard_monitor.require_rearm()
            for side in self.hand_sides:
                self._disengage_side(
                    side,
                    require_rearm=self._pico_intents[side].is_pressed(
                        self._latest_vr
                    ),
                )
            return

        message = self._latest_vr
        header = Header(stamp=self.get_clock().now().to_msg())

        for side in self.hand_sides:
            controller = (
                message.left_controller
                if side == "left"
                else message.right_controller
            )
            if (
                controller.status == 0
                or not math.isfinite(controller.trigger)
                or not 0.0 <= controller.trigger <= 1.0
            ):
                self._disengage_side(side, require_rearm=False)
                if (
                    self._keyboard_monitor is not None
                    and self._keyboard_side_enabled(side)
                ):
                    self._keyboard_monitor.require_rearm()
                continue

            if not self._side_active(side, now):
                continue

            positions = interpolate_power_grasp(
                float(controller.trigger),
                open_pose_rad=self.open_pose_rad,
                close_pose_rad=self.close_pose_rad,
            )
            self.command_publishers[side].publish(
                JointState(
                    header=header,
                    name=list(self.joint_names[side]),
                    position=positions,
                )
            )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Revo2PicoVRTeleOpNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

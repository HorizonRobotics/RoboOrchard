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
from typing import Callable

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from robo_orchard_teleop_msg_ros2.msg import ControlMode, TeleopActivationState
from robo_orchard_teleop_ros2.activation.intent import TopicActivationMonitor
from robo_orchard_teleop_ros2.bridge.feetech.mapping import (
    CommandTrackingWatchdog,
    FeetechJointMapper,
    TakeoverState,
    TakeoverStateHysteresis,
    gripper_haptic_wall_effort,
    ordered_positions,
)

DEFAULT_LEADER_JOINT_NAMES = [f"leader_joint_{index}" for index in range(1, 8)]
DEFAULT_FOLLOWER_JOINT_NAMES = [
    f"follower_joint_{index}" for index in range(1, 8)
]


class FeetechJointTeleopNode(Node):
    """Map one arm's leader joints from a Feetech bus to follower commands."""

    def __init__(
        self,
        *,
        monotonic: Callable[[], float] = time.monotonic,
        **kwargs,
    ) -> None:
        super().__init__("feetech_joint_teleop_node", **kwargs)
        self._monotonic = monotonic
        self._declare_parameters()
        self._validate_parameters()

        self._leader_joint_names = [
            str(value)
            for value in self.get_parameter("leader_joint_names").value
        ]
        self._follower_joint_names = [
            str(value)
            for value in self.get_parameter("follower_joint_names").value
        ]
        self._input_timeout_s = float(
            self.get_parameter("input_timeout_s").value
        )
        self._mapping_mode = (
            str(self.get_parameter("mapping_mode").value).strip().lower()
        )
        has_gripper = bool(self.get_parameter("has_gripper").value)
        tracking_entry_threshold_rad = float(
            self.get_parameter("alignment_threshold_rad").value
        )
        self._state_hysteresis = TakeoverStateHysteresis(
            tracking_entry_threshold_rad,
            float(self.get_parameter("tracking_fallback_threshold_rad").value),
            float(self.get_parameter("tracking_fallback_timeout_s").value),
        )
        teleop_frequency_hz = float(
            self.get_parameter("teleop_frequency_hz").value
        )
        self._mapper = FeetechJointMapper(
            self.get_parameter("joint_directions").value,
            self.get_parameter("joint_scales").value,
            self.get_parameter("joint_offsets_rad").value,
            float(self.get_parameter("max_step_rad").value),
            lower_limits_rad=self.get_parameter(
                "joint_lower_limits_rad"
            ).value,
            upper_limits_rad=self.get_parameter(
                "joint_upper_limits_rad"
            ).value,
            has_gripper=has_gripper,
            gripper_max_step_rad=float(
                self.get_parameter("gripper_max_step_rad").value
            ),
            gripper_max_velocity_rad_s=float(
                self.get_parameter("gripper_max_velocity_rad_s").value
            ),
            gripper_max_acceleration_rad_s2=float(
                self.get_parameter("gripper_max_acceleration_rad_s2").value
            ),
            mapping_mode=self._mapping_mode,
            teleop_frequency_hz=teleop_frequency_hz,
            alignment_max_velocity_rad_s=float(
                self.get_parameter("alignment_max_velocity_rad_s").value
            ),
            alignment_max_acceleration_rad_s2=float(
                self.get_parameter("alignment_max_acceleration_rad_s2").value
            ),
            tracking_max_velocity_rad_s=float(
                self.get_parameter("tracking_max_velocity_rad_s").value
            ),
            tracking_max_acceleration_rad_s2=float(
                self.get_parameter("tracking_max_acceleration_rad_s2").value
            ),
            monotonic=self._monotonic,
        )
        self._tracking_watchdog = CommandTrackingWatchdog(
            float(self.get_parameter("max_command_tracking_error_rad").value),
            float(self.get_parameter("tracking_error_timeout_s").value),
            arm_joint_count=self._mapper.arm_joint_count,
        )
        activation_timeout_s = float(
            self.get_parameter("activation_timeout_s").value
        )
        self._activation = TopicActivationMonitor(
            activation_timeout_s,
            monotonic=self._monotonic,
        )
        self._leader_positions: list[float] | None = None
        self._follower_positions: list[float] | None = None
        self._leader_time_s: float | None = None
        self._follower_time_s: float | None = None
        self._manager_resetting = False
        self._state = TakeoverState.INACTIVE
        self._reported_reason: str | None = None
        self._reported_state: TakeoverState | None = None

        self._publisher = self.create_publisher(
            JointState, str(self.get_parameter("output_topic").value), 1
        )
        self._state_publisher = self.create_publisher(
            String, str(self.get_parameter("state_topic").value), 1
        )
        haptic_topic = str(
            self.get_parameter("gripper_haptic_effort_topic").value
        ).strip()
        self._gripper_close_direction = float(
            self.get_parameter("gripper_close_direction").value
        )
        self._gripper_haptic_deadband_rad = float(
            self.get_parameter("gripper_haptic_deadband_rad").value
        )
        self._gripper_haptic_stiffness = float(
            self.get_parameter("gripper_haptic_stiffness_raw_per_rad").value
        )
        self._gripper_haptic_max_effort = float(
            self.get_parameter("gripper_haptic_max_effort_raw").value
        )
        self._haptic_nonzero = False
        self._haptic_publisher = (
            self.create_publisher(JointState, haptic_topic, 1)
            if has_gripper and haptic_topic
            else None
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter("leader_topic").value),
            self._on_leader_state,
            1,
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter("follower_topic").value),
            self._on_follower_state,
            1,
        )
        self.create_subscription(
            TeleopActivationState,
            str(self.get_parameter("activation_topic").value),
            self._on_activation_state,
            1,
        )
        self.create_subscription(
            ControlMode,
            str(self.get_parameter("control_status_topic").value),
            self._on_control_status,
            10,
        )
        self.create_timer(1.0 / teleop_frequency_hz, self._control_tick)
        self.get_logger().info(f"Feetech mapping mode: {self._mapping_mode}")
        self._report_state()

    def _declare_parameters(self) -> None:
        self.declare_parameter("leader_topic", "/feetech_bridge/joint_state")
        self.declare_parameter("follower_topic", "/robot/joint_state")
        self.declare_parameter("activation_topic", "/teleop/activation/state")
        self.declare_parameter("control_status_topic", "/robot/control/status")
        self.declare_parameter("output_topic", "/feetech_teleop/joint_cmd")
        self.declare_parameter("state_topic", "/feetech_teleop/state")
        self.declare_parameter(
            "leader_joint_names", DEFAULT_LEADER_JOINT_NAMES
        )
        self.declare_parameter(
            "follower_joint_names", DEFAULT_FOLLOWER_JOINT_NAMES
        )
        self.declare_parameter("has_gripper", False)
        self.declare_parameter("joint_directions", [1.0] * 7)
        self.declare_parameter("joint_scales", [1.0] * 7)
        self.declare_parameter("joint_offsets_rad", [math.nan] * 7)
        self.declare_parameter("joint_lower_limits_rad", [math.nan] * 7)
        self.declare_parameter("joint_upper_limits_rad", [math.nan] * 7)
        self.declare_parameter("gripper_max_step_rad", 1.0)
        self.declare_parameter("gripper_max_velocity_rad_s", 3.0)
        self.declare_parameter("gripper_max_acceleration_rad_s2", 15.0)
        self.declare_parameter("gripper_haptic_effort_topic", "")
        self.declare_parameter("gripper_close_direction", -1.0)
        self.declare_parameter("gripper_haptic_deadband_rad", 0.25)
        self.declare_parameter("gripper_haptic_stiffness_raw_per_rad", 730.0)
        self.declare_parameter("gripper_haptic_max_effort_raw", 220.0)
        self.declare_parameter("mapping_mode", "absolute")
        self.declare_parameter("input_timeout_s", 0.1)
        self.declare_parameter("activation_timeout_s", 0.2)
        self.declare_parameter("max_step_rad", 0.15)
        self.declare_parameter("alignment_threshold_rad", 0.1570796327)
        self.declare_parameter("tracking_fallback_threshold_rad", 1.0)
        self.declare_parameter("tracking_fallback_timeout_s", 0.15)
        self.declare_parameter("alignment_max_velocity_rad_s", 0.3)
        self.declare_parameter("alignment_max_acceleration_rad_s2", 1.2)
        self.declare_parameter("tracking_max_velocity_rad_s", 2.0)
        self.declare_parameter("tracking_max_acceleration_rad_s2", 4.5)
        self.declare_parameter("max_command_tracking_error_rad", 0.35)
        self.declare_parameter("tracking_error_timeout_s", 0.5)
        self.declare_parameter("teleop_frequency_hz", 200.0)

    def _validate_parameters(self) -> None:
        topic_names = (
            "leader_topic",
            "follower_topic",
            "activation_topic",
            "control_status_topic",
            "output_topic",
            "state_topic",
        )
        for name in topic_names:
            if not str(self.get_parameter(name).value).strip():
                raise ValueError(f"Parameter '{name}' must not be empty")
        has_gripper = bool(self.get_parameter("has_gripper").value)
        min_joints = 2 if has_gripper else 1
        for name in ("leader_joint_names", "follower_joint_names"):
            values = [
                str(value).strip() for value in self.get_parameter(name).value
            ]
            if (
                len(values) < min_joints
                or len(set(values)) != len(values)
                or any(not value for value in values)
            ):
                raise ValueError(
                    f"Parameter '{name}' needs at least {min_joints} unique "
                    "non-empty joint name(s)"
                )
        count = len(self.get_parameter("leader_joint_names").value)
        if len(self.get_parameter("follower_joint_names").value) != count:
            raise ValueError("leader and follower joint counts must match")
        for parameter in (
            "joint_directions",
            "joint_scales",
            "joint_offsets_rad",
            "joint_lower_limits_rad",
            "joint_upper_limits_rad",
        ):
            if len(self.get_parameter(parameter).value) != count:
                raise ValueError(
                    f"{parameter} must match configured joint count"
                )
        mapping_mode = (
            str(self.get_parameter("mapping_mode").value).strip().lower()
        )
        if mapping_mode not in {"absolute", "relative"}:
            raise ValueError(
                "Parameter 'mapping_mode' must be 'absolute' or 'relative'"
            )
        positive_parameters = (
            "input_timeout_s",
            "activation_timeout_s",
            "max_step_rad",
            "gripper_max_step_rad",
            "gripper_max_velocity_rad_s",
            "gripper_max_acceleration_rad_s2",
            "alignment_threshold_rad",
            "tracking_fallback_threshold_rad",
            "tracking_fallback_timeout_s",
            "alignment_max_velocity_rad_s",
            "alignment_max_acceleration_rad_s2",
            "tracking_max_velocity_rad_s",
            "tracking_max_acceleration_rad_s2",
            "max_command_tracking_error_rad",
            "tracking_error_timeout_s",
            "teleop_frequency_hz",
        )
        for name in positive_parameters:
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f"Parameter '{name}' must be positive and finite"
                )
        if float(
            self.get_parameter("tracking_fallback_threshold_rad").value
        ) <= float(self.get_parameter("alignment_threshold_rad").value):
            raise ValueError(
                "tracking_fallback_threshold_rad must exceed "
                "alignment_threshold_rad"
            )
        close_dir = float(self.get_parameter("gripper_close_direction").value)
        if not math.isfinite(close_dir) or close_dir not in {-1.0, 1.0}:
            raise ValueError(
                "Parameter 'gripper_close_direction' must be -1 or 1"
            )
        deadband = float(
            self.get_parameter("gripper_haptic_deadband_rad").value
        )
        if not math.isfinite(deadband) or deadband < 0.0:
            raise ValueError(
                "Parameter 'gripper_haptic_deadband_rad' must be "
                "non-negative and finite"
            )
        for name in (
            "gripper_haptic_stiffness_raw_per_rad",
            "gripper_haptic_max_effort_raw",
        ):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f"Parameter '{name}' must be positive and finite"
                )

    def _on_leader_state(self, message: JointState) -> None:
        try:
            self._leader_positions = ordered_positions(
                message.name, message.position, self._leader_joint_names
            )
        except ValueError as error:
            self._leader_positions = None
            self._leader_time_s = None
            self._fail_closed(f"invalid leader state: {error}")
            return
        self._leader_time_s = self._monotonic()

    def _on_follower_state(self, message: JointState) -> None:
        try:
            self._follower_positions = ordered_positions(
                message.name, message.position, self._follower_joint_names
            )
        except ValueError as error:
            self._follower_positions = None
            self._follower_time_s = None
            self._fail_closed(f"invalid follower state: {error}")
            return
        self._follower_time_s = self._monotonic()

    def _on_activation_state(self, message: TeleopActivationState) -> None:
        self._activation.update(message)
        self._control_tick()

    def _on_control_status(self, message: ControlMode) -> None:
        resetting = message.data == ControlMode.RESETTING
        if resetting == self._manager_resetting:
            return
        self._manager_resetting = resetting
        self._activation.require_rearm()
        if resetting:
            self._clear_gripper_haptic()
            self._mapper.stop()
            self._state_hysteresis.reset()
            self._tracking_watchdog.reset()
            self._set_state(TakeoverState.INACTIVE)
            self._report("manager resetting; mapping session cleared")
        else:
            self._report("manager reset finished; activation release required")

    def _control_tick(self) -> None:
        if self._manager_resetting:
            return
        now_s = self._monotonic()
        active, activation_reason = self._activation.status(now_s)
        inputs_ready, input_reason = self._inputs_ready(now_s)

        if self._state == TakeoverState.FAULT_LOCKOUT:
            if not active and activation_reason == "inactive" and inputs_ready:
                self._set_state(TakeoverState.INACTIVE)
                self._report("activation released; ready to rearm")
            return

        if not inputs_ready:
            if self._mapper.active:
                self._fail_closed(input_reason)
            else:
                self._report(input_reason)
            return

        if active:
            self._run_active(now_s)
            return

        if activation_reason == "inactive":
            self._handle_release()
            return

        unavailable_reason = f"activation {activation_reason}"
        if self._mapper.active:
            self._fail_closed(unavailable_reason)
        else:
            self._report(unavailable_reason)

    def _run_active(self, now_s: float) -> None:
        assert self._leader_positions is not None
        assert self._follower_positions is not None
        try:
            maximum_error = self._current_mapping_error()
            if self._mapper.active:
                self._mapper.validate_target_step(self._leader_positions)
        except ValueError as error:
            self._fail_closed(f"mapped target rejected: {error}")
            return
        desired_state = (
            TakeoverState.TELEOPERATING
            if self._mapping_mode == "relative"
            else self._state_hysteresis.select(
                self._mapper.state, maximum_error, now_s
            )
        )
        if self._mapper.state != desired_state:
            if self._mapper.active:
                self._change_state(desired_state, maximum_error)
            else:
                self._start_state(desired_state, maximum_error)
            return
        if self._watchdog_timed_out(now_s):
            return
        operation = (
            "alignment"
            if desired_state == TakeoverState.ALIGNING
            else "teleoperation"
        )
        self._publish_next_command(operation)

    def _start_state(self, state: TakeoverState, maximum_error: float) -> None:
        assert self._leader_positions is not None
        assert self._follower_positions is not None
        try:
            initial = self._mapper.start(
                self._leader_positions,
                self._follower_positions,
                state,
            )
        except ValueError as error:
            self._fail_closed(f"cannot start {state.value}: {error}")
            return
        self._publish(initial)
        self._tracking_watchdog.reset()
        self._set_state(state)
        self.get_logger().info(
            f"Feetech {state.value} maximum joint error: "
            f"{maximum_error:.3f} rad"
        )

    def _change_state(
        self, state: TakeoverState, maximum_error: float
    ) -> None:
        if state != TakeoverState.TELEOPERATING:
            self._clear_gripper_haptic()
        self._mapper.set_state(state)
        self._tracking_watchdog.reset()
        self._set_state(state)
        self.get_logger().info(
            f"Feetech {state.value} maximum joint error: "
            f"{maximum_error:.3f} rad"
        )

    def _publish_next_command(self, operation: str) -> bool:
        assert self._leader_positions is not None
        try:
            command = self._mapper.map(self._leader_positions)
        except ValueError as error:
            self._fail_closed(f"{operation} command rejected: {error}")
            return False
        self._publish(command)
        self._publish_gripper_haptic(command)
        return True

    def _watchdog_timed_out(self, now_s: float) -> bool:
        command = self._mapper.last_command
        if command is None or self._follower_positions is None:
            return False
        follower = self._mapper.clamp_positions(self._follower_positions)
        timed_out, maximum_error = self._tracking_watchdog.update(
            command, follower, now_s
        )
        if not timed_out:
            return False
        self._fail_closed(
            "command tracking error exceeded threshold: "
            f"{maximum_error:.3f} rad"
        )
        return True

    def _handle_release(self) -> None:
        self._state_hysteresis.reset()
        if self._mapper.active:
            self._stop_motion()
        self._set_state(TakeoverState.INACTIVE)
        self._report("activation released")

    def _current_mapping_error(self) -> float:
        assert self._leader_positions is not None
        assert self._follower_positions is not None
        return self._mapper.maximum_error(
            self._leader_positions, self._follower_positions
        )

    def _inputs_ready(self, now_s: float) -> tuple[bool, str]:
        if self._leader_positions is None or self._leader_time_s is None:
            return False, "leader state unavailable"
        if self._follower_positions is None or self._follower_time_s is None:
            return False, "follower state unavailable"
        if now_s - self._leader_time_s > self._input_timeout_s:
            return False, "leader state timeout"
        if now_s - self._follower_time_s > self._input_timeout_s:
            return False, "follower state timeout"
        return True, "ready"

    def _fail_closed(self, reason: str) -> None:
        self._state_hysteresis.reset()
        if self._state != TakeoverState.FAULT_LOCKOUT:
            self._activation.require_rearm()
            self._stop_motion()
            self._set_state(TakeoverState.FAULT_LOCKOUT)
        self._report(reason)

    def _stop_motion(self) -> None:
        self._clear_gripper_haptic()
        if self._mapper.active:
            now_s = self._monotonic()
            last_command = self._mapper.last_command
            if (
                self._follower_positions is not None
                and self._follower_time_s is not None
                and now_s - self._follower_time_s <= self._input_timeout_s
            ):
                hold = self._mapper.clamp_positions(self._follower_positions)
                if self._mapper.has_gripper and last_command is not None:
                    hold[-1] = last_command[-1]
                self._publish(hold)
            self._mapper.stop()
        self._tracking_watchdog.reset()

    def _publish_gripper_haptic(self, command: list[float]) -> None:
        if self._haptic_publisher is None or self._follower_positions is None:
            return
        if self._mapper.state != TakeoverState.TELEOPERATING:
            self._clear_gripper_haptic()
            return
        follower_gripper = self._mapper.clamp_positions(
            self._follower_positions
        )[-1]
        effort = gripper_haptic_wall_effort(
            command[-1],
            follower_gripper,
            leader_to_follower_direction=self._mapper.directions[-1],
            follower_close_direction=self._gripper_close_direction,
            deadband_rad=self._gripper_haptic_deadband_rad,
            stiffness_raw_per_rad=self._gripper_haptic_stiffness,
            max_effort_raw=self._gripper_haptic_max_effort,
        )
        if effort == 0.0 and not self._haptic_nonzero:
            return
        self._haptic_nonzero = effort != 0.0
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [self._leader_joint_names[-1]]
        message.effort = [effort]
        self._haptic_publisher.publish(message)

    def _clear_gripper_haptic(self) -> None:
        if self._haptic_publisher is None or not self._haptic_nonzero:
            return
        self._haptic_nonzero = False
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [self._leader_joint_names[-1]]
        message.effort = [0.0]
        self._haptic_publisher.publish(message)

    def _publish(self, positions: list[float]) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = self._follower_joint_names
        message.position = positions
        self._publisher.publish(message)

    def _set_state(self, state: TakeoverState) -> None:
        if state != self._state:
            self._reported_reason = None
        self._state = state
        self._report_state()

    def _report_state(self) -> None:
        if self._state == self._reported_state:
            return
        self._reported_state = self._state
        self._state_publisher.publish(String(data=self._state.value))
        self.get_logger().info(f"Feetech teleop state: {self._state.value}")

    def _report(self, reason: str) -> None:
        if reason == self._reported_reason:
            return
        self._reported_reason = reason
        self.get_logger().warning(f"Feetech teleop status: {reason}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FeetechJointTeleopNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

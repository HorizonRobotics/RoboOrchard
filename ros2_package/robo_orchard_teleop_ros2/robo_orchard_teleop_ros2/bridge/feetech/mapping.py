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
from collections.abc import Sequence
from enum import Enum
from typing import Callable


class TakeoverState(str, Enum):
    """Lifecycle state for Feetech leader-to-follower joint teleoperation."""

    INACTIVE = "inactive"
    ALIGNING = "aligning"
    TELEOPERATING = "teleoperating"
    FAULT_LOCKOUT = "fault_lockout"


class TakeoverStateHysteresis:
    """Select ``ALIGNING`` or ``TELEOPERATING`` with dwell hysteresis."""

    def __init__(
        self,
        tracking_entry_threshold_rad: float,
        alignment_entry_threshold_rad: float,
        alignment_entry_dwell_s: float,
    ) -> None:
        parameters = {
            "tracking_entry_threshold_rad": tracking_entry_threshold_rad,
            "alignment_entry_threshold_rad": alignment_entry_threshold_rad,
            "alignment_entry_dwell_s": alignment_entry_dwell_s,
        }
        for name, value in parameters.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive and finite")
        if alignment_entry_threshold_rad <= tracking_entry_threshold_rad:
            raise ValueError(
                "alignment_entry_threshold_rad must exceed "
                "tracking_entry_threshold_rad"
            )
        self.tracking_entry_threshold_rad = float(tracking_entry_threshold_rad)
        self.alignment_entry_threshold_rad = float(
            alignment_entry_threshold_rad
        )
        self.alignment_entry_dwell_s = float(alignment_entry_dwell_s)
        self._alignment_exceeded_since_s: float | None = None

    def reset(self) -> None:
        self._alignment_exceeded_since_s = None

    def select(
        self,
        current_state: TakeoverState,
        maximum_error_rad: float,
        now_s: float,
    ) -> TakeoverState:
        if not math.isfinite(maximum_error_rad) or maximum_error_rad < 0.0:
            raise ValueError(
                "maximum_error_rad must be finite and non-negative"
            )
        if not math.isfinite(now_s):
            raise ValueError("now_s must be finite")

        if current_state == TakeoverState.INACTIVE:
            self.reset()
            return TakeoverState.ALIGNING

        if current_state == TakeoverState.ALIGNING:
            self.reset()
            if maximum_error_rad <= self.tracking_entry_threshold_rad:
                return TakeoverState.TELEOPERATING
            return TakeoverState.ALIGNING

        if current_state != TakeoverState.TELEOPERATING:
            raise ValueError(f"unsupported takeover state: {current_state}")

        if maximum_error_rad < self.alignment_entry_threshold_rad:
            self.reset()
            return TakeoverState.TELEOPERATING
        if self._alignment_exceeded_since_s is None:
            self._alignment_exceeded_since_s = now_s
            return TakeoverState.TELEOPERATING
        if (
            now_s - self._alignment_exceeded_since_s
            < self.alignment_entry_dwell_s
        ):
            return TakeoverState.TELEOPERATING
        self.reset()
        return TakeoverState.ALIGNING


def ordered_positions(
    names: Sequence[str],
    positions: Sequence[float],
    expected_names: Sequence[str],
) -> list[float]:
    """Extract finite joint positions in ``expected_names`` order."""
    if not expected_names:
        raise ValueError("expected_names must not be empty")
    if not names:
        if len(positions) != len(expected_names):
            raise ValueError("joint state must match configured positions")
        ordered = [float(value) for value in positions]
    else:
        if len(names) != len(positions):
            raise ValueError(
                "joint names and positions must have equal length"
            )
        by_name = dict(zip(names, positions, strict=True))
        if len(by_name) != len(names):
            raise ValueError("joint names must be unique")
        missing = [name for name in expected_names if name not in by_name]
        if missing:
            raise ValueError(f"joint state is missing names: {missing}")
        ordered = [float(by_name[name]) for name in expected_names]
    if any(not math.isfinite(value) for value in ordered):
        raise ValueError("joint positions must be finite")
    return ordered


def gripper_haptic_wall_effort(
    target_rad: float,
    follower_rad: float,
    *,
    leader_to_follower_direction: float,
    follower_close_direction: float,
    deadband_rad: float,
    stiffness_raw_per_rad: float,
    max_effort_raw: float,
) -> float:
    """Compute unilateral spring-wall leader effort resisting extra squeeze.

    Args:
        target_rad: Mapped follower gripper target in radians.
        follower_rad: Measured follower gripper position in radians.
        leader_to_follower_direction: ``+1`` or ``-1`` mapping calibrated
            leader angle motion into follower gripper angle motion.
        follower_close_direction: ``-1`` when closing decreases the follower
            gripper coordinate (e.g. ``5.4 -> 0.0``), or ``+1`` when closing
            increases it.
        deadband_rad: Contact penetration deadband before resisting squeeze.
        stiffness_raw_per_rad: Linear wall stiffness in raw current per radian.
        max_effort_raw: Maximum magnitude of returned effort in raw current.

    Returns:
        Signed calibrated leader effort pushing toward the opening direction,
        or ``0.0`` when the gripper is not squeezing past ``deadband_rad``.
    """
    penetration = (target_rad - follower_rad) * follower_close_direction
    excess = penetration - deadband_rad
    if excess <= 0.0:
        return 0.0
    magnitude = min(max_effort_raw, stiffness_raw_per_rad * excess)
    open_leader_sign = -follower_close_direction * leader_to_follower_direction
    return float(open_leader_sign * magnitude)


class FeetechJointMapper:
    """Map leader joints (and an optional trailing gripper) to follower bounds.

    Inputs and outputs use radians in configured joint order. Absolute mode
    applies direction, non-negative scale, and offset; relative mode captures
    both references at engagement. Mapped targets clamp per joint to configured
    limits while checking raw leader-target steps before clamping. Arm joints
    use state-specific velocity and acceleration bounds, while an optional
    trailing gripper axis (`has_gripper` enabled) uses independent step,
    velocity, and acceleration bounds across both active states.
    """

    def __init__(
        self,
        directions: Sequence[float],
        scales: Sequence[float],
        offsets_rad: Sequence[float],
        max_step_rad: float,
        *,
        lower_limits_rad: Sequence[float],
        upper_limits_rad: Sequence[float],
        has_gripper: bool = False,
        gripper_max_step_rad: float = 1.0,
        gripper_max_velocity_rad_s: float = 3.0,
        gripper_max_acceleration_rad_s2: float = 15.0,
        mapping_mode: str = "absolute",
        teleop_frequency_hz: float = 200.0,
        alignment_max_velocity_rad_s: float = 0.3,
        alignment_max_acceleration_rad_s2: float = 1.2,
        tracking_max_velocity_rad_s: float = 3.0,
        tracking_max_acceleration_rad_s2: float = 3.0,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self.joint_count = len(directions)
        self.has_gripper = bool(has_gripper)
        min_joints = 2 if self.has_gripper else 1
        if self.joint_count < min_joints:
            raise ValueError(
                f"mapping requires at least {min_joints} configured joint(s)"
            )
        self.arm_joint_count = (
            self.joint_count - 1 if self.has_gripper else self.joint_count
        )
        self.lower_limits_rad = self._vector(
            "lower_limits_rad", lower_limits_rad
        )
        self.upper_limits_rad = self._vector(
            "upper_limits_rad", upper_limits_rad
        )
        if any(
            lo >= hi
            for lo, hi in zip(
                self.lower_limits_rad, self.upper_limits_rad, strict=True
            )
        ):
            raise ValueError("lower limits must be below upper limits")
        self.directions = self._vector("directions", directions)
        self.scales = self._vector("scales", scales)
        self.offsets_rad = self._vector("offsets_rad", offsets_rad)
        self.mapping_mode = str(mapping_mode).strip().lower()
        if self.mapping_mode not in {"absolute", "relative"}:
            raise ValueError("mapping_mode must be 'absolute' or 'relative'")
        if any(value not in {-1.0, 1.0} for value in self.directions):
            raise ValueError("directions values must be -1 or 1")
        if any(value < 0.0 for value in self.scales):
            raise ValueError("scales values must be non-negative")
        if not math.isfinite(max_step_rad) or max_step_rad <= 0.0:
            raise ValueError("max_step_rad must be positive and finite")
        positive_parameters = {
            "gripper_max_step_rad": gripper_max_step_rad,
            "gripper_max_velocity_rad_s": gripper_max_velocity_rad_s,
            "gripper_max_acceleration_rad_s2": gripper_max_acceleration_rad_s2,
            "teleop_frequency_hz": teleop_frequency_hz,
            "alignment_max_velocity_rad_s": alignment_max_velocity_rad_s,
            "alignment_max_acceleration_rad_s2": (
                alignment_max_acceleration_rad_s2
            ),
            "tracking_max_velocity_rad_s": tracking_max_velocity_rad_s,
            "tracking_max_acceleration_rad_s2": (
                tracking_max_acceleration_rad_s2
            ),
        }
        for name, value in positive_parameters.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive and finite")
        self.max_step_rad = float(max_step_rad)
        self.gripper_max_step_rad = float(gripper_max_step_rad)
        self.gripper_max_velocity_rad_s = float(gripper_max_velocity_rad_s)
        self.gripper_max_acceleration_rad_s2 = float(
            gripper_max_acceleration_rad_s2
        )
        self.teleop_frequency_hz = float(teleop_frequency_hz)
        self.alignment_max_velocity_rad_s = float(alignment_max_velocity_rad_s)
        self.alignment_max_acceleration_rad_s2 = float(
            alignment_max_acceleration_rad_s2
        )
        self.tracking_max_velocity_rad_s = float(tracking_max_velocity_rad_s)
        self.tracking_max_acceleration_rad_s2 = float(
            tracking_max_acceleration_rad_s2
        )
        self._monotonic = monotonic
        self._state = TakeoverState.INACTIVE
        self._last_command: list[float] | None = None
        self._last_raw_target: list[float] | None = None
        self._command_velocity: list[float] | None = None
        self._last_update_time_s: float | None = None
        self._leader_reference: list[float] | None = None
        self._follower_reference: list[float] | None = None

    @property
    def active(self) -> bool:
        return self._state != TakeoverState.INACTIVE

    @property
    def state(self) -> TakeoverState:
        return self._state

    @property
    def last_command(self) -> list[float] | None:
        if self._last_command is None:
            return None
        return list(self._last_command)

    def _raw_target(self, leader_positions: Sequence[float]) -> list[float]:
        leader = self._joints(leader_positions)
        if self.mapping_mode == "relative":
            if (
                self._leader_reference is None
                or self._follower_reference is None
            ):
                raise RuntimeError("relative mapping session is not active")
            return [
                self._follower_reference[i]
                + self.directions[i]
                * self.scales[i]
                * (leader[i] - self._leader_reference[i])
                for i in range(self.joint_count)
            ]
        return [
            self.directions[i] * self.scales[i] * leader[i]
            + self.offsets_rad[i]
            for i in range(self.joint_count)
        ]

    def clamp_positions(self, positions: Sequence[float]) -> list[float]:
        values = self._joints(positions)
        return [
            min(
                max(values[i], self.lower_limits_rad[i]),
                self.upper_limits_rad[i],
            )
            for i in range(self.joint_count)
        ]

    def mapped_target(self, leader_positions: Sequence[float]) -> list[float]:
        target = self.clamp_positions(self._raw_target(leader_positions))
        self._validate_limits(target)
        return target

    def maximum_error(
        self,
        leader_positions: Sequence[float],
        follower_positions: Sequence[float],
    ) -> float:
        if self.mapping_mode == "relative" and not self.active:
            self._joints(leader_positions)
            follower = self.clamp_positions(follower_positions)
            self._validate_limits(follower)
            return 0.0
        target = self.mapped_target(leader_positions)
        follower = self.clamp_positions(follower_positions)
        self._validate_limits(follower)
        return max(
            abs(target[i] - follower[i]) for i in range(self.arm_joint_count)
        )

    def validate_target_step(self, leader_positions: Sequence[float]) -> None:
        raw_target = self._raw_target(leader_positions)
        self._validate_target_step(raw_target)

    def start(
        self,
        leader_positions: Sequence[float],
        follower_positions: Sequence[float],
        state: TakeoverState,
    ) -> list[float]:
        if state not in {
            TakeoverState.ALIGNING,
            TakeoverState.TELEOPERATING,
        }:
            raise ValueError("state must be ALIGNING or TELEOPERATING")
        leader = self._joints(leader_positions)
        follower = self.clamp_positions(follower_positions)
        if self.mapping_mode == "relative":
            self._leader_reference = list(leader)
            self._follower_reference = list(follower)
            raw_target = list(follower)
            target = list(follower)
        else:
            raw_target = self._raw_target(leader)
            target = self.clamp_positions(raw_target)
        initial = list(follower)
        self._validate_limits(target)
        self._validate_limits(initial)
        now_s = self._now()
        self._last_command = initial
        self._last_raw_target = raw_target
        self._command_velocity = [0.0] * self.joint_count
        self._last_update_time_s = now_s
        self._state = state
        return list(initial)

    def stop(self) -> None:
        self._state = TakeoverState.INACTIVE
        self._last_command = None
        self._last_raw_target = None
        self._command_velocity = None
        self._last_update_time_s = None
        self._leader_reference = None
        self._follower_reference = None

    def set_state(self, state: TakeoverState) -> None:
        if state not in {
            TakeoverState.ALIGNING,
            TakeoverState.TELEOPERATING,
        }:
            raise ValueError("state must be ALIGNING or TELEOPERATING")
        if (
            not self.active
            or self._last_command is None
            or self._command_velocity is None
        ):
            raise RuntimeError("mapping session is not active")
        maximum_velocity = (
            self.alignment_max_velocity_rad_s
            if state == TakeoverState.ALIGNING
            else self.tracking_max_velocity_rad_s
        )
        for index, value in enumerate(self._command_velocity):
            limit = (
                self.gripper_max_velocity_rad_s
                if self.has_gripper and index == self.arm_joint_count
                else maximum_velocity
            )
            self._command_velocity[index] = min(max(value, -limit), limit)
        self._last_update_time_s = self._now()
        self._state = state

    def map(self, leader_positions: Sequence[float]) -> list[float]:
        if not self.active:
            raise RuntimeError("mapping session is not active")
        raw_target = self._raw_target(leader_positions)
        self._validate_target_step(raw_target)
        target = self.clamp_positions(raw_target)
        self._last_raw_target = raw_target
        return self._advance_command(target)

    def _validate_target_step(self, raw_target: list[float]) -> None:
        if self._last_raw_target is None:
            return
        for index in range(self.joint_count):
            is_gripper = self.has_gripper and index == self.arm_joint_count
            limit = (
                self.gripper_max_step_rad if is_gripper else self.max_step_rad
            )
            if abs(raw_target[index] - self._last_raw_target[index]) > limit:
                name = "gripper_max_step_rad" if is_gripper else "max_step_rad"
                raise ValueError(f"mapped command exceeds {name}")

    def _advance_command(self, target: list[float]) -> list[float]:
        if (
            self._last_command is None
            or self._command_velocity is None
            or self._last_update_time_s is None
        ):
            raise RuntimeError("mapping session is not active")
        now_s = self._now()
        if self._state == TakeoverState.TELEOPERATING:
            maximum_velocity = self.tracking_max_velocity_rad_s
            maximum_acceleration = self.tracking_max_acceleration_rad_s2
        elif self._state == TakeoverState.ALIGNING:
            maximum_velocity = self.alignment_max_velocity_rad_s
            maximum_acceleration = self.alignment_max_acceleration_rad_s2
        else:
            raise RuntimeError("mapping session is not active")
        elapsed_update_s = now_s - self._last_update_time_s
        if not math.isfinite(elapsed_update_s) or elapsed_update_s <= 0.0:
            return list(self._last_command)
        maximum_dt_s = 2.0 / self.teleop_frequency_hz
        dt_s = min(elapsed_update_s, maximum_dt_s)
        arm_n = self.arm_joint_count
        command, velocity = self._advance_limited(
            self._last_command[:arm_n],
            self._command_velocity[:arm_n],
            target[:arm_n],
            maximum_velocity,
            maximum_acceleration,
            dt_s,
        )
        if self.has_gripper:
            gripper_command, gripper_velocity = self._advance_limited(
                self._last_command[arm_n:],
                self._command_velocity[arm_n:],
                target[arm_n:],
                self.gripper_max_velocity_rad_s,
                self.gripper_max_acceleration_rad_s2,
                dt_s,
            )
            command.extend(gripper_command)
            velocity.extend(gripper_velocity)
        self._validate_limits(command)
        self._last_command = command
        self._command_velocity = velocity
        self._last_update_time_s = now_s
        return list(command)

    @staticmethod
    def _advance_limited(
        command: list[float],
        velocity: list[float],
        target: list[float],
        maximum_velocity: float,
        maximum_acceleration: float,
        dt_s: float,
    ) -> tuple[list[float], list[float]]:
        next_command: list[float] = []
        next_velocity: list[float] = []
        maximum_velocity_change = maximum_acceleration * dt_s
        for index in range(len(command)):
            error = target[index] - command[index]
            if abs(error) <= 1e-12:
                desired_velocity = 0.0
            else:
                direction = math.copysign(1.0, error)
                acceleration_step = maximum_acceleration * dt_s
                braking_velocity = (
                    2.0
                    * maximum_acceleration
                    * abs(error)
                    / (
                        math.sqrt(
                            2.0 * maximum_acceleration * abs(error)
                            + acceleration_step**2
                        )
                        + acceleration_step
                    )
                )
                desired_velocity = direction * min(
                    maximum_velocity,
                    braking_velocity,
                    abs(error) / dt_s,
                )
            lower_velocity = velocity[index] - maximum_velocity_change
            upper_velocity = velocity[index] + maximum_velocity_change
            limited_velocity = min(
                max(desired_velocity, lower_velocity), upper_velocity
            )
            position = command[index] + limited_velocity * dt_s
            next_command.append(position)
            next_velocity.append(limited_velocity)
        return next_command, next_velocity

    def _now(self) -> float:
        now_s = float(self._monotonic())
        if not math.isfinite(now_s):
            raise ValueError("monotonic time must be finite")
        return now_s

    def _vector(self, name: str, values: Sequence[float]) -> list[float]:
        if len(values) != self.joint_count:
            raise ValueError(f"{name} must contain {self.joint_count} values")
        converted = [float(value) for value in values]
        if any(not math.isfinite(value) for value in converted):
            raise ValueError(f"{name} values must be finite")
        return converted

    def _joints(self, values: Sequence[float]) -> list[float]:
        return self._vector("joint positions", values)

    def _validate_limits(self, values: Sequence[float]) -> None:
        for index, value in enumerate(values):
            if not (
                self.lower_limits_rad[index]
                <= value
                <= self.upper_limits_rad[index]
            ):
                raise ValueError(
                    f"joint {index + 1} exceeds configured limits"
                )


class CommandTrackingWatchdog:
    """Detect sustained arm command-to-feedback divergence."""

    def __init__(
        self,
        maximum_error_rad: float,
        timeout_s: float,
        *,
        arm_joint_count: int | None = None,
    ) -> None:
        if not math.isfinite(maximum_error_rad) or maximum_error_rad <= 0.0:
            raise ValueError("maximum_error_rad must be positive and finite")
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError("timeout_s must be positive and finite")
        if arm_joint_count is not None and arm_joint_count < 1:
            raise ValueError("arm_joint_count must be positive")
        self.maximum_error_rad = float(maximum_error_rad)
        self.timeout_s = float(timeout_s)
        self.arm_joint_count = arm_joint_count
        self._exceeded_since_s: float | None = None

    def reset(self) -> None:
        self._exceeded_since_s = None

    def update(
        self,
        command_positions: Sequence[float],
        feedback_positions: Sequence[float],
        now_s: float,
    ) -> tuple[bool, float]:
        if not math.isfinite(now_s):
            raise ValueError("monotonic time must be finite")
        count = (
            len(command_positions)
            if self.arm_joint_count is None
            else self.arm_joint_count
        )
        if (
            count < 1
            or len(command_positions) < count
            or len(feedback_positions) < count
        ):
            raise ValueError(
                "command and feedback positions must cover arm_joint_count"
            )
        cmd = [float(v) for v in command_positions[:count]]
        fb = [float(v) for v in feedback_positions[:count]]
        if any(not math.isfinite(v) for v in cmd) or any(
            not math.isfinite(v) for v in fb
        ):
            raise ValueError("command and feedback positions must be finite")
        maximum_error = max(abs(cmd[i] - fb[i]) for i in range(count))
        if maximum_error <= self.maximum_error_rad:
            self.reset()
            return False, maximum_error
        if self._exceeded_since_s is None:
            self._exceeded_since_s = now_s
            return False, maximum_error
        return now_s - self._exceeded_since_s >= self.timeout_s, maximum_error

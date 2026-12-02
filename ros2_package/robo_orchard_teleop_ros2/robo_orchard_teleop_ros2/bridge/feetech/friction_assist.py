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

"""Decision logic for Feetech leader-arm friction compensation.

Nothing here touches the serial bus; the caller applies the returned command.
Per-device currents must be supplied by deployment configuration.
"""

from __future__ import annotations
import math
from dataclasses import dataclass
from typing import Mapping, Sequence

from robo_orchard_teleop_ros2.bridge.feetech.reader import (
    ServoHealth,
    shortest_angular_delta,
)

MAX_COMMAND_RAW = 650
MAX_MEASURABLE_RAW = 500

DEADBAND_DEG_S = 2.0
RISE_WIDTH_DEG_S = 4.0
FADE_START_DEG_S = 120.0
FADE_END_DEG_S = 160.0
SLEW_RAW_S = 1500.0
RELEASE_SLEW_RAW_S = 1200.0


def friction_assist_current(
    velocity_deg_s: float,
    positive_motion_current_raw: int,
    negative_motion_current_raw: int,
    deadband_deg_s: float,
    fade_start_deg_s: float,
    fade_end_deg_s: float,
    rise_width_deg_s: float | None = None,
) -> int:
    """Return velocity-triggered current, fading to zero at high speed."""
    speed = abs(float(velocity_deg_s))
    if speed <= deadband_deg_s or speed >= fade_end_deg_s:
        return 0
    base = (
        positive_motion_current_raw
        if velocity_deg_s > 0.0
        else negative_motion_current_raw
    )
    # Keep the noise deadband independent from the engagement slope.  Using
    # the deadband as the tanh width made a small first encoder movement jump
    # almost immediately to full assistance.
    rise_width = (
        deadband_deg_s if rise_width_deg_s is None else rise_width_deg_s
    )
    rise_scale = math.tanh((speed - deadband_deg_s) / max(rise_width, 1e-6))
    if speed <= fade_start_deg_s:
        scale = rise_scale
    else:
        scale = min(
            rise_scale,
            (fade_end_deg_s - speed) / (fade_end_deg_s - fade_start_deg_s),
        )
    return int(round(base * max(0.0, min(1.0, scale))))


def slew(current: int, target: int, max_change: int) -> int:
    if target > current:
        return min(target, current + max_change)
    return max(target, current - max_change)


def slew_assist(
    current: int,
    target: int,
    attack_max_change: int,
    release_max_change: int,
) -> int:
    """Ramp assistance in gently and remove it quickly."""
    if current * target < 0:
        return 0
    max_change = (
        release_max_change if abs(target) < abs(current) else attack_max_change
    )
    return slew(current, target, max_change)


@dataclass(frozen=True)
class AssistHealthLimits:
    """Envelope a single health sample must stay inside."""

    min_voltage: float = 9.0
    max_voltage: float = 13.0
    max_temperature: int = 50
    max_actual_current_raw: int = 350

    def __post_init__(self) -> None:
        if not 0.0 < self.min_voltage < self.max_voltage:
            raise ValueError("assist voltage limits are invalid")
        if not 20 <= self.max_temperature <= 70:
            raise ValueError("assist max_temperature must be in 20..70")
        if not 0 < self.max_actual_current_raw <= MAX_MEASURABLE_RAW:
            raise ValueError(
                "assist max_actual_current_raw must be in "
                f"1..{MAX_MEASURABLE_RAW}"
            )


def validate_health(limits: AssistHealthLimits, health: ServoHealth) -> None:
    """Raise when one health sample falls outside the safe envelope."""
    if not limits.min_voltage <= health.voltage_v <= limits.max_voltage:
        raise RuntimeError(
            f"voltage {health.voltage_v:.1f}V is outside safe range"
        )
    if health.temperature_c > limits.max_temperature:
        raise RuntimeError(
            f"temperature {health.temperature_c}C exceeds limit"
        )
    if health.status != 0:
        raise RuntimeError(f"servo status is 0x{health.status:02X}")
    if abs(health.current_raw) > limits.max_actual_current_raw:
        raise RuntimeError(
            f"actual current {health.current_raw} raw exceeds limit"
        )


@dataclass(frozen=True)
class AssistDecision:
    """One control tick's outcome."""

    commands: dict[int, int]
    energize: bool
    fault: str | None = None


class FrictionAssistController:
    """Turn joint motion and an activation signal into current commands.

    Positions must be the servos' own angles, as read straight off the bus.
    Feeding calibrated joint angles instead inverts the assist sign on any
    joint whose direction is -1, which makes that joint drive itself.

    ``assist_config`` supplies signed currents for positive and negative raw
    angle motion, respectively, for every selected servo ID. Deployment must
    qualify each pair and dither amplitude; providing values is not validation.
    """

    def __init__(
        self,
        servo_ids: Sequence[int],
        *,
        assist_hz: float,
        dither_raw: Sequence[int],
        max_speed_deg_s: float,
        velocity_enabled: bool = True,
        max_external_current_raw: int = 0,
        assist_config: Mapping[int, tuple[int, int]],
    ) -> None:
        config = assist_config
        ids = tuple(int(value) for value in servo_ids)
        if not ids or len(ids) != len(set(ids)):
            raise ValueError("assist servo IDs must be non-empty and unique")
        missing = [servo_id for servo_id in ids if servo_id not in config]
        if missing:
            raise ValueError(
                f"servo IDs {missing} have no configured assist current"
            )
        if not math.isfinite(assist_hz) or assist_hz <= 0.0:
            raise ValueError("assist_hz must be positive and finite")
        # Per joint: dither buys stiction relief where the operator feels it
        # and costs follower vibration where the joint carries the arm, so one
        # global amplitude cannot serve both.
        dither = [int(value) for value in dither_raw]
        if len(dither) != len(ids):
            raise ValueError(
                "dither_raw must hold one amplitude per assist servo ID"
            )
        if any(not 0 <= value <= MAX_COMMAND_RAW for value in dither):
            raise ValueError(f"dither_raw must be in 0..{MAX_COMMAND_RAW}")
        if not math.isfinite(max_speed_deg_s) or max_speed_deg_s <= 0.0:
            raise ValueError("max_speed_deg_s must be positive and finite")
        external_limit = int(max_external_current_raw)
        if not 0 <= external_limit <= MAX_COMMAND_RAW:
            raise ValueError(
                f"max_external_current_raw must be in 0..{MAX_COMMAND_RAW}"
            )
        for index, servo_id in enumerate(ids):
            if len(config[servo_id]) != 2:
                raise ValueError("assist_config must contain current pairs")
            peak = max(abs(int(value)) for value in config[servo_id])
            if peak + dither[index] > MAX_COMMAND_RAW:
                raise ValueError(
                    f"ID {servo_id} assist plus dither exceeds "
                    f"{MAX_COMMAND_RAW} raw"
                )

        self.servo_ids = ids
        self._config = {
            servo_id: tuple(int(value) for value in config[servo_id])
            for servo_id in ids
        }
        self._dither_raw = dither
        self._max_speed_deg_s = float(max_speed_deg_s)
        # Dither-only is a real operating mode, not just a diagnostic: the
        # velocity term cannot tell the operator's pull from gravity, so on a
        # gravity-loaded joint it sustains the very creep dither starts.
        self._velocity_enabled = bool(velocity_enabled)
        self._max_external_current_raw = external_limit
        self._attack_max_change = max(1, round(SLEW_RAW_S / assist_hz))
        self._release_max_change = max(
            1, round(RELEASE_SLEW_RAW_S / assist_hz)
        )
        self.reset()

    def reset(self) -> None:
        """Forget motion history. Call whenever the bus is reopened."""
        self._previous_positions: dict[int, float] = {}
        self._previous_time_s: float | None = None
        self._velocities = {servo_id: 0.0 for servo_id in self.servo_ids}
        self._assist_state = {servo_id: 0 for servo_id in self.servo_ids}
        self._external_state = {servo_id: 0 for servo_id in self.servo_ids}
        self._speed_strikes = {servo_id: 0 for servo_id in self.servo_ids}
        self._dither_phase = False
        self._energized = False

    def update(
        self,
        positions_rad: Mapping[int, float],
        now_s: float,
        active: bool,
        external_currents_raw: Mapping[int, int] | None = None,
    ) -> AssistDecision:
        """Advance one control tick and return the command to apply."""
        zeros = {servo_id: 0 for servo_id in self.servo_ids}
        if any(servo_id not in positions_rad for servo_id in self.servo_ids):
            self._energized = False
            return AssistDecision(
                zeros, False, "assist joint missing from the snapshot"
            )
        if self._previous_time_s is None:
            self._previous_positions = {
                servo_id: positions_rad[servo_id]
                for servo_id in self.servo_ids
            }
            self._previous_time_s = now_s
            return AssistDecision(zeros, False)

        sample_period = max(now_s - self._previous_time_s, 1e-6)
        self._previous_time_s = now_s
        for servo_id in self.servo_ids:
            position = positions_rad[servo_id]
            raw_velocity = (
                math.degrees(
                    shortest_angular_delta(
                        position, self._previous_positions[servo_id]
                    )
                )
                / sample_period
            )
            self._velocities[servo_id] = (
                0.25 * raw_velocity + 0.75 * self._velocities[servo_id]
            )
            self._previous_positions[servo_id] = position

        fault = self._speed_fault()
        if fault is not None:
            self._assist_state = zeros
            self._external_state = dict(zeros)
            self._energized = False
            return AssistDecision(zeros, False, fault)

        assist = dict(zeros)
        if active and self._velocity_enabled:
            for servo_id in self.servo_ids:
                positive, negative = self._config[servo_id]
                target = friction_assist_current(
                    self._velocities[servo_id],
                    positive,
                    negative,
                    DEADBAND_DEG_S,
                    FADE_START_DEG_S,
                    FADE_END_DEG_S,
                    RISE_WIDTH_DEG_S,
                )
                assist[servo_id] = slew_assist(
                    self._assist_state[servo_id],
                    target,
                    self._attack_max_change,
                    self._release_max_change,
                )
        self._assist_state = assist

        external = dict(zeros)
        if active and self._max_external_current_raw > 0:
            requested = external_currents_raw or {}
            for servo_id in self.servo_ids:
                target_ext = max(
                    -self._max_external_current_raw,
                    min(
                        self._max_external_current_raw,
                        int(requested.get(servo_id, 0)),
                    ),
                )
                external[servo_id] = slew_assist(
                    self._external_state[servo_id],
                    target_ext,
                    self._attack_max_change,
                    self._release_max_change,
                )
        self._external_state = external

        dithering = active and any(self._dither_raw)
        if dithering:
            self._dither_phase = not self._dither_phase
        commands = {}
        for index, servo_id in enumerate(self.servo_ids):
            amplitude = self._dither_raw[index] if dithering else 0
            # Opposite phases on alternate joints: in phase, six dithering
            # joints add up at the handle and are felt as buzz. Each joint
            # still sees equal half-cycles.
            if index % 2:
                amplitude = -amplitude
            joint_dither = amplitude if self._dither_phase else -amplitude
            headroom = MAX_COMMAND_RAW - abs(joint_dither)
            combined = max(
                -headroom,
                min(headroom, assist[servo_id] + external[servo_id]),
            )
            commands[servo_id] = combined + joint_dither

        # Dither runs while the joint is stationary, which is when stiction
        # builds, so activation alone keeps current control active. Everything
        # else leaves it as soon as the command reaches zero: constant-current
        # mode has no position loop, so idling there integrates without bound.
        self._energized = any(commands.values()) or dithering
        return AssistDecision(commands, self._energized)

    def _speed_fault(self) -> str | None:
        # Only a powered joint can run away, and a capture session swings the
        # arm hard by hand, so over-speed while unpowered is not a fault.
        if not self._energized:
            self._speed_strikes = {servo_id: 0 for servo_id in self.servo_ids}
            return None
        for servo_id in self.servo_ids:
            if abs(self._velocities[servo_id]) < self._max_speed_deg_s:
                self._speed_strikes[servo_id] = 0
                continue
            # A corrupt position frame yields one impossible velocity sample.
            # A real runaway persists, so require two in a row.
            self._speed_strikes[servo_id] += 1
            if self._speed_strikes[servo_id] >= 2:
                return (
                    f"ID{servo_id} speed threshold reached "
                    f"({self._velocities[servo_id]:+.1f}deg/s)"
                )
        return None

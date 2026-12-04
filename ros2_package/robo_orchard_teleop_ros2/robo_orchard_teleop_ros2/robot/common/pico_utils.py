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

"""Shared utilities and state types for Pico VR robot teleoperation nodes."""

from __future__ import annotations
import math
from collections.abc import Sequence
from enum import Enum, unique
from typing import Any

__all__ = [
    "ArmEngageState",
    "node_clock_now_s",
    "ordered_joint_positions",
    "sanitize_stick_axis",
    "valid_pose",
]


@unique
class ArmEngageState(Enum):
    """Per-side match-before-engage handoff state machine states."""

    DEACTIVE = "DEACTIVE"
    WAITING_FOR_MATCH = "WAITING_FOR_MATCH"
    ACTIVE = "ACTIVE"
    ARM_RESETTING = "ARM_RESETTING"


def node_clock_now_s(node: Any) -> float:
    """Return the ROS node clock time in seconds."""
    return float(node.get_clock().now().nanoseconds) * 1e-9


def sanitize_stick_axis(value: float, deadzone: float) -> float:
    """Clamp stick axis to [-1, 1], applying deadzone and NaN rejection."""
    if not math.isfinite(value):
        return 0.0
    clamped = max(-1.0, min(1.0, float(value)))
    if abs(clamped) < deadzone:
        return 0.0
    return clamped


def valid_pose(pose: Any) -> bool:
    """Return True iff pose position and quaternion are finite and non-zero."""
    if pose is None:
        return False
    pos = getattr(pose, "position", None)
    ori = getattr(pose, "orientation", None)
    if pos is None or ori is None:
        return False
    quaternion = (ori.x, ori.y, ori.z, ori.w)
    scalars = (pos.x, pos.y, pos.z, *quaternion)
    return all(math.isfinite(val) for val in scalars) and any(
        val != 0.0 for val in quaternion
    )


def ordered_joint_positions(
    message: Any, joint_names: Sequence[str]
) -> list[float] | None:
    """Extract finite joint positions in ``joint_names`` order, or None."""
    if len(message.name) != len(message.position):
        return None
    by_name = dict(zip(message.name, message.position, strict=False))
    if not all(name in by_name for name in joint_names):
        return None
    values = [float(by_name[name]) for name in joint_names]
    if not all(math.isfinite(val) for val in values):
        return None
    return values

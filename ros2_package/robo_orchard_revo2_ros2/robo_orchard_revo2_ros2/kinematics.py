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
from collections.abc import Sequence
from typing import Literal

HandSide = Literal["left", "right"]

REVO2_DOF = 6
NORMALIZED_MAX = 1000

REVO2_JOINT_SUFFIXES: tuple[str, ...] = (
    "thumb_proximal_joint",
    "thumb_metacarpal_joint",
    "index_proximal_joint",
    "middle_proximal_joint",
    "ring_proximal_joint",
    "pinky_proximal_joint",
)

REVO2_JOINT_LIMITS_RAD: tuple[float, ...] = (
    1.04720,
    1.55334,
    1.41,
    1.41,
    1.41,
    1.41,
)

REVO2_MAX_VELOCITIES_RAD_S: tuple[float, ...] = (
    2.5303,
    2.6175,
    2.2685,
    2.2685,
    2.2685,
    2.2685,
)


def default_joint_names(side: str) -> list[str]:
    """Return the 6 active URDF joint names in BrainCo SDK index order.

    Args:
        side: Hand side, ``"left"`` or ``"right"``.

    Returns:
        Active joint names ordered as ``[Thumb, ThumbAux, Index, Middle,
        Ring, Pinky]``.
    """
    if side not in ("left", "right"):
        raise ValueError("hand_side must be 'left' or 'right'")
    return [f"{side}_{suffix}" for suffix in REVO2_JOINT_SUFFIXES]


def validate_joint_names(names: Sequence[str]) -> list[str]:
    """Validate a 6-DOF unique non-empty joint name list."""
    if len(names) != REVO2_DOF:
        raise ValueError(f"Expected {REVO2_DOF} joint names, got {len(names)}")
    validated: list[str] = []
    for name in names:
        if not isinstance(name, str) or not name.strip():
            raise ValueError("Joint names must be non-empty strings")
        validated.append(name)
    if len(set(validated)) != REVO2_DOF:
        raise ValueError("Joint names must be unique")
    return validated


def normalized_to_radians(
    positions_norm: Sequence[int | float],
) -> list[float]:
    """Convert 6 SDK normalized positions ``[0, 1000]`` to URDF radians."""
    if len(positions_norm) != REVO2_DOF:
        raise ValueError(
            f"Expected {REVO2_DOF} normalized positions, "
            f"got {len(positions_norm)}"
        )
    result: list[float] = []
    for value, upper in zip(
        positions_norm, REVO2_JOINT_LIMITS_RAD, strict=True
    ):
        numeric = float(value)
        if not math.isfinite(numeric):
            raise ValueError("Normalized position must be finite")
        result.append((numeric / float(NORMALIZED_MAX)) * upper)
    return result


def radians_to_normalized(positions_rad: Sequence[float]) -> list[int]:
    """Clamp 6 URDF radian targets to ``[0, upper]`` and scale to 0..1000."""
    if len(positions_rad) != REVO2_DOF:
        raise ValueError(
            f"Expected {REVO2_DOF} radian positions, got {len(positions_rad)}"
        )
    result: list[int] = []
    for value, upper in zip(
        positions_rad, REVO2_JOINT_LIMITS_RAD, strict=True
    ):
        numeric = float(value)
        if not math.isfinite(numeric):
            raise ValueError("Joint target in radians must be finite")
        clamped = min(max(numeric, 0.0), upper)
        result.append(round((clamped / upper) * NORMALIZED_MAX))
    return result


def velocities_from_normalized(
    speeds_norm: Sequence[int | float],
) -> list[float]:
    """Convert 6 SDK normalized speeds ``[-1000, 1000]`` to ``rad/s``."""
    if len(speeds_norm) != REVO2_DOF:
        raise ValueError(
            f"Expected {REVO2_DOF} normalized speeds, got {len(speeds_norm)}"
        )
    result: list[float] = []
    for value, max_vel in zip(
        speeds_norm, REVO2_MAX_VELOCITIES_RAD_S, strict=True
    ):
        numeric = float(value)
        if not math.isfinite(numeric):
            raise ValueError("Normalized speed must be finite")
        result.append((numeric / float(NORMALIZED_MAX)) * max_vel)
    return result


def efforts_from_normalized(
    currents_norm: Sequence[int | float],
) -> list[float]:
    """Convert 6 SDK normalized motor currents ``[-1000, 1000]`` to floats."""
    if len(currents_norm) != REVO2_DOF:
        raise ValueError(
            f"Expected {REVO2_DOF} normalized currents, "
            f"got {len(currents_norm)}"
        )
    result: list[float] = []
    for value in currents_norm:
        numeric = float(value)
        if not math.isfinite(numeric):
            raise ValueError("Normalized current must be finite")
        result.append(numeric)
    return result


def order_command_positions(
    names: Sequence[str],
    positions: Sequence[float],
    expected_joint_names: Sequence[str],
) -> list[float]:
    """Match incoming JointState command fields to the configured 6 joints.

    Args:
        names: Incoming ``JointState.name`` sequence. When empty, ``positions``
            must contain exactly 6 values already in SDK joint order.
        positions: Incoming ``JointState.position`` values in radians.
        expected_joint_names: Configured 6 active joint names in SDK order.

    Returns:
        Six finite target positions in ``expected_joint_names`` order.

    Raises:
        ValueError: If names/positions are mismatched, duplicate, missing
            required joints, or contain non-finite numbers.
    """
    if len(expected_joint_names) != REVO2_DOF:
        raise ValueError(f"expected_joint_names must have length {REVO2_DOF}")

    if not names:
        if len(positions) != REVO2_DOF:
            raise ValueError(
                f"Unnamed command must have {REVO2_DOF} positions, "
                f"got {len(positions)}"
            )
        ordered = [float(val) for val in positions]
    else:
        if len(names) != len(positions):
            raise ValueError("JointState name and position lengths must match")
        if len(set(names)) != len(names):
            raise ValueError("JointState command contains duplicate names")
        expected_set = set(expected_joint_names)
        unknown = [name for name in names if name not in expected_set]
        if unknown:
            raise ValueError(f"Unknown joint names in command: {unknown}")
        by_name = dict(zip(names, positions, strict=True))
        missing = [
            name for name in expected_joint_names if name not in by_name
        ]
        if missing:
            raise ValueError(f"Missing joints in command: {missing}")
        ordered = [float(by_name[name]) for name in expected_joint_names]

    if not all(math.isfinite(val) for val in ordered):
        raise ValueError("Command positions must be finite")
    return ordered

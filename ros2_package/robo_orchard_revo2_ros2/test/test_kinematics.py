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

import math

import pytest

from robo_orchard_revo2_ros2.kinematics import (
    REVO2_JOINT_LIMITS_RAD,
    REVO2_MAX_VELOCITIES_RAD_S,
    default_joint_names,
    efforts_from_normalized,
    normalized_to_radians,
    order_command_positions,
    radians_to_normalized,
    validate_joint_names,
    velocities_from_normalized,
)


def test_default_joint_names_matches_urdf_sdk_order() -> None:
    left_names = default_joint_names("left")
    assert left_names == [
        "left_thumb_proximal_joint",
        "left_thumb_metacarpal_joint",
        "left_index_proximal_joint",
        "left_middle_proximal_joint",
        "left_ring_proximal_joint",
        "left_pinky_proximal_joint",
    ]
    right_names = default_joint_names("right")
    assert right_names[0] == "right_thumb_proximal_joint"
    assert right_names[1] == "right_thumb_metacarpal_joint"
    with pytest.raises(ValueError, match="hand_side"):
        default_joint_names("center")


def test_radians_and_normalized_round_trip_and_clamping() -> None:
    zeros = normalized_to_radians([0, 0, 0, 0, 0, 0])
    assert zeros == [0.0] * 6

    full = normalized_to_radians([1000] * 6)
    for got, expected in zip(full, REVO2_JOINT_LIMITS_RAD, strict=True):
        assert math.isclose(got, expected, rel_tol=1e-9)

    half_rad = [limit * 0.5 for limit in REVO2_JOINT_LIMITS_RAD]
    assert radians_to_normalized(half_rad) == [500] * 6

    clamped = radians_to_normalized([-0.5, 10.0, -1.0, 2.0, 0.0, 1.41])
    assert clamped == [0, 1000, 0, 1000, 0, 1000]

    with pytest.raises(ValueError, match="finite"):
        radians_to_normalized([math.nan, 0.0, 0.0, 0.0, 0.0, 0.0])


def test_velocity_and_effort_scaling() -> None:
    vels = velocities_from_normalized([1000, -500, 0, 250, -1000, 500])
    assert math.isclose(vels[0], REVO2_MAX_VELOCITIES_RAD_S[0])
    assert math.isclose(vels[1], -0.5 * REVO2_MAX_VELOCITIES_RAD_S[1])
    assert vels[2] == 0.0
    assert math.isclose(vels[4], -REVO2_MAX_VELOCITIES_RAD_S[4])

    efforts = efforts_from_normalized([10, -20, 0, 300, -400, 1000])
    assert efforts == [10.0, -20.0, 0.0, 300.0, -400.0, 1000.0]


def test_order_command_positions_reorders_and_rejects_invalid() -> None:
    expected = default_joint_names("right")
    shuffled_names = list(reversed(expected))
    shuffled_pos = [0.6, 0.5, 0.4, 0.3, 0.2, 0.1]
    ordered = order_command_positions(shuffled_names, shuffled_pos, expected)
    assert ordered == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]

    unnamed = order_command_positions(
        [], [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], expected
    )
    assert unnamed == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]

    with pytest.raises(ValueError, match="Missing"):
        order_command_positions(expected[:5], [0.0] * 5, expected)

    with pytest.raises(ValueError, match="Unknown"):
        order_command_positions(
            ["other_joint"] + expected[1:], [0.0] * 6, expected
        )

    with pytest.raises(ValueError, match="duplicate"):
        order_command_positions(
            [expected[0], expected[0]] + expected[2:], [0.0] * 6, expected
        )

    with pytest.raises(ValueError, match="finite"):
        order_command_positions(
            expected, [0.0, math.inf, 0.0, 0.0, 0.0, 0.0], expected
        )

    with pytest.raises(ValueError, match="unique"):
        validate_joint_names(["a", "a", "b", "c", "d", "e"])

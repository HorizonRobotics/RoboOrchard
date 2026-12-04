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
import importlib.util
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
INTENT_DIR = (
    PACKAGE_ROOT / "robo_orchard_teleop_ros2" / "bridge" / "pico" / "intent"
)
UTILS_PATH = (
    PACKAGE_ROOT
    / "robo_orchard_teleop_ros2"
    / "robot"
    / "common"
    / "pico_utils.py"
)


class _ClockNs:
    def __init__(self, now_ns: int = 10_000_000_000) -> None:
        self.now_ns = now_ns

    def __call__(self) -> int:
        return self.now_ns


def _load_intent_file(filename: str, module_name: str):
    pico_pkg = ModuleType("robo_orchard_pico_msg_ros2")
    pico_msg = ModuleType("robo_orchard_pico_msg_ros2.msg")
    pico_msg.VRState = SimpleNamespace
    pico_pkg.msg = pico_msg
    with patch.dict(
        sys.modules,
        {
            "robo_orchard_pico_msg_ros2": pico_pkg,
            "robo_orchard_pico_msg_ros2.msg": pico_msg,
        },
    ):
        spec = importlib.util.spec_from_file_location(
            module_name, INTENT_DIR / filename
        )
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod


def _load_pico_utils():
    spec = importlib.util.spec_from_file_location(
        "_pico_utils_under_test", UTILS_PATH
    )
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules["_pico_utils_under_test"] = mod
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.modules.pop("_pico_utils_under_test", None)
    return mod


def _vr_msg(
    stamp_sec: int = 0,
    *,
    left_gripper: float = 0.0,
    right_gripper: float = 0.0,
    x_button: bool = False,
    a_button: bool = False,
):
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=stamp_sec, nanosec=0)
        ),
        left_controller=SimpleNamespace(
            status=1,
            gripper=left_gripper,
            trigger=0.0,
            x_button=x_button,
        ),
        right_controller=SimpleNamespace(
            status=1,
            gripper=right_gripper,
            trigger=0.0,
            a_button=a_button,
        ),
    )


def test_long_press_intent_uses_local_monotonic_clock_despite_stamp_jumps():
    trigger_mod = _load_intent_file("trigger.py", "_real_trigger_intent")
    clock = _ClockNs(5_000_000_000)
    intent = trigger_mod.PicoActivationIntent(
        source_type="left",
        value_thresh=0.5,
        thresh=1.0,
        clock_ns=clock,
    )

    # Zero header.stamp and NTP jumps backwards in header.stamp must not break
    # 1.0s local hold timing.
    assert not intent.is_active(_vr_msg(100, left_gripper=1.0))
    clock.now_ns += 600_000_000
    assert not intent.is_active(_vr_msg(0, left_gripper=1.0))
    clock.now_ns += 400_000_000
    assert intent.is_active(_vr_msg(20, left_gripper=1.0))

    # Explicit reset clears hold accumulation until held for another full 1.0s.
    intent.reset()
    clock.now_ns += 100_000_000
    assert not intent.is_active(_vr_msg(0, left_gripper=1.0))
    clock.now_ns += 1_000_000_000
    assert intent.is_active(_vr_msg(0, left_gripper=1.0))


def test_reset_intent_fires_one_shot_on_local_monotonic_duration():
    reset_mod = _load_intent_file("reset.py", "_real_reset_intent")
    clock = _ClockNs(1_000_000_000)
    intent = reset_mod.ResetIntent(
        source_type="X",
        thresh=1.0,
        clock_ns=clock,
    )

    assert not intent.should_reset(_vr_msg(500, x_button=True))
    clock.now_ns += 999_999_999
    assert not intent.should_reset(_vr_msg(0, x_button=True))
    clock.now_ns += 1
    assert intent.should_reset(_vr_msg(0, x_button=True))

    # One-shot: holding longer does not re-fire until released and re-held.
    clock.now_ns += 2_000_000_000
    assert not intent.should_reset(_vr_msg(0, x_button=True))
    assert not intent.should_reset(_vr_msg(0, x_button=False))
    clock.now_ns += 100_000_000
    assert not intent.should_reset(_vr_msg(0, x_button=True))
    clock.now_ns += 1_000_000_000
    assert intent.should_reset(_vr_msg(0, x_button=True))
    # Tracking loss / explicit reset clears partial hold so a tap after a long
    # gap cannot immediately fire a one-shot reset.
    clock.now_ns += 100_000_000
    assert not intent.should_reset(_vr_msg(0, x_button=True))
    intent.reset()
    clock.now_ns += 5_000_000_000
    assert not intent.should_reset(_vr_msg(0, x_button=True))
    clock.now_ns += 1_000_000_000
    assert intent.should_reset(_vr_msg(0, x_button=True))


def test_pico_utils_validates_poses_axes_and_joint_ordering():
    utils = _load_pico_utils()
    pose_ok = SimpleNamespace(
        position=SimpleNamespace(x=0.1, y=-0.2, z=0.3),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    pose_zero_quat = SimpleNamespace(
        position=SimpleNamespace(x=0.1, y=0.0, z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
    )
    pose_nan = SimpleNamespace(
        position=SimpleNamespace(x=math.nan, y=0.0, z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    assert utils.valid_pose(pose_ok)
    assert not utils.valid_pose(pose_zero_quat)
    assert not utils.valid_pose(pose_nan)
    assert not utils.valid_pose(None)

    assert utils.sanitize_stick_axis(0.05, 0.08) == 0.0
    assert utils.sanitize_stick_axis(math.nan, 0.08) == 0.0
    assert utils.sanitize_stick_axis(1.5, 0.08) == 1.0

    msg = SimpleNamespace(name=["j2", "j1"], position=[2.0, 1.0])
    assert utils.ordered_joint_positions(msg, ["j1", "j2"]) == [1.0, 2.0]
    assert utils.ordered_joint_positions(msg, ["j1", "j3"]) is None
    bad_msg = SimpleNamespace(name=["j1"], position=[math.inf])
    assert utils.ordered_joint_positions(bad_msg, ["j1"]) is None

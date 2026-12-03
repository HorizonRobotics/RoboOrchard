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
from types import SimpleNamespace

import pytest
import test_pico_vr_node as ros_stubs

TELEOP_PKG_ROOT = Path(__file__).resolve().parents[1]
REVO2_PKG_ROOT = TELEOP_PKG_ROOT.parent / "robo_orchard_revo2_ros2"
for _root in (str(TELEOP_PKG_ROOT), str(REVO2_PKG_ROOT)):
    if _root not in sys.path:
        sys.path.insert(0, _root)

from robo_orchard_revo2_ros2.kinematics import (  # noqa: E402
    default_joint_names,
)

MODULE_PATH = (
    TELEOP_PKG_ROOT
    / "robo_orchard_teleop_ros2"
    / "robot"
    / "revo2"
    / "pico_vr.py"
)


def _load_revo2_module():
    trigger_path = (
        TELEOP_PKG_ROOT
        / "robo_orchard_teleop_ros2"
        / "bridge"
        / "pico"
        / "intent"
        / "trigger.py"
    )
    trig_spec = importlib.util.spec_from_file_location(
        "_revo2_real_trigger", trigger_path
    )
    assert trig_spec is not None and trig_spec.loader is not None
    trig_mod = importlib.util.module_from_spec(trig_spec)
    sys.modules["_revo2_real_trigger"] = trig_mod
    trig_spec.loader.exec_module(trig_mod)

    spec = importlib.util.spec_from_file_location(
        "revo2_pico_under_test", MODULE_PATH
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules["revo2_pico_under_test"] = module
    spec.loader.exec_module(module)
    module.PicoActivationIntent = trig_mod.PicoActivationIntent
    return module


class _FakeClock:
    def __init__(self, now_s: float = 10.0) -> None:
        self.now_s = now_s

    def __call__(self) -> float:
        return self.now_s


def _make_vr_msg(
    stamp_s: float,
    *,
    left_status: int = 1,
    right_status: int = 1,
    left_gripper: float = 0.0,
    right_gripper: float = 0.0,
    left_trigger: float = 0.0,
    right_trigger: float = 0.0,
):
    sec = int(stamp_s)
    nanosec = round((stamp_s - sec) * 1_000_000_000)
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=sec, nanosec=nanosec)
        ),
        left_controller=SimpleNamespace(
            status=left_status,
            gripper=left_gripper,
            trigger=left_trigger,
        ),
        right_controller=SimpleNamespace(
            status=right_status,
            gripper=right_gripper,
            trigger=right_trigger,
        ),
    )


def test_single_stage_linear_power_grasp_keeps_thumb_preabducted() -> None:
    module = _load_revo2_module()
    open_pose = module.interpolate_power_grasp(0.0)
    assert open_pose == list(module.DEFAULT_OPEN_POSE_RAD)
    assert open_pose[1] > 1.2

    mid_pose = module.interpolate_power_grasp(0.5)
    for got, open_v, close_v in zip(
        mid_pose,
        module.DEFAULT_OPEN_POSE_RAD,
        module.DEFAULT_CLOSE_POSE_RAD,
        strict=True,
    ):
        assert math.isclose(got, 0.5 * (open_v + close_v), abs_tol=1e-9)

    close_pose = module.interpolate_power_grasp(1.0)
    for got, exp in zip(
        close_pose, module.DEFAULT_CLOSE_POSE_RAD, strict=True
    ):
        assert math.isclose(got, exp, abs_tol=1e-9)

    with pytest.raises(ValueError, match="trigger"):
        module.interpolate_power_grasp(-0.1)
    with pytest.raises(ValueError, match="trigger"):
        module.interpolate_power_grasp(math.nan)


def test_pico_grip_activation_reset_suppression_and_fail_closed() -> None:
    module = _load_revo2_module()
    clock = _FakeClock(100.0)
    node = module.Revo2PicoVRTeleOpNode(
        monotonic_fn=clock,
        parameter_overrides=[
            ros_stubs._Parameter("hand_sides", ["right"]),
            ros_stubs._Parameter("stale_timeout_s", 0.3),
        ],
    )
    published = node.command_publishers["right"].messages
    control_mode = sys.modules["robo_orchard_teleop_msg_ros2.msg"].ControlMode

    # Grip held < 1.0s: not engaged yet.
    node._on_vr_state(
        _make_vr_msg(10.0, right_gripper=1.0, right_trigger=0.35)
    )
    node._on_timer()
    assert published == []

    # Grip held >= 1.0s: engaged and publishes linearly interpolated pose.
    clock.now_s = 101.05
    node._on_vr_state(
        _make_vr_msg(11.05, right_gripper=1.0, right_trigger=0.35)
    )
    node._on_timer()
    assert len(published) == 1
    assert published[-1].name == default_joint_names("right")
    expected_pose = module.interpolate_power_grasp(0.35)
    for got, exp in zip(published[-1].position, expected_pose, strict=True):
        assert math.isclose(got, exp, abs_tol=1e-6)

    # ControlMode.RESETTING immediately suppresses output & requires rearm.
    node._on_control_status(SimpleNamespace(data=control_mode.RESETTING))
    node._on_timer()
    assert len(published) == 1

    # Leaving RESETTING while still holding grip must NOT re-engage.
    node._on_control_status(SimpleNamespace(data=control_mode.TAKEOVER))
    clock.now_s = 101.10
    node._on_vr_state(
        _make_vr_msg(11.10, right_gripper=1.0, right_trigger=1.0)
    )
    node._on_timer()
    assert len(published) == 1

    # Releasing grip clears rearm; holding again for 1.0s re-engages.
    clock.now_s = 101.15
    node._on_vr_state(
        _make_vr_msg(11.15, right_gripper=0.0, right_trigger=1.0)
    )
    clock.now_s = 101.20
    node._on_vr_state(
        _make_vr_msg(11.20, right_gripper=1.0, right_trigger=1.0)
    )
    clock.now_s = 102.25
    node._on_vr_state(
        _make_vr_msg(12.25, right_gripper=1.0, right_trigger=1.0)
    )
    node._on_timer()
    assert len(published) == 2
    for got, exp in zip(
        published[-1].position, module.DEFAULT_CLOSE_POSE_RAD, strict=True
    ):
        assert math.isclose(got, exp, abs_tol=1e-6)

    # Stale VRState fails closed and requires releasing Grip first.
    clock.now_s = 103.0
    node._on_timer()
    assert len(published) == 2

    clock.now_s = 103.02
    node._on_vr_state(
        _make_vr_msg(14.50, right_gripper=1.0, right_trigger=0.0)
    )
    node._on_timer()
    assert len(published) == 2

    clock.now_s = 103.03
    node._on_vr_state(
        _make_vr_msg(14.55, right_gripper=0.0, right_trigger=0.0)
    )

    # Disconnected controller or out-of-range trigger fails closed.
    clock.now_s = 103.05
    node._on_vr_state(
        _make_vr_msg(
            13.05, right_status=0, right_gripper=1.0, right_trigger=0.5
        )
    )
    node._on_timer()
    assert len(published) == 2

    clock.now_s = 103.10
    node._on_vr_state(
        _make_vr_msg(13.10, right_gripper=1.0, right_trigger=1.5)
    )
    node._on_timer()
    assert len(published) == 2


def test_keyboard_activation_mode_and_reset_rearm() -> None:
    module = _load_revo2_module()
    clock = _FakeClock(50.0)
    node = module.Revo2PicoVRTeleOpNode(
        monotonic_fn=clock,
        parameter_overrides=[
            ros_stubs._Parameter("hand_sides", ["left", "right"]),
            ros_stubs._Parameter("operator_input_source", "keyboard"),
            ros_stubs._Parameter("keyboard_control_side", "left"),
        ],
    )
    left_published = node.command_publishers["left"].messages
    right_published = node.command_publishers["right"].messages
    act_cls = sys.modules[
        "robo_orchard_teleop_msg_ros2.msg"
    ].TeleopActivationState
    control_mode = sys.modules["robo_orchard_teleop_msg_ros2.msg"].ControlMode

    node._on_vr_state(_make_vr_msg(1.0, left_trigger=1.0, right_trigger=1.0))

    # ACTIVE before INACTIVE is rejected by TopicActivationMonitor.
    node._on_keyboard_activation(act_cls(state=act_cls.ACTIVE))
    node._on_timer()
    assert left_published == []

    # INACTIVE then ACTIVE -> left publishes, right stays gated.
    node._on_keyboard_activation(act_cls(state=act_cls.INACTIVE))
    node._on_keyboard_activation(act_cls(state=act_cls.ACTIVE))
    node._on_timer()
    assert len(left_published) == 1
    assert right_published == []

    # RESETTING requires re-arm on keyboard monitor.
    node._on_control_status(SimpleNamespace(data=control_mode.RESETTING))
    node._on_control_status(SimpleNamespace(data=control_mode.TAKEOVER))
    node._on_keyboard_activation(act_cls(state=act_cls.ACTIVE))
    node._on_timer()
    assert len(left_published) == 1

    node._on_keyboard_activation(act_cls(state=act_cls.INACTIVE))
    node._on_keyboard_activation(act_cls(state=act_cls.ACTIVE))
    node._on_timer()
    assert len(left_published) == 2

    # Stale VRState also requires keyboard re-arm.
    clock.now_s = 51.0
    node._on_timer()
    node._on_vr_state(_make_vr_msg(2.0, left_trigger=0.0, right_trigger=0.0))
    node._on_keyboard_activation(act_cls(state=act_cls.ACTIVE))
    node._on_timer()
    assert len(left_published) == 2

    node._on_keyboard_activation(act_cls(state=act_cls.INACTIVE))
    node._on_keyboard_activation(act_cls(state=act_cls.ACTIVE))
    node._on_timer()
    assert len(left_published) == 3


def test_revo2_teleop_readme_and_cmake_entrypoint_contract() -> None:
    import re

    cmake_text = (TELEOP_PKG_ROOT / "CMakeLists.txt").read_text(
        encoding="utf-8"
    )
    assert (
        '"revo2_pico_vr_teleop|robo_orchard_teleop_ros2.robot.revo2.pico_vr"'
        in cmake_text
    )
    assert not (
        TELEOP_PKG_ROOT / "launch" / "revo2_pico_teleop.launch.py"
    ).exists()

    readme_path = TELEOP_PKG_ROOT / "README.md"
    readme_text = readme_path.read_text(encoding="utf-8")
    assert "revo2_pico_vr_teleop" in readme_text

    for target in re.findall(r"\]\(([^)#]+)(?:#[^)]*)?\)", readme_text):
        if target.startswith(("http://", "https://")):
            continue
        resolved = (readme_path.parent / target).resolve()
        assert resolved.exists(), f"Broken README link target: {target}"


def test_pico_grip_hold_ignores_zero_or_rewound_vr_stamp() -> None:
    module = _load_revo2_module()
    clock = _FakeClock(200.0)
    node = module.Revo2PicoVRTeleOpNode(
        monotonic_fn=clock,
        parameter_overrides=[
            ros_stubs._Parameter("hand_sides", ["left"]),
        ],
    )
    published = node.command_publishers["left"].messages

    # Zero header.stamp and rewound VR timestamps must still engage via
    # local monotonic hold duration.
    node._on_vr_state(_make_vr_msg(0.0, left_gripper=1.0, left_trigger=0.5))
    node._on_timer()
    assert published == []

    clock.now_s = 200.6
    node._on_vr_state(_make_vr_msg(50.0, left_gripper=1.0, left_trigger=0.5))
    node._on_timer()
    assert published == []

    clock.now_s = 201.05
    node._on_vr_state(_make_vr_msg(0.0, left_gripper=1.0, left_trigger=0.5))
    node._on_timer()
    assert len(published) == 1

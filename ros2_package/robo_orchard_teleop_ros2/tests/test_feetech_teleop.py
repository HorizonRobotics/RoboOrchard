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
import sys
import types
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from unittest import mock

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from robo_orchard_teleop_ros2.bridge.feetech.mapping import (  # noqa: E402
    CommandTrackingWatchdog,
    FeetechJointMapper,
    TakeoverState,
    TakeoverStateHysteresis,
    gripper_haptic_wall_effort,
    ordered_positions,
)


class _Clock:
    def __init__(self, now: float = 0.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now


def _make_mapper(**overrides) -> FeetechJointMapper:
    params = dict(
        directions=[1.0] * 7 + [1.0],
        scales=[1.0] * 7 + [5.4 / math.radians(50.0)],
        offsets_rad=[0.0] * 8,
        max_step_rad=0.2,
        lower_limits_rad=[-2.5] * 7 + [0.0],
        upper_limits_rad=[2.5] * 7 + [5.4],
        has_gripper=True,
    )
    params.update(overrides)
    return FeetechJointMapper(**params)


def test_mapper_calibration_gripper_saturation_and_variable_dof():
    # 6-DoF arm without gripper works without 7-joint hardcoding.
    arm6 = FeetechJointMapper(
        directions=[1.0, -1.0, 1.0, -1.0, 1.0, 1.0],
        scales=[1.0] * 6,
        offsets_rad=[0.1] * 6,
        max_step_rad=0.2,
        lower_limits_rad=[-2.0] * 6,
        upper_limits_rad=[2.0] * 6,
        has_gripper=False,
    )
    assert arm6.mapped_target([0.2, 0.2, 0.0, 0.0, 0.0, 0.0])[:2] == (
        pytest.approx([0.3, -0.1])
    )

    # 7-DoF arm + trailing gripper clamp per joint while other joints track.
    m = _make_mapper()
    assert m.mapped_target([0.0] * 7 + [2.0])[-1] == pytest.approx(5.4)
    assert m.mapped_target([0.0] * 7 + [-1.0])[-1] == pytest.approx(0.0)
    assert m.mapped_target([2.8, -0.4] + [0.0] * 6)[:2] == pytest.approx(
        [2.5, -0.4]
    )
    assert m.mapped_target([-3.1, 0.3] + [0.0] * 6)[:2] == pytest.approx(
        [-2.5, 0.3]
    )

    # Arm and gripper feedback past soft limits clamp cleanly into configured
    # bounds instead of raising and blocking takeover; non-finite values fail.
    initial = m.start(
        [2.9, 0.2] + [0.0] * 6,
        [-2.80, 0.0] + [0.0] * 5 + [-0.40],
        TakeoverState.ALIGNING,
    )
    assert initial[0] == pytest.approx(-2.5)
    assert initial[7] == pytest.approx(0.0)
    assert m.maximum_error([0.0] * 8, [2.75] + [0.0] * 6 + [5.8]) == (
        pytest.approx(2.5)
    )
    m.stop()
    with pytest.raises(ValueError, match="must be finite"):
        m.start([0.0] * 8, [math.nan] + [0.0] * 7, TakeoverState.ALIGNING)


def test_mapper_aligning_to_tracking_transition_and_step_guard():
    clock = _Clock(0.0)
    m = _make_mapper(
        max_step_rad=0.15,
        alignment_max_velocity_rad_s=0.4,
        alignment_max_acceleration_rad_s2=4.0,
        tracking_max_velocity_rad_s=2.0,
        tracking_max_acceleration_rad_s2=10.0,
        teleop_frequency_hz=100.0,
        monotonic=clock,
    )
    hysteresis = TakeoverStateHysteresis(
        tracking_entry_threshold_rad=0.05,
        alignment_entry_threshold_rad=0.5,
        alignment_entry_dwell_s=0.1,
    )

    leader = [0.2] + [0.0] * 7
    follower = [0.0] * 8
    err = m.maximum_error(leader, follower)
    phase = hysteresis.select(m.state, err, clock.now)
    assert phase == TakeoverState.ALIGNING
    m.start(leader, follower, phase)

    # Advance smooth alignment until within tracking threshold.
    cmd = follower
    for _ in range(80):
        clock.now += 0.01
        cmd = m.map(leader)
        err = max(abs(leader[i] - cmd[i]) for i in range(7))
        next_phase = hysteresis.select(m.state, err, clock.now)
        if next_phase != m.state:
            m.set_state(next_phase)
            break
    assert m.state == TakeoverState.TELEOPERATING
    assert cmd[0] == pytest.approx(0.2, abs=0.05)

    # Abrupt arm target jump above max_step_rad is rejected, while scaled
    # gripper travel up to gripper_max_step_rad (1.0) is accepted.
    clock.now += 0.01
    m.validate_target_step([0.2] + [0.0] * 6 + [math.radians(5.0)])
    with pytest.raises(ValueError, match="max_step_rad"):
        m.validate_target_step([0.5] + [0.0] * 7)


def test_watchdog_monitors_arm_joints_and_ignores_gripper_contact():
    watchdog = CommandTrackingWatchdog(
        maximum_error_rad=0.35, timeout_s=0.5, arm_joint_count=7
    )
    # Gripper held at 5.4 while feedback stays 0.0 on grasped object: no fault.
    for t in (0.0, 0.4, 0.8):
        assert watchdog.update([0.0] * 7 + [5.4], [0.0] * 8, t) == (
            False,
            0.0,
        )
    # Arm joint stall trips after timeout_s.
    assert not watchdog.update([0.8] + [0.0] * 7, [0.0] * 8, 1.0)[0]
    assert watchdog.update([0.8] + [0.0] * 7, [0.0] * 8, 1.55)[0]


def test_ordered_positions_selects_single_arm_subset_from_shared_bus():
    bus_names = [f"left_{i}" for i in range(4)] + [
        f"right_{i}" for i in range(4)
    ]
    bus_pos = [0.1, 0.2, 0.3, 0.4, 1.1, 1.2, 1.3, 1.4]
    assert ordered_positions(
        bus_names, bus_pos, [f"right_{i}" for i in range(4)]
    ) == pytest.approx([1.1, 1.2, 1.3, 1.4])


@dataclass
class _JointState:
    name: list[str]
    position: list[float]
    effort: list[float]

    def __init__(
        self,
        name: list[str] | None = None,
        position: list[float] | None = None,
        effort: list[float] | None = None,
    ) -> None:
        self.header = types.SimpleNamespace(stamp=None)
        self.name = list(name or [])
        self.position = list(position or [])
        self.effort = list(effort or [])


class _ControlMode:
    RESETTING = 3
    TAKEOVER = 2

    def __init__(self, data: int) -> None:
        self.data = data


class _TeleopActivationState:
    UNAVAILABLE = 0
    INACTIVE = 1
    ACTIVE = 2
    PENDING = 3

    def __init__(self, state: int) -> None:
        self.state = state


class _StubNode:
    overrides: dict = {}

    def __init__(self, name: str, **_kwargs) -> None:
        self.node_name = name
        self._parameters: dict = {}
        self.subscriptions: dict[str, object] = {}
        self.publishers: dict[str, object] = {}
        self.timers: list[object] = []
        self.logs: list[tuple[str, str]] = []

    def declare_parameter(self, name: str, default_value, descriptor=None):
        self._parameters[name] = type(self).overrides.get(name, default_value)

    def get_parameter(self, name: str):
        return types.SimpleNamespace(value=self._parameters[name])

    def create_publisher(self, _msg_type, topic: str, _depth: int):
        pub = types.SimpleNamespace(
            messages=[], publish=lambda m: pub.messages.append(m)
        )
        self.publishers[topic] = pub
        return pub

    def create_subscription(
        self, _msg_type, topic: str, callback, _depth: int
    ):
        self.subscriptions[topic] = callback
        return object()

    def create_timer(self, _period_s: float, callback):
        self.timers.append(callback)
        return object()

    def get_logger(self):
        return types.SimpleNamespace(
            info=lambda m: self.logs.append(("info", str(m))),
            warning=lambda m: self.logs.append(("warning", str(m))),
            error=lambda m: self.logs.append(("error", str(m))),
        )

    def get_clock(self):
        return types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(to_msg=lambda: "stamp")
        )


def _load_teleop_module():
    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda *a, **kw: None
    rclpy.shutdown = lambda *a, **kw: None
    rclpy.spin = lambda *a, **kw: None
    rclpy.ok = lambda: True

    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = _StubNode
    rclpy_exec = types.ModuleType("rclpy.executors")
    rclpy_exec.ExternalShutdownException = RuntimeError

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.JointState = _JointState

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    std_msgs_msg.String = lambda data="": types.SimpleNamespace(data=data)

    teleop_msgs = types.ModuleType("robo_orchard_teleop_msg_ros2")
    teleop_msgs_msg = types.ModuleType("robo_orchard_teleop_msg_ros2.msg")
    teleop_msgs_msg.ControlMode = _ControlMode
    teleop_msgs_msg.TeleopActivationState = _TeleopActivationState

    stubs = {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "rclpy.executors": rclpy_exec,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msgs_msg,
        "robo_orchard_teleop_msg_ros2": teleop_msgs,
        "robo_orchard_teleop_msg_ros2.msg": teleop_msgs_msg,
    }
    with mock.patch.dict(sys.modules, stubs):
        sys.modules.pop("robo_orchard_teleop_ros2.activation.intent", None)
        sys.modules.pop("robo_orchard_teleop_ros2.bridge.feetech.teleop", None)
        from robo_orchard_teleop_ros2.bridge.feetech import teleop as mod

        return mod


@contextmanager
def _teleop_node(mod, clock: _Clock, **overrides):
    leader_names = [f"leader_left_{i}" for i in range(1, 5)]
    follower_names = [f"robot_left_{i}" for i in range(1, 5)]
    settings = {
        "leader_joint_names": leader_names,
        "follower_joint_names": follower_names,
        "has_gripper": False,
        "joint_directions": [1.0] * 4,
        "joint_scales": [1.0] * 4,
        "joint_offsets_rad": [0.0] * 4,
        "joint_lower_limits_rad": [-2.0] * 4,
        "joint_upper_limits_rad": [2.0] * 4,
        "alignment_threshold_rad": 0.1,
        "tracking_fallback_threshold_rad": 0.8,
        "max_command_tracking_error_rad": 0.3,
        "tracking_error_timeout_s": 0.4,
    }
    settings.update(overrides)
    _StubNode.overrides = settings
    try:
        yield mod.FeetechJointTeleopNode(monotonic=clock)
    finally:
        _StubNode.overrides = {}


def test_teleop_node_rejects_uncalibrated_nan_defaults():
    mod = _load_teleop_module()
    _StubNode.overrides = {}
    try:
        with pytest.raises(ValueError, match="finite"):
            mod.FeetechJointTeleopNode(monotonic=_Clock())
    finally:
        _StubNode.overrides = {}


def test_teleop_node_lifecycle_reset_interlock_and_watchdog_lockout():
    mod = _load_teleop_module()
    clock = _Clock(1.0)
    with _teleop_node(mod, clock) as node:
        on_leader = node.subscriptions["/feetech_bridge/joint_state"]
        on_follower = node.subscriptions["/robot/joint_state"]
        on_act = node.subscriptions["/teleop/activation/state"]
        on_status = node.subscriptions["/robot/control/status"]
        cmd_pub = node.publishers["/feetech_teleop/joint_cmd"]
        state_pub = node.publishers["/feetech_teleop/state"]

        def feed_bus(l_pos, f_pos):
            on_leader(
                _JointState(
                    name=[f"leader_right_{i}" for i in range(1, 5)]
                    + [f"leader_left_{i}" for i in range(1, 5)],
                    position=[0.0] * 4 + list(l_pos),
                )
            )
            on_follower(
                _JointState(
                    name=[f"robot_left_{i}" for i in range(1, 5)],
                    position=list(f_pos),
                )
            )

        feed_bus([0.05, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0])
        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        assert state_pub.messages[-1].data == "aligning"
        assert len(cmd_pub.messages) == 1

        # Next tick within alignment threshold enters teleoperating.
        clock.now += 0.005
        feed_bus([0.05, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0])
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        assert state_pub.messages[-1].data == "teleoperating"

        # Control Manager RESETTING clears session and requires release rearm.
        on_status(_ControlMode(_ControlMode.RESETTING))
        assert state_pub.messages[-1].data == "inactive"
        on_status(_ControlMode(_ControlMode.TAKEOVER))
        clock.now += 0.005
        feed_bus([0.05, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0])
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        assert state_pub.messages[-1].data == "inactive"

        # Release + re-engage resumes operation.
        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        assert state_pub.messages[-1].data == "aligning"

        # Sustained tracking error triggers FAULT_LOCKOUT holding pose,
        # and releasing activation clears lockout back to INACTIVE.
        for _ in range(120):
            clock.now += 0.005
            feed_bus([0.8, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0])
            on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
            if state_pub.messages[-1].data == "fault_lockout":
                break
        assert state_pub.messages[-1].data == "fault_lockout"
        assert cmd_pub.messages[-1].position == pytest.approx([0.0] * 4)

        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        assert state_pub.messages[-1].data == "inactive"


def test_teleop_node_aligns_smoothly_from_large_initial_offset():
    mod = _load_teleop_module()
    clock = _Clock(1.0)
    with _teleop_node(
        mod,
        clock,
        alignment_max_velocity_rad_s=0.3,
        alignment_max_acceleration_rad_s2=1.2,
    ) as node:
        on_leader = node.subscriptions["/feetech_bridge/joint_state"]
        on_follower = node.subscriptions["/robot/joint_state"]
        on_act = node.subscriptions["/teleop/activation/state"]
        cmd_pub = node.publishers["/feetech_teleop/joint_cmd"]
        state_pub = node.publishers["/feetech_teleop/state"]

        # 90-degree (pi/2) initial mismatch enters smooth ALIGNING instead of
        # failing closed, while rate-limiting the commanded step.
        on_leader(
            _JointState(
                name=[f"leader_left_{i}" for i in range(1, 5)],
                position=[1.5707963268, 0.0, 0.0, 0.0],
            )
        )
        on_follower(
            _JointState(
                name=[f"robot_left_{i}" for i in range(1, 5)],
                position=[0.0, 0.0, 0.0, 0.0],
            )
        )
        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))

        assert state_pub.messages[-1].data == "aligning"
        assert len(cmd_pub.messages) == 1
        assert 0.0 <= cmd_pub.messages[-1].position[0] < 0.05

        # Re-engaging and holding when follower rests past soft limit clamps
        # feedback into configured bounds without tripping the watchdog.
        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        on_follower(
            _JointState(
                name=[f"robot_left_{i}" for i in range(1, 5)],
                position=[-2.60, 0.0, 0.0, 0.0],
            )
        )
        on_leader(
            _JointState(
                name=[f"leader_left_{i}" for i in range(1, 5)],
                position=[-2.60, 0.0, 0.0, 0.0],
            )
        )
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        for _ in range(120):
            clock.now += 0.005
            on_follower(
                _JointState(
                    name=[f"robot_left_{i}" for i in range(1, 5)],
                    position=[-2.60, 0.0, 0.0, 0.0],
                )
            )
            on_leader(
                _JointState(
                    name=[f"leader_left_{i}" for i in range(1, 5)],
                    position=[-2.60, 0.0, 0.0, 0.0],
                )
            )
            on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        assert state_pub.messages[-1].data == "teleoperating"
        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        assert state_pub.messages[-1].data == "inactive"
        assert cmd_pub.messages[-1].position[0] == pytest.approx(-2.0)


def test_mapper_clamps_overtravel_while_rejecting_raw_wraparound_jump():
    clock = _Clock(0.0)
    m = _make_mapper(
        max_step_rad=0.25,
        tracking_max_velocity_rad_s=10.0,
        tracking_max_acceleration_rad_s2=100.0,
        teleop_frequency_hz=100.0,
        monotonic=clock,
    )
    m.start(
        [2.45, 0.1] + [0.0] * 6,
        [2.45, 0.1] + [0.0] * 6,
        TakeoverState.TELEOPERATING,
    )

    # Leader pushes joint 1 past +2.5 rad while moving joint 2 normally:
    # joint 1 saturates at +2.5 rad, joint 2 keeps moving, and returning inside
    # limits resumes tracking without step faults.
    for j1, j2 in (
        (2.60, 0.20),
        (2.75, 0.30),
        (2.60, 0.35),
        *([(2.40, 0.40)] * 10),
    ):
        clock.now += 0.01
        cmd = m.map([j1, j2] + [0.0] * 6)
        assert cmd[0] <= 2.5
    assert cmd[0] == pytest.approx(2.40, abs=0.01)
    assert cmd[1] == pytest.approx(0.40, abs=0.01)

    # Single-turn wraparound jump (e.g. +2.4 -> -2.6 raw) still trips
    # max_step_rad on raw_target before clamping.
    clock.now += 0.01
    with pytest.raises(ValueError, match="max_step_rad"):
        m.validate_target_step([-2.6, 0.40] + [0.0] * 6)


def test_gripper_haptic_wall_and_release_preload_retention():
    # Pure function: closing toward 0 (follower_close_direction=-1) with
    # leader_to_follower_direction=-1 pushes leader toward negative opening.
    assert (
        gripper_haptic_wall_effort(
            3.1,
            3.2,
            leader_to_follower_direction=-1.0,
            follower_close_direction=-1.0,
            deadband_rad=0.15,
            stiffness_raw_per_rad=700.0,
            max_effort_raw=220.0,
        )
        == 0.0
    )
    # Opening away from contact never resists motion (unilateral).
    assert (
        gripper_haptic_wall_effort(
            4.5,
            3.2,
            leader_to_follower_direction=-1.0,
            follower_close_direction=-1.0,
            deadband_rad=0.15,
            stiffness_raw_per_rad=700.0,
            max_effort_raw=220.0,
        )
        == 0.0
    )
    # Squeezing 0.35 rad past contact (0.20 rad past deadband) pushes leader
    # toward opening (-140.0) and saturates at -220.0 on deeper squeeze.
    assert gripper_haptic_wall_effort(
        2.85,
        3.20,
        leader_to_follower_direction=-1.0,
        follower_close_direction=-1.0,
        deadband_rad=0.15,
        stiffness_raw_per_rad=700.0,
        max_effort_raw=220.0,
    ) == pytest.approx(-140.0)
    assert gripper_haptic_wall_effort(
        0.0,
        3.20,
        leader_to_follower_direction=1.0,
        follower_close_direction=-1.0,
        deadband_rad=0.15,
        stiffness_raw_per_rad=700.0,
        max_effort_raw=220.0,
    ) == pytest.approx(220.0)

    # Node integration: squeeze emits haptic effort, and releasing activation
    # clears haptic effort to 0.0 while preserving grasped gripper command.
    mod = _load_teleop_module()
    clock = _Clock(1.0)
    leader_names = ["l_j1", "l_j2", "l_grip"]
    follower_names = ["f_j1", "f_j2", "f_grip"]
    with _teleop_node(
        mod,
        clock,
        leader_joint_names=leader_names,
        follower_joint_names=follower_names,
        has_gripper=True,
        joint_directions=[1.0, 1.0, -1.0],
        joint_scales=[1.0, 1.0, 1.0],
        joint_offsets_rad=[0.0, 0.0, 3.0],
        joint_lower_limits_rad=[-2.0, -2.0, -0.3],
        joint_upper_limits_rad=[2.0, 2.0, 5.4],
        gripper_max_step_rad=6.0,
        gripper_max_velocity_rad_s=20.0,
        gripper_max_acceleration_rad_s2=200.0,
        gripper_haptic_effort_topic="/feetech_bridge/effort_cmd",
        gripper_close_direction=-1.0,
        gripper_haptic_deadband_rad=0.15,
        gripper_haptic_stiffness_raw_per_rad=700.0,
        gripper_haptic_max_effort_raw=220.0,
    ) as node:
        on_leader = node.subscriptions["/feetech_bridge/joint_state"]
        on_follower = node.subscriptions["/robot/joint_state"]
        on_act = node.subscriptions["/teleop/activation/state"]
        cmd_pub = node.publishers["/feetech_teleop/joint_cmd"]
        haptic_pub = node.publishers["/feetech_bridge/effort_cmd"]

        # Engage aligned, grasping an object blocked at f_grip = 1.5 rad while
        # leader squeezes toward -0.2 rad (leader l_grip = +3.2 rad).
        on_leader(_JointState(name=leader_names, position=[0.0, 0.0, 3.2]))
        on_follower(_JointState(name=follower_names, position=[0.0, 0.0, 1.5]))
        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))

        for _ in range(80):
            clock.now += 0.005
            on_leader(
                _JointState(name=leader_names, position=[0.1, -0.1, 3.2])
            )
            on_follower(
                _JointState(name=follower_names, position=[0.08, -0.08, 1.5])
            )
            on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))

        assert cmd_pub.messages[-1].position[2] == pytest.approx(-0.2)
        assert haptic_pub.messages[-1].name == ["l_grip"]
        assert haptic_pub.messages[-1].effort == [pytest.approx(-220.0)]

        # Fallback TRACKING -> ALIGNING immediately clears haptic effort.
        for _ in range(40):
            clock.now += 0.005
            on_leader(
                _JointState(name=leader_names, position=[0.1, -0.1, 3.2])
            )
            on_follower(
                _JointState(name=follower_names, position=[-0.85, -0.08, 1.5])
            )
            on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
            if node._state == mod.TakeoverState.ALIGNING:
                break
        assert node._state == mod.TakeoverState.ALIGNING
        assert haptic_pub.messages[-1].effort == [0.0]

        # Re-enter tracking with follower gripper resting past upper soft limit
        # (5.8 > 5.4): open command at 5.4 must NOT emit phantom haptic wall.
        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        on_leader(_JointState(name=leader_names, position=[0.0, 0.0, -2.5]))
        on_follower(_JointState(name=follower_names, position=[0.0, 0.0, 5.8]))
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        count_before = len(haptic_pub.messages)
        for _ in range(10):
            clock.now += 0.005
            on_leader(
                _JointState(name=leader_names, position=[0.0, 0.0, -2.5])
            )
            on_follower(
                _JointState(name=follower_names, position=[0.0, 0.0, 5.8])
            )
            on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        assert len(haptic_pub.messages) == count_before

        # Squeeze again, verify RESETTING clears haptic, then verify INACTIVE
        # release preserves grasped gripper target while stopping arm joints.
        for _ in range(80):
            clock.now += 0.005
            on_leader(
                _JointState(name=leader_names, position=[0.05, -0.05, 3.2])
            )
            on_follower(
                _JointState(name=follower_names, position=[0.04, -0.04, 1.5])
            )
            on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        assert haptic_pub.messages[-1].effort == [pytest.approx(-220.0)]

        on_act(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        assert cmd_pub.messages[-1].position == pytest.approx(
            [0.04, -0.04, -0.2]
        )
        assert haptic_pub.messages[-1].effort == [0.0]

        # Re-engage squeeze and verify ControlMode.RESETTING also clears wall.
        on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        for _ in range(40):
            clock.now += 0.005
            on_leader(
                _JointState(name=leader_names, position=[0.05, -0.05, 3.2])
            )
            on_follower(
                _JointState(name=follower_names, position=[0.04, -0.04, 1.5])
            )
            on_act(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        assert haptic_pub.messages[-1].effort[0] < 0.0
        node.subscriptions["/robot/control/status"](
            _ControlMode(_ControlMode.RESETTING)
        )
        assert haptic_pub.messages[-1].effort == [0.0]

    # Positive follower_close_direction (+1.0) and parameter validation checks.
    assert gripper_haptic_wall_effort(
        0.80,
        0.45,
        leader_to_follower_direction=1.0,
        follower_close_direction=1.0,
        deadband_rad=0.15,
        stiffness_raw_per_rad=500.0,
        max_effort_raw=200.0,
    ) == pytest.approx(-100.0)
    assert gripper_haptic_wall_effort(
        0.80,
        0.45,
        leader_to_follower_direction=-1.0,
        follower_close_direction=1.0,
        deadband_rad=0.15,
        stiffness_raw_per_rad=500.0,
        max_effort_raw=200.0,
    ) == pytest.approx(100.0)
    for bad in (
        {"gripper_close_direction": 0.0},
        {"gripper_haptic_deadband_rad": -0.01},
        {"gripper_haptic_stiffness_raw_per_rad": 0.0},
        {"gripper_haptic_max_effort_raw": -5.0},
    ):
        with pytest.raises(ValueError), _teleop_node(mod, clock, **bad):
            pass

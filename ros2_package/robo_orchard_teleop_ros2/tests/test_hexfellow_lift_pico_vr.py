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

from types import SimpleNamespace

import pytest
from pico_vr_test_helpers import JointState, load_node_module, vr_state


@pytest.fixture
def node():
    return load_node_module("lift").HexfellowLiftPicoVRTeleOpNode()


def feedback(node, position=0.3):
    node._on_state(JointState(name=["joint1"], position=[position]))


def move(node, axis_y=1.0):
    feedback(node)
    node._on_vr_state(vr_state(axis_y=axis_y))
    node.time_s += 0.1
    node._publish_joint_cmd()


def test_defaults_and_wait_for_feedback(node):
    assert node.teleop_frequency_hz == 30.0
    assert node.stale_timeout_s == 0.5
    assert node.timers[0].period == pytest.approx(1 / 30)
    assert node.vr_topic == "/pico_bridge/vr_state"
    assert node.state_topic == "/lift/motor_states"
    assert node.publishers[0].topic == "/hexfellow_teleop/lift_joint_cmd"
    node._on_vr_state(vr_state(axis_y=1.0))
    node.time_s = 0.1
    node._publish_joint_cmd()
    assert node.publishers[0].messages == []


@pytest.mark.parametrize("frequency", [60.0, 90.0])
def test_configured_control_rate(frequency):
    node = load_node_module("lift").HexfellowLiftPicoVRTeleOpNode(
        parameter_overrides=[
            SimpleNamespace(name="teleop_frequency_hz", value=frequency)
        ]
    )
    assert node.timers[0].period == pytest.approx(1 / frequency)


@pytest.mark.parametrize("frequency", [0.0, -1.0, float("nan"), float("inf")])
def test_invalid_control_rate(frequency):
    with pytest.raises(ValueError, match="teleop_frequency_hz"):
        load_node_module("lift").HexfellowLiftPicoVRTeleOpNode(
            parameter_overrides=[
                SimpleNamespace(name="teleop_frequency_hz", value=frequency)
            ]
        )


@pytest.mark.parametrize("axis_y", [-1.0, 1.0])
def test_integrates_right_stick_from_measured_position(node, axis_y):
    move(node, axis_y)
    command = node.publishers[0].messages[-1]
    assert command.name == ["joint1"]
    assert command.position == pytest.approx([0.3 - axis_y * 0.08 * 0.1])


def test_left_controller_does_not_affect_lift(node):
    feedback(node)
    message = vr_state(axis_y=0.0)
    message.left_controller.axis_y = 1.0
    node._on_vr_state(message)
    node.time_s = 0.1
    node._publish_joint_cmd()
    assert node.publishers[0].messages == []


def test_limits_target_lead_and_tracks_moving_feedback(node):
    for tick in range(1, 10):
        node.time_s = tick * 0.1
        feedback(node)
        node._on_vr_state(vr_state(axis_y=1.0))
        node._publish_joint_cmd()
    assert node.target_position == pytest.approx(0.285)
    node.time_s = 1.0
    feedback(node, 0.28)
    node._on_vr_state(vr_state(axis_y=1.0))
    node._publish_joint_cmd()
    assert node.target_position == pytest.approx(0.277)


@pytest.mark.parametrize("position,axis_y", [(0.0, 1.0), (0.6, -1.0)])
def test_stays_within_lift_travel(node, position, axis_y):
    feedback(node, position)
    node._on_vr_state(vr_state(axis_y=axis_y))
    node.time_s = 0.1
    node._publish_joint_cmd()
    assert node.target_position == position


@pytest.mark.parametrize("reason", ["deadzone", "invalid", "stale"])
def test_input_stop_holds_latest_feedback_once(node, reason):
    move(node)
    node.time_s = 0.5 if reason == "stale" else 0.2
    feedback(node, 0.295)
    if reason != "stale":
        node._on_vr_state(
            vr_state(
                axis_y=0.05 if reason == "deadzone" else 1.0,
                status=0 if reason == "invalid" else 1,
            )
        )
    node._publish_joint_cmd()
    assert node.publishers[0].messages[-1].position == [0.295]
    assert not node._motion_active
    count = len(node.publishers[0].messages)
    node._publish_joint_cmd()
    assert len(node.publishers[0].messages) == count


def test_feedback_timeout_suppresses_commands_and_reseeds_target(node):
    move(node)
    count = len(node.publishers[0].messages)
    node.time_s = 0.5
    node._on_vr_state(vr_state(axis_y=1.0))
    node._publish_joint_cmd()
    assert len(node.publishers[0].messages) == count
    assert node._motion_active
    feedback(node, 0.4)
    node.time_s = 0.6
    node._publish_joint_cmd()
    assert node.target_position == pytest.approx(0.392)


@pytest.mark.parametrize("reason", ["deadzone", "invalid", "stale"])
def test_feedback_recovery_holds_after_input_stop(node, reason):
    move(node)
    node.time_s = 0.5
    if reason != "stale":
        node._on_vr_state(
            vr_state(
                axis_y=0.0 if reason == "deadzone" else 1.0,
                status=0 if reason == "invalid" else 1,
            )
        )
    node._publish_joint_cmd()
    assert len(node.publishers[0].messages) == 1

    node.time_s = 0.6
    feedback(node, 0.296)
    node._publish_joint_cmd()
    assert [msg.position for msg in node.publishers[0].messages] == [
        pytest.approx([0.292]),
        pytest.approx([0.296]),
    ]
    assert not node._motion_active
    node.time_s = 0.7
    feedback(node, 0.297)
    node._publish_joint_cmd()
    assert len(node.publishers[0].messages) == 2


def test_feedback_recovery_without_prior_motion_does_not_publish(node):
    feedback(node)
    node.time_s = 0.5
    node._publish_joint_cmd()
    node.time_s = 0.6
    feedback(node, 0.296)
    node._on_vr_state(vr_state(axis_y=0.0))
    node._publish_joint_cmd()
    assert node.publishers[0].messages == []


@pytest.mark.parametrize(
    "names,positions",
    [
        (["joint1"], [float("nan")]),
        (["joint1"], [float("inf")]),
        (["other"], [0.3]),
        (["joint1"], []),
        ([], [0.2, 0.3]),
    ],
)
def test_invalid_feedback_does_not_initialize_or_refresh(
    node, names, positions
):
    message = JointState(name=names, position=positions)
    node._on_state(message)
    assert not node._has_fresh_state()
    feedback(node)
    node.time_s = 0.5
    node._on_state(message)
    assert not node._has_fresh_state()


@pytest.mark.parametrize(
    "names,positions", [(["joint0", "joint1"], [0.0, 0.3]), ([], [0.3])]
)
def test_selects_lift_joint_feedback(node, names, positions):
    node._on_state(JointState(name=names, position=positions))
    assert node.target_position == 0.3


@pytest.mark.parametrize("axis_y", [float("nan"), float("inf"), 0.01])
def test_invalid_or_small_axis_does_not_move(node, axis_y):
    move(node, axis_y)
    assert node.publishers[0].messages == []


def test_output_and_feedback_topics_are_configurable():
    node = load_node_module("lift").HexfellowLiftPicoVRTeleOpNode(
        parameter_overrides=[
            SimpleNamespace(name="joint_cmd_topic", value="/override/lift"),
            SimpleNamespace(name="state_topic", value="/measured/lift"),
        ]
    )
    assert node.publishers[0].topic == "/override/lift"
    assert node.subscriptions[1].topic == "/measured/lift"


@pytest.mark.parametrize("timeout", [None, 0.25, 1.0])
@pytest.mark.parametrize("source", ["vr", "feedback"])
def test_stale_timeout_gates_each_source_at_boundary(timeout, source):
    overrides = (
        []
        if timeout is None
        else [SimpleNamespace(name="stale_timeout_s", value=timeout)]
    )
    node = load_node_module("lift").HexfellowLiftPicoVRTeleOpNode(
        parameter_overrides=overrides
    )
    timeout = 0.5 if timeout is None else timeout
    move(node)
    node.time_s = timeout - 0.01
    node._publish_joint_cmd()
    assert node._has_fresh_vr_state()
    assert node._has_fresh_state()
    assert node._motion_active
    count = len(node.publishers[0].messages)
    node.time_s = timeout
    if source == "vr":
        feedback(node, 0.295)
        assert not node._has_fresh_vr_state()
        assert node._has_fresh_state()
    else:
        node._on_vr_state(vr_state(axis_y=1.0))
        assert node._has_fresh_vr_state()
        assert not node._has_fresh_state()
    node._publish_joint_cmd()
    if source == "vr":
        assert len(node.publishers[0].messages) == count + 1
        assert node.publishers[0].messages[-1].position == [0.295]
        assert not node._motion_active
    else:
        assert len(node.publishers[0].messages) == count


def test_configurable_joint_name_and_positive_axis_sign():
    node = load_node_module("lift").HexfellowLiftPicoVRTeleOpNode(
        parameter_overrides=[
            SimpleNamespace(name="joint_name", value="lift_joint"),
            SimpleNamespace(name="axis_y_sign", value=1.0),
            SimpleNamespace(name="max_position", value=0.42),
        ]
    )
    node._on_state(JointState(name=["lift_joint"], position=[0.12]))
    node._on_vr_state(vr_state(axis_y=1.0))
    node.time_s += 0.1
    node._publish_joint_cmd()
    command = node.publishers[0].messages[-1]
    assert command.name == ["lift_joint"]
    assert command.position == pytest.approx([0.12 + 0.08 * 0.1])


@pytest.mark.parametrize(
    "overrides,match",
    [
        ({"vr_topic": ""}, "vr_topic"),
        ({"joint_cmd_topic": ""}, "joint_cmd_topic"),
        ({"state_topic": " "}, "state_topic"),
        ({"control_status_topic": " "}, "control_status_topic"),
        ({"joint_name": " "}, "joint_name"),
        ({"deadzone": 1.0}, "deadzone"),
        ({"stale_timeout_s": 0.0}, "stale_timeout_s"),
        ({"min_position": 0.5, "max_position": 0.2}, "min_position"),
        ({"position_rate": 0.0}, "position_rate"),
        ({"target_lead_limit": -0.01}, "target_lead_limit"),
        ({"axis_y_sign": float("inf")}, "axis_y_sign"),
    ],
)
def test_lift_rejects_invalid_parameter_bounds(overrides, match):
    with pytest.raises(ValueError, match=match):
        load_node_module("lift").HexfellowLiftPicoVRTeleOpNode(
            parameter_overrides=[
                SimpleNamespace(name=k, value=v) for k, v in overrides.items()
            ]
        )


def test_non_takeover_modes_suppress_integration_without_preloading_lead(node):
    status_subs = [
        sub
        for sub in node.subscriptions
        if sub.topic == "/robot/control/status"
    ]
    assert len(status_subs) == 1
    assert status_subs[0].qos == 10

    feedback(node, 0.30)
    for mode in ("stop", "auto", "resetting"):
        status_subs[0].callback(SimpleNamespace(data=mode))
        for _ in range(5):
            node.time_s += 0.1
            feedback(node, 0.30)
            node._on_vr_state(vr_state(axis_y=1.0))
            node._publish_joint_cmd()
        assert node.publishers[0].messages == []
        assert not node._motion_active
        assert node.target_position == pytest.approx(0.30)

    # Entering TAKEOVER with stick still held starts smoothly from measured
    # position (single tick step, not preloaded lead_limit).
    status_subs[0].callback(SimpleNamespace(data="takeover"))
    node.time_s += 0.1
    feedback(node, 0.30)
    node._on_vr_state(vr_state(axis_y=1.0))
    node._publish_joint_cmd()
    assert len(node.publishers[0].messages) == 1
    assert node.publishers[0].messages[-1].position == pytest.approx(
        [0.30 - 0.08 * 0.1]
    )

    # Leaving TAKEOVER mid-motion clears _motion_active and snaps target back.
    status_subs[0].callback(SimpleNamespace(data="stop"))
    assert not node._motion_active
    assert node.target_position == pytest.approx(0.30)

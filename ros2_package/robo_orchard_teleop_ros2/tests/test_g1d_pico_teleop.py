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
from concurrent.futures import Future
from pathlib import Path

import pytest
from launch_stubs import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    Node,
    load_launch_module,
)

PACKAGE_DIR = Path(__file__).resolve().parents[1]
if str(PACKAGE_DIR) not in sys.path:
    sys.path.insert(0, str(PACKAGE_DIR))

_ROS_STUB_MODULE_PREFIXES = (
    "geometry_msgs",
    "rclpy",
    "robo_orchard_pico_msg_ros2",
    "robo_orchard_teleop_msg_ros2",
    "robo_orchard_teleop_ros2.bridge.pico",
    "robo_orchard_teleop_ros2.ik",
    "robo_orchard_teleop_ros2.msg_adaptor",
    "robo_orchard_teleop_ros2.robot.common.pico_utils",
    "robo_orchard_teleop_ros2.robot.g1d.pico_vr",
    "robo_orchard_teleop_ros2.robot.piper.pico_vr",
    "sensor_msgs",
    "std_msgs",
    "std_srvs",
    "test_pico_vr_node",
    "test_pico_teleop",
    "test_topic_activation_intent",
)


def _is_ros_stub_module(name: str) -> bool:
    return any(
        name == prefix or name.startswith(f"{prefix}.")
        for prefix in _ROS_STUB_MODULE_PREFIXES
    )


_saved_modules = {
    name: module
    for name, module in sys.modules.items()
    if _is_ros_stub_module(name)
}
try:
    import test_pico_teleop as teleop_stubs
    import test_pico_vr_node as ros_stubs
    from test_topic_activation_intent import _load_module as _load_topic_intent

    from robo_orchard_teleop_ros2.robot.common.pico_utils import ArmEngageState
    from robo_orchard_teleop_ros2.robot.g1d.pico_vr import (
        G1D_ARM_JOINT_NAMES,
        G1dPicoVRTeleOpNode,
    )

    _real_intent_mod = _load_topic_intent()
    RealTopicActivationIntent = _real_intent_mod.TopicActivationIntent
    RealInactiveActivationIntent = _real_intent_mod.InactiveActivationIntent

    ControlMode = sys.modules["robo_orchard_teleop_msg_ros2.msg"].ControlMode
    TeleopActivationState = sys.modules[
        "robo_orchard_teleop_msg_ros2.msg"
    ].TeleopActivationState
finally:
    for _module_name in tuple(sys.modules):
        if _is_ros_stub_module(_module_name):
            sys.modules.pop(_module_name)
    sys.modules.update(_saved_modules)


class _Context(dict):
    def perform_substitution(self, substitution):
        return substitution.perform(self)


class _FakeClock:
    def __init__(self, now_s: float = 10.0) -> None:
        self.now_s = now_s

    def __call__(self) -> float:
        return self.now_s


def _make_node(
    monkeypatch,
    *,
    has_gripper: bool = True,
    operator_input_source: str = "pico",
    keyboard_control_side: str = "both",
    use_real_intents: bool = False,
    clock: _FakeClock | None = None,
    stale_timeout_s: float = 0.3,
):
    fake_clock = clock if clock is not None else _FakeClock()
    node_globals = G1dPicoVRTeleOpNode.__init__.__globals__

    if use_real_intents:
        monkeypatch.setitem(
            node_globals, "TopicActivationIntent", RealTopicActivationIntent
        )
        monkeypatch.setitem(
            node_globals,
            "InactiveActivationIntent",
            RealInactiveActivationIntent,
        )

    def make_teleop(**kwargs):
        side = kwargs["source_type"]
        trigger_intent = (
            kwargs["trigger_intent"]
            if use_real_intents
            else teleop_stubs._LongPressIntent(side)
        )
        reset_intent = teleop_stubs._ResetIntent(side)
        teleop = teleop_stubs.VRTeleOp(
            source_type=side,
            urdf_path="g1d.urdf",
            base_link_name="torso_link",
            ee_link_name=f"{side}_wrist_yaw_link",
            trigger_intent=trigger_intent,
            reset_intent=reset_intent,
        )
        teleop.ik_solver.get_joint_names = lambda s=side: list(
            G1D_ARM_JOINT_NAMES[s]
        )
        return teleop

    monkeypatch.setitem(node_globals, "VRTeleOp", make_teleop)
    monkeypatch.setitem(node_globals, "Action", teleop_stubs.Action)
    monkeypatch.setitem(
        node_globals,
        "os",
        types.SimpleNamespace(
            path=types.SimpleNamespace(isfile=lambda _: True)
        ),
    )
    node = G1dPicoVRTeleOpNode(
        monotonic_fn=fake_clock,
        parameter_overrides=[
            types.SimpleNamespace(name="urdf_path", value="g1d.urdf"),
            types.SimpleNamespace(name="has_gripper", value=has_gripper),
            types.SimpleNamespace(
                name="stale_timeout_s", value=stale_timeout_s
            ),
            types.SimpleNamespace(
                name="operator_input_source", value=operator_input_source
            ),
            types.SimpleNamespace(
                name="keyboard_control_side", value=keyboard_control_side
            ),
        ],
    )
    node.get_clock = lambda: types.SimpleNamespace(
        now=lambda: types.SimpleNamespace(
            nanoseconds=int(fake_clock.now_s * 1e9),
            to_msg=lambda: types.SimpleNamespace(
                sec=int(fake_clock.now_s),
                nanosec=int((fake_clock.now_s % 1.0) * 1e9),
            ),
        )
    )
    return node


def _controller(
    gripper: float = 0.0,
    trigger: float = 0.0,
    *,
    pose=None,
    status: int = 1,
):
    ctrl = teleop_stubs._Controller(
        status=status,
        pose=teleop_stubs._make_pose() if pose is None else pose,
        gripper=gripper,
    )
    ctrl.trigger = trigger
    return ctrl


def test_g1d_pico_launch_wires_driver_arms_chassis_lift_and_manager():
    launch_path = PACKAGE_DIR / "launch" / "g1d_pico_teleop.launch.py"
    module = load_launch_module(launch_path, "g1d_pico_teleop_launch")
    desc = module.generate_launch_description()
    defaults = {
        entity.name: entity.default_value
        for entity in desc.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert defaults["start_driver"] == "true"
    assert defaults["start_pico_bridge"] == "true"
    assert defaults["start_control_manager"] == "true"
    assert defaults["control_status_topic"] == "/robot/control/status"
    assert defaults["enable_chassis"] == "true"
    assert defaults["enable_lift"] == "true"
    assert defaults["has_gripper"] == "true"
    assert defaults["has_head"] == "true"
    assert defaults["release_motion_mode"] == "false"
    assert defaults["left_reset_joint_position"] == ""
    assert defaults["right_reset_joint_position"] == ""
    assert defaults["waist_reset_joint_position"] == ""
    assert defaults["head_reset_joint_position"] == ""
    assert defaults["stale_timeout_s"] == "0.3"
    assert defaults["lift_joint_name"] == "lift_joint"
    assert defaults["lift_max_position"] == "0.42"
    assert defaults["lift_target_lead_limit"] == "0.10"

    groups = [
        entity for entity in desc.entities if isinstance(entity, GroupAction)
    ]
    assert len(groups) == 1 and groups[0].scoped is True
    driver_inc = groups[0].actions[0]
    assert isinstance(driver_inc, IncludeLaunchDescription)
    assert driver_inc.condition.evaluate(_Context(defaults))
    assert not driver_inc.condition.evaluate(
        _Context(defaults, start_driver="false")
    )
    reset_ctx = _Context(
        defaults,
        left_reset_joint_position="[0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.4]",
        right_reset_joint_position="[0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.4]",
        waist_reset_joint_position="[0.05, 0.0]",
        head_reset_joint_position="[0.0, -0.1]",
    )
    driver_forwarded = {
        name: value.perform(reset_ctx)
        for name, value in driver_inc.launch_arguments
    }
    assert (
        driver_forwarded["left_reset_joint_position"]
        == reset_ctx["left_reset_joint_position"]
    )
    assert (
        driver_forwarded["right_reset_joint_position"]
        == reset_ctx["right_reset_joint_position"]
    )
    assert driver_forwarded["waist_reset_joint_position"] == "[0.05, 0.0]"
    assert driver_forwarded["head_reset_joint_position"] == "[0.0, -0.1]"

    nodes = {
        entity.kwargs["executable"]: entity
        for entity in desc.entities
        if isinstance(entity, Node)
    }
    assert set(nodes) == {
        "pico_bridge",
        "g1d_pico_vr_teleop",
        "g1d_chassis_pico_vr_teleop",
        "g1d_lift_pico_vr_teleop",
        "control_manager_node",
    }

    arm_node = nodes["g1d_pico_vr_teleop"]
    assert arm_node.kwargs["remappings"][1:] == [
        ("/robot/left/joint_cmd", "/g1d_teleop/joint_left"),
        ("/robot/right/joint_cmd", "/g1d_teleop/joint_right"),
    ]
    ctx = _Context(defaults, control_manager_config_file="/tmp/cm.json")
    arm_params = arm_node.kwargs["parameters"][0]
    assert arm_params["stale_timeout_s"].value.perform(ctx) == "0.3"
    lift_params = nodes["g1d_lift_pico_vr_teleop"].kwargs["parameters"][0]
    assert lift_params["joint_name"].perform(ctx) == "lift_joint"
    assert lift_params["axis_y_sign"] == 1.0
    assert lift_params["max_position"].value.perform(ctx) == "0.42"
    assert lift_params["target_lead_limit"].value.perform(ctx) == "0.10"
    custom_ctx = _Context(
        defaults,
        control_manager_config_file="/tmp/cm.json",
        lift_target_lead_limit="0.12",
    )
    assert lift_params["target_lead_limit"].value.perform(custom_ctx) == "0.12"
    assert (
        not nodes["g1d_chassis_pico_vr_teleop"]
        .kwargs["condition"]
        .evaluate(_Context(defaults, enable_chassis="false"))
    )
    assert (
        not nodes["g1d_lift_pico_vr_teleop"]
        .kwargs["condition"]
        .evaluate(_Context(defaults, enable_lift="false"))
    )
    assert (
        nodes["control_manager_node"]
        .kwargs["condition"]
        .evaluate(_Context(defaults))
    )
    assert (
        not nodes["control_manager_node"]
        .kwargs["condition"]
        .evaluate(_Context(defaults, start_control_manager="false"))
    )
    status_ctx = _Context(
        defaults,
        control_manager_config_file="/tmp/cm.json",
        control_status_topic="/custom/control/status",
    )
    for exe in (
        "g1d_pico_vr_teleop",
        "g1d_chassis_pico_vr_teleop",
        "g1d_lift_pico_vr_teleop",
    ):
        assert (
            nodes[exe]
            .kwargs["parameters"][0]["control_status_topic"]
            .perform(status_ctx)
            == "/custom/control/status"
        )


def test_g1d_plus_mode_matches_trigger_to_dex1_gripper_and_publishes_8dof(
    monkeypatch,
):
    monkeypatch.setattr(
        teleop_stubs._IkOptimizer, "next_solution", [0.1] * 7, raising=False
    )
    node = _make_node(monkeypatch, has_gripper=True)
    for side in ("left", "right"):
        node._joint_state_callback(
            side,
            ros_stubs._JointState(
                name=[*G1D_ARM_JOINT_NAMES[side], f"{side}_gripper_joint"],
                position=[0.0] * 7 + [5.4],
            ),
        )
        node._ee_pose_callback(
            side,
            types.SimpleNamespace(
                header=types.SimpleNamespace(frame_id="torso_link"),
                pose=teleop_stubs._make_pose(x=0.3),
            ),
        )

    # Trigger pressed (1.0 -> 0.0 rad) does not match open gripper (5.4 rad).
    vr_mismatch = teleop_stubs._VRState(
        left_controller=_controller(gripper=1.0, trigger=1.0),
        right_controller=_controller(gripper=0.0, trigger=0.0),
    )
    node._vr_state_callback(vr_mismatch)
    assert node._arm_state["left"] == ArmEngageState.WAITING_FOR_MATCH
    node._control_callback()
    assert node.command_publishers["left"].messages == []

    # Releasing trigger (0.0 -> 5.4 rad) satisfies match and engages 8-DoF.
    vr_matched = teleop_stubs._VRState(
        left_controller=_controller(gripper=1.0, trigger=0.0),
        right_controller=_controller(gripper=0.0, trigger=0.0),
    )
    node._vr_state_callback(vr_matched)
    assert node._arm_state["left"] == ArmEngageState.ACTIVE

    # Pressing trigger halfway maps linearly to 2.7 rad.
    vr_half = teleop_stubs._VRState(
        left_controller=_controller(gripper=1.0, trigger=0.5),
        right_controller=_controller(gripper=0.0, trigger=0.0),
    )
    node._vr_state_callback(vr_half)
    node._control_callback()
    cmd = node.command_publishers["left"].messages[-1]
    assert cmd.name == [*G1D_ARM_JOINT_NAMES["left"], "left_gripper_joint"]
    assert len(cmd.position) == 8
    assert cmd.position[7] == pytest.approx(2.7)


def test_g1d_flange_only_mode_engages_7dof_and_resets_cleanly(monkeypatch):
    monkeypatch.setattr(
        teleop_stubs._IkOptimizer, "next_solution", [0.2] * 7, raising=False
    )
    node = _make_node(monkeypatch, has_gripper=False)
    fut = Future()
    node.reset_client = types.SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _: fut,
    )
    for side in ("left", "right"):
        node._joint_state_callback(
            side,
            ros_stubs._JointState(
                name=list(G1D_ARM_JOINT_NAMES[side]),
                position=[0.0] * 7,
            ),
        )
        node._ee_pose_callback(
            side,
            types.SimpleNamespace(
                header=types.SimpleNamespace(frame_id="torso_link"),
                pose=teleop_stubs._make_pose(x=0.3),
            ),
        )

    vr_active = teleop_stubs._VRState(
        left_controller=_controller(gripper=1.0, trigger=1.0),
        right_controller=_controller(gripper=0.0, trigger=0.0),
    )
    node._vr_state_callback(vr_active)
    assert node._arm_state["left"] == ArmEngageState.ACTIVE
    node._control_callback()
    cmd = node.command_publishers["left"].messages[-1]
    assert cmd.name == G1D_ARM_JOINT_NAMES["left"]
    assert len(cmd.position) == 7

    # Reset gesture clears active sessions and requires release to re-arm.
    node.teleops["left"].control_state.reset_intent.should_reset = lambda _: (
        True
    )
    node._vr_state_callback(vr_active)
    node.teleops["left"].control_state.reset_intent.should_reset = lambda _: (
        False
    )
    assert node._arm_state["left"] == ArmEngageState.ARM_RESETTING
    fut.set_result(types.SimpleNamespace(success=True, message="ok"))
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE
    assert node.teleops["left"].control_state.rearm_required


def test_nan_trigger_and_tracking_loss_do_not_bypass_match_or_keep_stale_pose(
    monkeypatch,
):
    monkeypatch.setattr(
        teleop_stubs._IkOptimizer, "next_solution", [0.1] * 7, raising=False
    )
    node = _make_node(monkeypatch, has_gripper=True)
    for side in ("left", "right"):
        node._joint_state_callback(
            side,
            ros_stubs._JointState(
                name=[*G1D_ARM_JOINT_NAMES[side], f"{side}_gripper_joint"],
                position=[0.0] * 7 + [5.4],
            ),
        )
        node._ee_pose_callback(
            side,
            types.SimpleNamespace(
                header=types.SimpleNamespace(frame_id="torso_link"),
                pose=teleop_stubs._make_pose(x=0.3),
            ),
        )

    # NaN trigger in WAITING_FOR_MATCH must never bypass the match gate.
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=1.0, trigger=1.0),
            right_controller=_controller(gripper=0.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.WAITING_FOR_MATCH

    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=1.0, trigger=math.nan),
            right_controller=_controller(gripper=0.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.WAITING_FOR_MATCH

    # Match properly and engage ACTIVE.
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=1.0, trigger=0.0),
            right_controller=_controller(gripper=0.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.ACTIVE

    # Controller tracking loss (status=0) must invalidate the active session
    # and require grip release before re-arming.
    lost_ctrl = teleop_stubs._Controller(
        status=0, pose=teleop_stubs._make_pose(x=9.0), gripper=1.0
    )
    lost_ctrl.trigger = 0.0
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=lost_ctrl,
            right_controller=_controller(gripper=0.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE
    assert not node.teleops["left"].control_state.is_active
    assert node.teleops["left"].control_state.rearm_required
    assert node.teleops["left"].control_state.reset_intent.reset_calls >= 1

    # Holding grip across dropout must stay DEACTIVE until grip is released.
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=1.0, trigger=0.0),
            right_controller=_controller(gripper=0.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE


def test_stale_inputs_zero_quaternions_and_corrupt_joints_fail_closed(
    monkeypatch,
):
    monkeypatch.setattr(
        teleop_stubs._IkOptimizer, "next_solution", [0.1] * 7, raising=False
    )
    clock = _FakeClock(10.0)
    node = _make_node(
        monkeypatch, has_gripper=False, clock=clock, stale_timeout_s=0.3
    )

    def seed_feedback():
        for side in ("left", "right"):
            node._joint_state_callback(
                side,
                ros_stubs._JointState(
                    name=list(G1D_ARM_JOINT_NAMES[side]),
                    position=[0.0] * 7,
                ),
            )
            node._ee_pose_callback(
                side,
                types.SimpleNamespace(
                    header=types.SimpleNamespace(frame_id="torso_link"),
                    pose=teleop_stubs._make_pose(x=0.3),
                ),
            )

    seed_feedback()
    vr_active = teleop_stubs._VRState(
        left_controller=_controller(gripper=1.0),
        right_controller=_controller(gripper=0.0),
    )
    node._vr_state_callback(vr_active)
    assert node._arm_state["left"] == ArmEngageState.ACTIVE
    node._control_callback()
    assert len(node.command_publishers["left"].messages) == 1

    # 1. Stale VRState beyond stale_timeout_s stops command output and requires
    # release before re-arming.
    clock.now_s = 10.35
    seed_feedback()
    node._control_callback()
    assert len(node.command_publishers["left"].messages) == 1
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE
    assert node.teleops["left"].control_state.rearm_required

    # Release and re-engage cleanly.
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=0.0),
            right_controller=_controller(gripper=0.0),
        )
    )
    node._vr_state_callback(vr_active)
    assert node._arm_state["left"] == ArmEngageState.ACTIVE

    # 2. Zero-norm controller quaternion is rejected and disengages the arm.
    zero_quat_pose = teleop_stubs._make_pose(qx=0.0, qy=0.0, qz=0.0, qw=0.0)
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=1.0, pose=zero_quat_pose),
            right_controller=_controller(gripper=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE
    assert node.teleops["left"].control_state.rearm_required

    # Re-engage and verify corrupt JointState clears active session.
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=0.0),
            right_controller=_controller(gripper=0.0),
        )
    )
    node._vr_state_callback(vr_active)
    assert node._arm_state["left"] == ArmEngageState.ACTIVE
    node._joint_state_callback(
        "left",
        ros_stubs._JointState(
            name=list(G1D_ARM_JOINT_NAMES["left"]),
            position=[math.nan] * 7,
        ),
    )
    assert node.current_joint_positions["left"] is None
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE
    assert node.teleops["left"].control_state.rearm_required


def test_keyboard_activation_side_selection_timeout_and_manager_reset_sync(
    monkeypatch,
):
    monkeypatch.setattr(
        teleop_stubs._IkOptimizer, "next_solution", [0.15] * 7, raising=False
    )
    clock = _FakeClock(20.0)
    node = _make_node(
        monkeypatch,
        has_gripper=True,
        operator_input_source="keyboard",
        keyboard_control_side="left",
        use_real_intents=True,
        clock=clock,
    )
    fut = Future()
    reset_calls = []
    node.reset_client = types.SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda req: (reset_calls.append(req), fut)[1],
    )

    def refresh_inputs():
        for side in ("left", "right"):
            node._joint_state_callback(
                side,
                ros_stubs._JointState(
                    name=[*G1D_ARM_JOINT_NAMES[side], f"{side}_gripper_joint"],
                    position=[0.0] * 7 + [5.4],
                ),
            )
            node._ee_pose_callback(
                side,
                types.SimpleNamespace(
                    header=types.SimpleNamespace(frame_id="torso_link"),
                    pose=teleop_stubs._make_pose(x=0.3),
                ),
            )

    refresh_inputs()

    # Activate via keyboard topic; only the configured 'left' side engages,
    # and it still gates on Dex1 trigger match before entering ACTIVE.
    node._on_keyboard_activation(
        TeleopActivationState(
            header=types.SimpleNamespace(),
            state=TeleopActivationState.INACTIVE,
            transition_id=0,
        )
    )
    node._on_keyboard_activation(
        TeleopActivationState(
            header=types.SimpleNamespace(),
            state=TeleopActivationState.ACTIVE,
            transition_id=1,
        )
    )
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=0.0, trigger=1.0),
            right_controller=_controller(gripper=1.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.WAITING_FOR_MATCH
    assert node._arm_state["right"] == ArmEngageState.DEACTIVE

    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=0.0, trigger=0.0),
            right_controller=_controller(gripper=1.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.ACTIVE
    assert node._arm_state["right"] == ArmEngageState.DEACTIVE

    # Keyboard heartbeat timeout disengages on timer tick even if VR & robot
    # feedback remain fresh.
    clock.now_s = 20.25
    refresh_inputs()
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=0.0, trigger=0.0),
            right_controller=_controller(gripper=1.0, trigger=0.0),
        )
    )
    node._control_callback()
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE
    assert node.command_publishers["left"].messages == []

    # Re-arm keyboard and verify Control Manager RESETTING -> STOP clears it.
    node._on_keyboard_activation(
        TeleopActivationState(
            header=types.SimpleNamespace(),
            state=TeleopActivationState.INACTIVE,
            transition_id=2,
        )
    )
    node._on_keyboard_activation(
        TeleopActivationState(
            header=types.SimpleNamespace(),
            state=TeleopActivationState.ACTIVE,
            transition_id=3,
        )
    )
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=0.0, trigger=0.0),
            right_controller=_controller(gripper=1.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.WAITING_FOR_MATCH
    node._vr_state_callback(
        teleop_stubs._VRState(
            left_controller=_controller(gripper=0.0, trigger=0.0),
            right_controller=_controller(gripper=1.0, trigger=0.0),
        )
    )
    assert node._arm_state["left"] == ArmEngageState.ACTIVE

    node._on_control_status(types.SimpleNamespace(data=ControlMode.RESETTING))
    assert node._arm_state["left"] == ArmEngageState.ARM_RESETTING
    node._on_control_status(types.SimpleNamespace(data=ControlMode.STOP))
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE
    assert node.teleops["left"].control_state.rearm_required

    # Keyboard reset publishes aggregate reset and requires re-arm.
    node._on_keyboard_reset(ros_stubs._Empty())
    assert len(reset_calls) == 1
    assert node._arm_state["left"] == ArmEngageState.ARM_RESETTING
    fut.set_result(types.SimpleNamespace(success=True, message="ok"))
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE


def test_g1d_chassis_and_lift_nodes_use_g1d_names_defaults_and_logs():
    from pico_vr_test_helpers import (
        JointState as StubJointState,
        load_node_module,
        vr_state,
    )

    chassis = load_node_module(
        "chassis", robot="g1d"
    ).G1dChassisPicoVRTeleOpNode()
    assert chassis.node_name == "g1d_chassis_pico_vr_teleop"
    assert chassis.publishers[0].topic == "/g1d_teleop/cmd_vel"
    init_log = chassis.logger.info.call_args_list[0].args[0]
    assert "G1-D chassis Pico VR teleop initialized" in init_log
    assert "hexfellow" not in init_log.lower()

    chassis._on_vr_state(vr_state(axis_click=True))
    chassis.time_s += chassis.toggle_hold_time_s
    chassis._on_vr_state(vr_state(axis_click=True))
    assert chassis.control_active
    active_log = chassis.logger.info.call_args_list[-1].args[0]
    assert active_log == "G1-D chassis control activated."

    lift = load_node_module("lift", robot="g1d").G1dLiftPicoVRTeleOpNode()
    assert lift.node_name == "g1d_lift_pico_vr_teleop"
    assert lift.publishers[0].topic == "/g1d_teleop/lift_joint_cmd"
    assert lift.joint_name == "lift_joint"
    assert lift.max_position == pytest.approx(0.42)
    assert lift.target_lead_limit == pytest.approx(0.10)
    assert lift.axis_y_sign == pytest.approx(1.0)
    lift_init_log = lift.logger.info.call_args_list[0].args[0]
    assert "G1-D lift Pico VR teleop initialized" in lift_init_log
    assert "hexfellow" not in lift_init_log.lower()

    lift._on_state(StubJointState(name=["lift_joint"], position=[0.10]))
    lift._on_vr_state(vr_state(axis_y=1.0))
    lift.time_s += 0.1
    lift._publish_joint_cmd()
    assert lift.publishers[0].messages[-1].name == ["lift_joint"]
    assert lift.publishers[0].messages[-1].position == pytest.approx([0.108])
    for _ in range(20):
        lift._on_state(StubJointState(name=["lift_joint"], position=[0.10]))
        lift._on_vr_state(vr_state(axis_y=1.0))
        lift.time_s += 0.1
        lift._publish_joint_cmd()
    assert lift.target_position == pytest.approx(0.20)


@pytest.mark.parametrize(
    "overrides,match",
    [
        ({"teleop_frequency_hz": 0.0}, "teleop_frequency_hz"),
        ({"stale_timeout_s": 0.0}, "stale_timeout_s"),
        ({"translation_scale_factor": -1.0}, "translation_scale_factor"),
        ({"pose_low_pass_alpha": 0.0}, "pose_low_pass_alpha"),
        ({"pose_low_pass_alpha": 1.2}, "pose_low_pass_alpha"),
        ({"gripper_open_position": 0.0}, "gripper_open_position"),
        ({"match_tolerance": 0.0}, "match_tolerance"),
        ({"operator_input_source": "gamepad"}, "operator_input_source"),
        ({"keyboard_control_side": "none"}, "keyboard_control_side"),
        ({"control_status_topic": " "}, "control_status_topic"),
        ({"left_arm_joint_names": ["j1"]}, "left_arm_joint_names"),
        (
            {"left_gripper_joint_name": "left_shoulder_pitch_joint"},
            "left_gripper_joint_name",
        ),
    ],
)
def test_g1d_pico_node_rejects_invalid_parameters(
    monkeypatch, overrides, match
):
    node_globals = G1dPicoVRTeleOpNode.__init__.__globals__
    monkeypatch.setitem(
        node_globals,
        "os",
        types.SimpleNamespace(
            path=types.SimpleNamespace(isfile=lambda _: True)
        ),
    )

    def make_teleop(**kwargs):
        side = kwargs["source_type"]
        teleop = teleop_stubs.VRTeleOp(
            source_type=side,
            urdf_path="g1d.urdf",
            base_link_name="torso_link",
            ee_link_name=f"{side}_wrist_yaw_link",
            trigger_intent=teleop_stubs._LongPressIntent(side),
            reset_intent=teleop_stubs._ResetIntent(side),
        )
        teleop.ik_solver.get_joint_names = lambda s=side: list(
            G1D_ARM_JOINT_NAMES[s]
        )
        return teleop

    monkeypatch.setitem(node_globals, "VRTeleOp", make_teleop)
    params = {"urdf_path": "g1d.urdf", "has_gripper": True, **overrides}
    with pytest.raises(ValueError, match=match):
        G1dPicoVRTeleOpNode(
            parameter_overrides=[
                types.SimpleNamespace(name=k, value=v)
                for k, v in params.items()
            ]
        )


def test_g1d_pico_rejects_wrong_ee_frame_invalid_ee_pose_and_teardown_reset(
    monkeypatch,
):
    monkeypatch.setattr(
        teleop_stubs._IkOptimizer, "next_solution", [0.1] * 7, raising=False
    )
    node = _make_node(monkeypatch, has_gripper=False)
    fut = Future()
    node.reset_client = types.SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _: fut,
    )

    # Incomplete joint state warns (throttled) and leaves arm unseeded.
    node._joint_state_callback(
        "left",
        ros_stubs._JointState(name=["left_elbow_joint"], position=[0.0]),
    )
    assert node.current_joint_positions["left"] is None

    # Wrong EE frame is ignored without seeding baseline pose.
    node._ee_pose_callback(
        "left",
        types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="wrong_frame"),
            pose=teleop_stubs._make_pose(x=0.4),
        ),
    )
    assert node.teleops["left"].control_state.current_ee_pose is None

    # Zero-norm EE pose quaternion is rejected and does not seed baseline.
    node._ee_pose_callback(
        "left",
        types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="torso_link"),
            pose=teleop_stubs._make_pose(qx=0.0, qy=0.0, qz=0.0, qw=0.0),
        ),
    )
    assert node.teleops["left"].control_state.current_ee_pose is None

    # Reset service unavailable returns cleanly to DEACTIVE.
    node.reset_client = types.SimpleNamespace(
        service_is_ready=lambda: False,
        call_async=lambda _: fut,
    )
    node._request_reset()
    assert node._arm_state["left"] == ArmEngageState.DEACTIVE
    assert node.reset_future is None

    # Pending reset callback after destroy_node is ignored safely.
    node.reset_client = types.SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _: fut,
    )
    node._request_reset()
    assert node.reset_future is fut
    node.destroy_node()
    fut.set_result(types.SimpleNamespace(success=False, message="late"))
    assert node._destroying is True

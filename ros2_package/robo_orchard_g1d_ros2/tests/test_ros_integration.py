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

"""End-to-end loopback tests for g1d_driver_node against g1d_fake_robot."""

import os
import signal
import subprocess
import time

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import (
    Parameter as ParameterMsg,
    ParameterType,
    ParameterValue,
)
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


@pytest.fixture
def runtime(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros-log"))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    context = Context()
    rclpy.init(context=context, domain_id=178)
    node = rclpy.create_node("g1d_integration_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    processes = []
    logs = []

    def start(kind, *arguments):
        log = (tmp_path / f"{kind}-{len(processes)}.log").open("w+")
        executable = os.environ[f"G1D_{kind.upper()}"]
        env = dict(os.environ, ROS_DOMAIN_ID="178", ROS_LOCALHOST_ONLY="1")
        proc = subprocess.Popen(
            [executable, *arguments],
            stdout=log,
            stderr=subprocess.STDOUT,
            env=env,
        )
        proc.g1d_log = log
        processes.append(proc)
        logs.append(log)
        return proc

    def spin_until(predicate, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        for log in logs:
            log.flush()
            log.seek(0)
            node.get_logger().error(log.read())
        pytest.fail("timed out waiting for ROS/SDK condition")

    def driver(
        auto_enable_side="both",
        enabled_side="both",
        *extra_params,
    ):
        args = [
            "--ros-args",
            "-p",
            "interface:=lo",
            "-p",
            "sdk_domain_id:=177",
            "-p",
            f"auto_enable_side:={auto_enable_side}",
            "-p",
            f"enabled_side:={enabled_side}",
            "-p",
            "left_ee_frame:=left_dex1_base_link",
            "-p",
            "right_ee_frame:=right_dex1_base_link",
            "-p",
            f"robot_description_file:={os.environ['G1D_TEST_URDF']}",
        ]
        for param in extra_params:
            args.extend(["-p", param])
        return start("driver", *args)

    try:
        yield node, start, driver, spin_until
    finally:
        for proc in reversed(processes):
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=3)
        for log in logs:
            log.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def status_values(messages):
    if not messages:
        return {}
    return {v.key: v.value for v in messages[-1].status[0].values}


def test_unified_driver_feedback_and_control(runtime):
    node, start, driver, wait = runtime
    left_states, waist_states, head_states = [], [], []
    lift_states, odoms, poses, statuses, transforms = [], [], [], [], []

    node.create_subscription(
        JointState, "/robot/left/joint_state", left_states.append, 10
    )
    node.create_subscription(
        JointState, "/robot/waist/joint_state", waist_states.append, 10
    )
    node.create_subscription(
        JointState, "/robot/head/joint_state", head_states.append, 10
    )
    node.create_subscription(
        JointState, "/lift/motor_states", lift_states.append, 10
    )
    node.create_subscription(Odometry, "/chassis/odom", odoms.append, 10)
    node.create_subscription(
        PoseStamped, "/robot/left/ee_pose", poses.append, 10
    )
    node.create_subscription(
        DiagnosticArray, "/robot/g1d/status", statuses.append, 10
    )
    node.create_subscription(TFMessage, "/tf", transforms.append, 100)

    arm_pub = node.create_publisher(JointState, "/robot/left/joint_cmd", 1)
    lift_pub = node.create_publisher(JointState, "/lift/joint_cmd", 1)
    vel_pub = node.create_publisher(Twist, "/chassis/cmd_vel", 1)

    start("fake", "--seconds", "30")
    proc = driver()

    wait(
        lambda: (
            status_values(statuses).get("left_phase") == "HOLD"
            and status_values(statuses).get("right_phase") == "HOLD"
            and left_states
            and waist_states
            and head_states
            and lift_states
            and odoms
            and poses
            and transforms
        )
    )

    assert status_values(statuses)["waist_phase"] == "DISABLED"
    assert status_values(statuses)["head_phase"] == "DISABLED"
    assert waist_states[-1].name == ["waist_yaw_joint", "waist_pitch_joint"]
    assert waist_states[-1].position == pytest.approx([0.05, 0.08], abs=0.01)
    assert lift_states[-1].name == ["lift_joint"]
    assert lift_states[-1].position == pytest.approx([0.12], abs=0.01)

    # Command left arm, lift height, and chassis velocity simultaneously.
    arm_cmd = JointState()
    arm_cmd.name = list(left_states[-1].name)
    arm_cmd.position = list(left_states[-1].position)
    initial_q0 = arm_cmd.position[0]
    arm_cmd.position[0] += 0.1

    lift_cmd = JointState()
    lift_cmd.name = ["lift_joint"]
    lift_cmd.position = [0.22]

    vel_cmd = Twist()
    vel_cmd.linear.x = 0.25

    timer = node.create_timer(
        0.02,
        lambda: (
            arm_pub.publish(arm_cmd),
            lift_pub.publish(lift_cmd),
            vel_pub.publish(vel_cmd),
        ),
    )
    wait(
        lambda: (
            left_states[-1].position[0] > initial_q0 + 0.06
            and lift_states[-1].position[0] > 0.15
            and odoms[-1].twist.twist.linear.x == pytest.approx(0.25, abs=0.02)
        )
    )

    timer.cancel()
    wait(
        lambda: (
            status_values(statuses).get("left_phase") == "HOLD"
            and odoms[-1].twist.twist.linear.x == pytest.approx(0.0, abs=0.01)
        )
    )

    # Enable waist on demand and verify hold.
    waist_client = node.create_client(Trigger, "/robot/waist/enable_ctrl")
    assert waist_client.wait_for_service(timeout_sec=2.0)
    fut = waist_client.call_async(Trigger.Request())
    wait(fut.done)
    assert fut.result().success
    wait(lambda: status_values(statuses).get("waist_phase") == "HOLD")

    proc.send_signal(signal.SIGTERM)
    wait(lambda: proc.poll() is not None)
    assert proc.returncode == 0


def test_g1d_profile_without_head_or_gripper_and_motion_mode_release(runtime):
    node, start, driver, wait = runtime
    left_states, head_states, statuses = [], [], []
    node.create_subscription(
        JointState, "/robot/left/joint_state", left_states.append, 10
    )
    node.create_subscription(
        JointState, "/robot/head/joint_state", head_states.append, 10
    )
    node.create_subscription(
        DiagnosticArray, "/robot/g1d/status", statuses.append, 10
    )

    start(
        "fake",
        "--seconds",
        "20",
        "--motion-mode",
        "--g1d-no-head-no-gripper",
    )
    cfg_path = os.path.join(
        os.path.dirname(os.path.dirname(__file__)), "config", "g1d_driver.yaml"
    )
    proc = start(
        "driver",
        "--ros-args",
        "--params-file",
        cfg_path,
        "-p",
        "interface:=lo",
        "-p",
        "sdk_domain_id:=177",
        "-p",
        "left_ee_frame:=left_dex1_base_link",
        "-p",
        "right_ee_frame:=right_dex1_base_link",
        "-p",
        f"robot_description_file:={os.environ['G1D_TEST_URDF']}",
        "-p",
        "has_gripper:=false",
        "-p",
        "has_head:=false",
        "-p",
        "release_motion_mode:=true",
    )
    wait(
        lambda: (
            status_values(statuses).get("left_phase") == "HOLD"
            and status_values(statuses).get("right_phase") == "HOLD"
            and left_states
        ),
        timeout=14.0,
    )
    assert len(left_states[-1].name) == 7
    assert len(left_states[-1].position) == 7
    assert "left_gripper_joint" not in left_states[-1].name
    assert not head_states
    assert "head_phase" not in status_values(statuses)
    head_client = node.create_client(Trigger, "/robot/head/enable_ctrl")
    assert not head_client.wait_for_service(timeout_sec=0.3)

    param_client = node.create_client(
        SetParametersAtomically, "/g1d_driver/set_parameters_atomically"
    )
    assert param_client.wait_for_service(timeout_sec=2.0)
    head_param_req = SetParametersAtomically.Request(
        parameters=[
            ParameterMsg(
                name="head_reset_joint_position",
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    double_array_value=[0.0, 0.0],
                ),
            )
        ]
    )
    head_param_fut = param_client.call_async(head_param_req)
    wait(head_param_fut.done)
    assert not head_param_fut.result().result.successful
    assert "has_head=false" in head_param_fut.result().result.reason

    proc.send_signal(signal.SIGTERM)
    wait(lambda: proc.poll() is not None)
    assert proc.returncode == 0


@pytest.mark.parametrize(
    "fault_option", ["--stop-after", "--corrupt-after", "--error-after"]
)
def test_feedback_faults_latch_and_stop_motion(runtime, fault_option):
    node, start, driver, wait = runtime
    statuses = []
    node.create_subscription(
        DiagnosticArray, "/robot/g1d/status", statuses.append, 10
    )
    start("fake", "--seconds", "18", fault_option, "5")
    proc = driver(auto_enable_side="left", enabled_side="left")
    wait(lambda: status_values(statuses).get("left_phase") == "HOLD")
    wait(lambda: status_values(statuses).get("left_phase") == "FAULT")
    assert statuses[-1].status[0].level == b"\x02"
    client = node.create_client(Trigger, "/robot/left/enable_ctrl")
    assert client.wait_for_service(timeout_sec=2.0)
    result = client.call_async(Trigger.Request())
    wait(result.done)
    assert not result.result().success
    assert proc.poll() is None


def test_foreign_writer_refuses_startup(runtime):
    _, start, driver, wait = runtime
    start("fake", "--foreign", "--seconds", "10")
    proc = driver()
    wait(lambda: proc.poll() is not None)
    proc.g1d_log.flush()
    proc.g1d_log.seek(0)
    output = proc.g1d_log.read()
    assert proc.returncode == 1, f"rc={proc.returncode} log:\n{output}"
    assert "foreign rt/lowcmd" in output


def test_reset_ctrl_smoothly_reaches_configured_postures(runtime):
    node, start, driver, wait = runtime
    left_states, waist_states, head_states, statuses = [], [], [], []
    node.create_subscription(
        JointState, "/robot/left/joint_state", left_states.append, 10
    )
    node.create_subscription(
        JointState, "/robot/waist/joint_state", waist_states.append, 10
    )
    node.create_subscription(
        JointState, "/robot/head/joint_state", head_states.append, 10
    )
    node.create_subscription(
        DiagnosticArray, "/robot/g1d/status", statuses.append, 10
    )

    start("fake", "--seconds", "30")
    proc = driver(
        "left",
        "left",
        "auto_enable_waist:=true",
        "auto_enable_head:=true",
        "ramp_seconds:=0.3",
        "left_reset_joint_position:=[0.1, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0, 5.4]",
        "waist_reset_joint_position:=[0.0, 0.0]",
        "head_reset_joint_position:=[0.33, 0.0]",
    )

    wait(
        lambda: (
            status_values(statuses).get("left_phase") == "HOLD"
            and status_values(statuses).get("waist_phase") == "HOLD"
            and status_values(statuses).get("head_phase") == "HOLD"
            and left_states
            and waist_states
            and head_states
        )
    )

    # Stream conflicting arm commands during reset_ctrl to check suppression.
    conflict_cmd = JointState()
    conflict_cmd.name = list(left_states[-1].name)
    conflict_cmd.position = [-0.25, 0.2, -0.2, 0.4, -0.1, 0.1, 0.0, 5.4]
    arm_pub = node.create_publisher(JointState, "/robot/left/joint_cmd", 1)

    left_reset = node.create_client(Trigger, "/robot/left/reset_ctrl")
    waist_reset = node.create_client(Trigger, "/robot/waist/reset_ctrl")
    head_reset = node.create_client(Trigger, "/robot/head/reset_ctrl")
    assert left_reset.wait_for_service(timeout_sec=2.0)
    assert waist_reset.wait_for_service(timeout_sec=2.0)
    assert head_reset.wait_for_service(timeout_sec=2.0)

    timer = node.create_timer(0.02, lambda: arm_pub.publish(conflict_cmd))
    left_fut = left_reset.call_async(Trigger.Request())
    waist_fut = waist_reset.call_async(Trigger.Request())
    head_fut = head_reset.call_async(Trigger.Request())

    wait(
        lambda: left_fut.done() and waist_fut.done() and head_fut.done(),
        timeout=12.0,
    )

    assert left_fut.result().success, left_fut.result().message
    assert waist_fut.result().success, waist_fut.result().message
    assert head_fut.result().success, head_fut.result().message

    # Stop conflicting commands and reset left arm once more to verify HOLD.
    timer.cancel()
    left_fut2 = left_reset.call_async(Trigger.Request())
    wait(left_fut2.done, timeout=8.0)
    assert left_fut2.result().success, left_fut2.result().message

    wait(
        lambda: (
            status_values(statuses).get("left_phase") == "HOLD"
            and status_values(statuses).get("waist_phase") == "HOLD"
            and status_values(statuses).get("head_phase") == "HOLD"
            and left_states[-1].position[:7]
            == pytest.approx([0.1, 0.0, 0.0, 0.2, 0.0, 0.0, 0.0], abs=0.04)
            and waist_states[-1].position
            == pytest.approx([0.0, 0.0], abs=0.04)
            and head_states[-1].position
            == pytest.approx([0.33, 0.0], abs=0.04)
        ),
        timeout=2.0,
    )

    proc.send_signal(signal.SIGTERM)
    wait(lambda: proc.poll() is not None)
    assert proc.returncode == 0


def _double_array_param(name: str, values: list[float]) -> ParameterMsg:
    return ParameterMsg(
        name=name,
        value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE_ARRAY,
            double_array_value=values,
        ),
    )


def test_dynamic_reset_joint_position_updates_and_busy_guard(runtime):
    node, start, driver, wait = runtime
    left_states, waist_states, head_states, statuses = [], [], [], []
    node.create_subscription(
        JointState, "/robot/left/joint_state", left_states.append, 10
    )
    node.create_subscription(
        JointState, "/robot/waist/joint_state", waist_states.append, 10
    )
    node.create_subscription(
        JointState, "/robot/head/joint_state", head_states.append, 10
    )
    node.create_subscription(
        DiagnosticArray, "/robot/g1d/status", statuses.append, 10
    )

    start("fake", "--seconds", "35")
    proc = driver(
        "left",
        "left",
        "auto_enable_waist:=true",
        "auto_enable_head:=true",
        "ramp_seconds:=0.3",
        "align_velocity_rad_s:=0.35",
    )

    wait(
        lambda: (
            status_values(statuses).get("left_phase") == "HOLD"
            and status_values(statuses).get("waist_phase") == "HOLD"
            and status_values(statuses).get("head_phase") == "HOLD"
            and left_states
            and waist_states
            and head_states
        )
    )

    param_client = node.create_client(
        SetParametersAtomically, "/g1d_driver/set_parameters_atomically"
    )
    left_reset = node.create_client(Trigger, "/robot/left/reset_ctrl")
    waist_reset = node.create_client(Trigger, "/robot/waist/reset_ctrl")
    head_reset = node.create_client(Trigger, "/robot/head/reset_ctrl")
    assert param_client.wait_for_service(timeout_sec=2.0)
    assert left_reset.wait_for_service(timeout_sec=2.0)
    assert waist_reset.wait_for_service(timeout_sec=2.0)
    assert head_reset.wait_for_service(timeout_sec=2.0)

    def set_params(params):
        fut = param_client.call_async(
            SetParametersAtomically.Request(parameters=params)
        )
        wait(fut.done)
        return fut.result().result

    # Reject wrong size, out-of-bounds, and startup-only parameter updates.
    assert not set_params(
        [_double_array_param("left_reset_joint_position", [0.0] * 7)]
    ).successful
    assert not set_params(
        [
            _double_array_param(
                "left_reset_joint_position", [10.0] + [0.0] * 6 + [5.4]
            )
        ]
    ).successful
    assert not set_params(
        [_double_array_param("waist_reset_joint_position", [2.0, 0.0])]
    ).successful
    assert not set_params(
        [_double_array_param("head_reset_joint_position", [0.0, 5.0])]
    ).successful
    startup_only = ParameterMsg(
        name="reset_timeout_s",
        value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=10.0
        ),
    )
    assert not set_params([startup_only]).successful

    # Dynamically update left, waist, and head reset targets without restart.
    updated_left = [0.45, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 5.4]
    updated_waist = [-0.12, 0.2]
    updated_head = [-0.2, 0.25]
    res = set_params(
        [
            _double_array_param("left_reset_joint_position", updated_left),
            _double_array_param("waist_reset_joint_position", updated_waist),
            _double_array_param("head_reset_joint_position", updated_head),
        ]
    )
    assert res.successful, res.reason

    # Start left reset (~1.3s at align_velocity_rad_s=0.35) and verify updates
    # to left_reset_joint_position are rejected while in progress.
    left_fut = left_reset.call_async(Trigger.Request())
    wait(
        lambda: (
            status_values(statuses).get("left_phase") == "FOLLOW"
            and not left_fut.done()
        ),
        timeout=2.0,
    )
    busy_res = set_params(
        [_double_array_param("left_reset_joint_position", [0.0] * 7 + [5.4])]
    )
    assert not busy_res.successful
    assert "in progress" in busy_res.reason

    waist_fut = waist_reset.call_async(Trigger.Request())
    head_fut = head_reset.call_async(Trigger.Request())
    wait(
        lambda: left_fut.done() and waist_fut.done() and head_fut.done(),
        timeout=15.0,
    )
    assert left_fut.result().success, left_fut.result().message
    assert waist_fut.result().success, waist_fut.result().message
    assert head_fut.result().success, head_fut.result().message

    wait(
        lambda: (
            left_states[-1].position[:7]
            == pytest.approx(updated_left[:7], abs=0.05)
            and waist_states[-1].position
            == pytest.approx(updated_waist, abs=0.05)
            and head_states[-1].position
            == pytest.approx(updated_head, abs=0.05)
        ),
        timeout=2.0,
    )

    proc.send_signal(signal.SIGTERM)
    wait(lambda: proc.poll() is not None)
    assert proc.returncode == 0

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
import time

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from robo_orchard_revo2_ros2.driver import (
    FakeRevo2Client,
    Revo2DeviceInfo,
    Revo2MotorStatus,
)
from robo_orchard_revo2_ros2.kinematics import (
    REVO2_JOINT_LIMITS_RAD,
    default_joint_names,
)
from robo_orchard_revo2_ros2.node import (
    DEFAULT_RESET_JOINT_POSITION,
    Revo2DriverNode,
)


@pytest.fixture(scope="module")
def rclpy_runtime():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _spin_until(executor: SingleThreadedExecutor, predicate, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


def test_revo2_driver_node_pub_sub_services_and_diagnostics(
    rclpy_runtime,
) -> None:
    driver = Revo2DriverNode(
        namespace="/robot/right_hand",
        parameter_overrides=[
            Parameter("hand_side", value="right"),
            Parameter("use_fake", value=True),
            Parameter("auto_enable", value=False),
            Parameter("poll_frequency_hz", value=100.0),
            Parameter(
                "reset_joint_position", value=[0.0, 0.5, 0.0, 0.0, 0.0, 0.0]
            ),
        ],
    )
    probe = Node("revo2_test_probe")
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    executor.add_node(probe)

    received_states: list[JointState] = []
    received_diags: list[DiagnosticArray] = []
    probe.create_subscription(
        JointState,
        "/robot/right_hand/joint_states",
        received_states.append,
        10,
    )
    probe.create_subscription(
        DiagnosticArray,
        "/robot/right_hand/status",
        received_diags.append,
        10,
    )
    cmd_pub = probe.create_publisher(
        JointState, "/robot/right_hand/joint_cmd", 10
    )
    enable_cli = probe.create_client(Trigger, "/robot/right_hand/enable_ctrl")
    disable_cli = probe.create_client(
        Trigger, "/robot/right_hand/disable_ctrl"
    )
    reset_cli = probe.create_client(Trigger, "/robot/right_hand/reset_ctrl")

    try:
        assert driver.slave_id == 127
        assert _spin_until(
            executor, lambda: bool(received_states and received_diags)
        )
        diag = received_diags[-1].status[0]
        assert diag.hardware_id == "revo2_right"
        assert diag.level == DiagnosticStatus.OK
        kv = {item.key: item.value for item in diag.values}
        assert kv["online"] == "true"
        assert kv["enabled"] == "false"
        assert kv["slave_id"] == "127"

        # Command and reset while disabled should be rejected / ignored.
        target = [limit * 0.5 for limit in REVO2_JOINT_LIMITS_RAD]
        cmd_msg = JointState(
            name=default_joint_names("right"),
            position=target,
        )
        cmd_pub.publish(cmd_msg)
        for _ in range(5):
            executor.spin_once(timeout_sec=0.02)
        assert all(p == 0.0 for p in received_states[-1].position)

        disabled_reset_fut = reset_cli.call_async(Trigger.Request())
        assert _spin_until(executor, disabled_reset_fut.done)
        assert disabled_reset_fut.result().success is False
        assert "disabled" in disabled_reset_fut.result().message.lower()
        assert all(p == 0.0 for p in received_states[-1].position)

        # Enable via service, then command and verify coalesced speed write.
        enable_fut = enable_cli.call_async(Trigger.Request())
        assert _spin_until(executor, enable_fut.done)
        assert enable_fut.result().success is True

        cmd_pub.publish(cmd_msg)
        assert _spin_until(
            executor,
            lambda: math.isclose(
                received_states[-1].position[0], target[0], abs_tol=1e-2
            ),
        )
        for got, exp in zip(received_states[-1].position, target, strict=True):
            assert math.isclose(got, exp, abs_tol=1e-2)

        # Reset service drives fingers to reset_joint_position.
        reset_fut = reset_cli.call_async(Trigger.Request())
        assert _spin_until(executor, reset_fut.done)
        assert reset_fut.result().success is True
        assert _spin_until(
            executor,
            lambda: (
                math.isclose(
                    received_states[-1].position[1], 0.5, abs_tol=1e-2
                )
                and math.isclose(
                    received_states[-1].position[0], 0.0, abs_tol=1e-2
                )
            ),
        )

        # Dynamic runtime update of reset_joint_position drives next reset.
        updated_reset = [0.2, 0.9, 0.3, 0.3, 0.3, 0.3]
        set_res = driver.set_parameters(
            [Parameter("reset_joint_position", value=updated_reset)]
        )
        assert set_res[0].successful is True
        assert driver.reset_joint_position == updated_reset

        reset_fut2 = reset_cli.call_async(Trigger.Request())
        assert _spin_until(executor, reset_fut2.done)
        assert reset_fut2.result().success is True
        assert _spin_until(
            executor,
            lambda: all(
                math.isclose(got, exp, abs_tol=1e-2)
                for got, exp in zip(
                    received_states[-1].position, updated_reset, strict=True
                )
            ),
        )

        # Disable service blocks subsequent commands.
        disable_fut = disable_cli.call_async(Trigger.Request())
        assert _spin_until(executor, disable_fut.done)
        assert disable_fut.result().success is True
        assert driver.enabled is False
    finally:
        executor.remove_node(probe)
        executor.remove_node(driver)
        probe.destroy_node()
        driver.destroy_node()


def test_revo2_reset_joint_position_validation_and_dynamic_guards(
    rclpy_runtime,
) -> None:
    default_driver = Revo2DriverNode(
        parameter_overrides=[Parameter("use_fake", value=True)]
    )
    try:
        assert default_driver.reset_joint_position == list(
            DEFAULT_RESET_JOINT_POSITION
        )
    finally:
        default_driver.destroy_node()

    invalid_startup_values = [
        [0.0] * 5,
        [0.0] * 7,
        [float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0],
        [float("inf"), 0.0, 0.0, 0.0, 0.0, 0.0],
        [-0.01, 0.0, 0.0, 0.0, 0.0, 0.0],
        [REVO2_JOINT_LIMITS_RAD[0] + 0.01, 0.0, 0.0, 0.0, 0.0, 0.0],
    ]
    for bad_value in invalid_startup_values:
        with pytest.raises(ValueError, match="reset_joint_position"):
            Revo2DriverNode(
                parameter_overrides=[
                    Parameter("use_fake", value=True),
                    Parameter("reset_joint_position", value=bad_value),
                ]
            )

    driver = Revo2DriverNode(
        client=FakeRevo2Client(),
        parameter_overrides=[
            Parameter("hand_side", value="left"),
            Parameter(
                "reset_joint_position", value=[0.1, 0.6, 0.2, 0.2, 0.2, 0.2]
            ),
        ],
    )
    try:
        baseline = list(driver.reset_joint_position)

        # Reject non-reset startup-only parameters and mixed atomic batches.
        assert (
            driver.set_parameters([Parameter("command_speed", value=500)])[
                0
            ].successful
            is False
        )
        assert (
            driver.set_parameters_atomically(
                [
                    Parameter(
                        "reset_joint_position",
                        value=[0.2, 0.5, 0.1, 0.1, 0.1, 0.1],
                    ),
                    Parameter("command_speed", value=500),
                ]
            ).successful
            is False
        )

        # Reject wrong length, non-finite, negative, out-of-range, wrong type.
        invalid_runtime_params = [
            Parameter("reset_joint_position", Parameter.Type.DOUBLE_ARRAY, []),
            Parameter("reset_joint_position", value=[0.0] * 5),
            Parameter(
                "reset_joint_position",
                value=[float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
            Parameter(
                "reset_joint_position",
                value=[-0.01, 0.0, 0.0, 0.0, 0.0, 0.0],
            ),
            Parameter(
                "reset_joint_position",
                value=[
                    0.0,
                    REVO2_JOINT_LIMITS_RAD[1] + 0.01,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                ],
            ),
            Parameter("reset_joint_position", value=0.5),
        ]
        for bad_param in invalid_runtime_params:
            res = driver.set_parameters([bad_param])
            assert res[0].successful is False
            assert driver.reset_joint_position == baseline

        resp = driver._on_reset_ctrl(Trigger.Request(), Trigger.Response())
        assert resp.success is True
        assert driver.reset_joint_position == baseline
    finally:
        driver.destroy_node()


def test_revo2_driver_node_marks_offline_without_auto_reconnect(
    rclpy_runtime,
) -> None:
    custom_names = [f"custom_joint_{idx}" for idx in range(6)]
    driver = Revo2DriverNode(
        parameter_overrides=[
            Parameter("hand_side", value="left"),
            Parameter("use_fake", value=True),
            Parameter("joint_names", value=custom_names),
        ],
    )
    try:
        assert driver.slave_id == 126
        assert driver.joint_names == custom_names
    finally:
        driver.destroy_node()

    class _FlakyClient:
        def __init__(self) -> None:
            self.connect_calls = 0
            self.fail_polls = False

        def connect(self, config):
            self.connect_calls += 1
            if self.fail_polls:
                raise RuntimeError("serial port busy")
            return Revo2DeviceInfo(
                serial_port="/dev/ttyUSB0",
                baudrate=config.baudrate,
                slave_id=config.slave_id,
                serial_number="SN-LEFT",
                firmware_version="1.0.22",
            )

        def get_motor_status(self):
            if self.fail_polls:
                raise RuntimeError("modbus read timeout")
            return Revo2MotorStatus(
                positions=(0,) * 6,
                speeds=(0,) * 6,
                currents=(0,) * 6,
                states=(0,) * 6,
            )

        def set_finger_positions_and_speeds(self, positions, speed):
            if self.fail_polls:
                raise RuntimeError("modbus write timeout")

        def close(self):
            return None

    flaky = _FlakyClient()
    node = Revo2DriverNode(
        client=flaky,
        parameter_overrides=[
            Parameter("hand_side", value="left"),
            Parameter("disconnect_after_failures", value=3),
            Parameter("poll_frequency_hz", value=100.0),
        ],
    )
    try:
        assert node.online is True
        assert flaky.connect_calls == 1

        flaky.fail_polls = True
        node._poll_once()
        assert node.online is True
        node._poll_once()
        assert node.online is True
        node._poll_once()
        assert node.online is False

        # Subsequent polls must NOT auto-reconnect in the background.
        node._poll_once()
        node._poll_once()
        assert flaky.connect_calls == 1
        assert node.online is False
    finally:
        node.destroy_node()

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
    Revo2DeviceInfo,
    Revo2MotorStatus,
)
from robo_orchard_revo2_ros2.kinematics import (
    REVO2_JOINT_LIMITS_RAD,
    default_joint_names,
)
from robo_orchard_revo2_ros2.node import Revo2DriverNode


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
                "reset_positions_rad", value=[0.0, 0.5, 0.0, 0.0, 0.0, 0.0]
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

        # Reset service drives fingers to reset_positions_rad.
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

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
import time
from collections.abc import Sequence

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node, ParameterDescriptor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from robo_orchard_revo2_ros2.driver import (
    FakeRevo2Client,
    Revo2Client,
    Revo2ClientConfig,
    Revo2DeviceInfo,
    StarkRevo2Client,
)
from robo_orchard_revo2_ros2.kinematics import (
    NORMALIZED_MAX,
    REVO2_DOF,
    REVO2_JOINT_LIMITS_RAD,
    default_joint_names,
    efforts_from_normalized,
    normalized_to_radians,
    order_command_positions,
    radians_to_normalized,
    validate_joint_names,
    velocities_from_normalized,
)

DEFAULT_SLAVE_IDS: dict[str, int] = {
    "left": 126,
    "right": 127,
}

DEFAULT_RESET_JOINT_POSITION: tuple[float, ...] = (
    0.0,
    1.242672,
    0.0,
    0.0,
    0.0,
    0.0,
)


def _validate_reset_joint_position(
    values: Sequence[object],
) -> tuple[list[float], tuple[int, ...]]:
    if len(values) != REVO2_DOF:
        raise ValueError(
            f"reset_joint_position must contain {REVO2_DOF} finite floats"
        )
    positions: list[float] = []
    for index, (raw, upper) in enumerate(
        zip(values, REVO2_JOINT_LIMITS_RAD, strict=True)
    ):
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            raise ValueError(
                "reset_joint_position elements must be numeric floats"
            )
        numeric = float(raw)
        if not math.isfinite(numeric) or numeric < 0.0 or numeric > upper:
            raise ValueError(
                f"reset_joint_position[{index}] must be finite and within "
                f"[0.0, {upper}]"
            )
        positions.append(numeric)
    return positions, tuple(radians_to_normalized(positions))


class Revo2DriverNode(Node):
    """ROS 2 driver node for a single BrainCo Revo2 dexterous hand."""

    def __init__(
        self,
        *,
        client: Revo2Client | None = None,
        **kwargs,
    ) -> None:
        super().__init__("revo2_driver_node", **kwargs)

        self.declare_parameter("hand_side", "left")
        self.declare_parameter("serial_port", "")
        self.declare_parameter("baudrate", 460800)
        self.declare_parameter("slave_id", 0)
        self.declare_parameter("use_fake", False)
        self.declare_parameter("auto_enable", True)
        self.declare_parameter("poll_frequency_hz", 100.0)
        self.declare_parameter("command_speed", 800)
        self.declare_parameter("command_timeout_s", 0.4)
        self.declare_parameter("io_timeout_s", 0.05)
        self.declare_parameter("disconnect_after_failures", 3)
        self.declare_parameter("max_current_ma", 800)
        self.declare_parameter("turbo", True)
        self.declare_parameter(
            "joint_names",
            [],
            descriptor=ParameterDescriptor(dynamic_typing=True),
        )
        self.declare_parameter(
            "reset_joint_position", list(DEFAULT_RESET_JOINT_POSITION)
        )
        self.declare_parameter("joint_state_topic", "joint_states")
        self.declare_parameter("joint_command_topic", "joint_cmd")
        self.declare_parameter("status_topic", "status")

        self.hand_side = str(self.get_parameter("hand_side").value).strip()
        if self.hand_side not in ("left", "right"):
            raise ValueError("hand_side must be 'left' or 'right'")

        self.serial_port = str(self.get_parameter("serial_port").value).strip()
        self.baudrate = int(self.get_parameter("baudrate").value)
        raw_slave_id = int(self.get_parameter("slave_id").value)
        if raw_slave_id < 0 or raw_slave_id > 247:
            raise ValueError("slave_id must be 0 (auto) or within [1, 247]")
        self._explicit_slave_id = raw_slave_id > 0
        self.slave_id = (
            raw_slave_id
            if self._explicit_slave_id
            else DEFAULT_SLAVE_IDS[self.hand_side]
        )
        self.use_fake = bool(self.get_parameter("use_fake").value)
        self.auto_enable = bool(self.get_parameter("auto_enable").value)

        self.poll_frequency_hz = float(
            self.get_parameter("poll_frequency_hz").value
        )
        if (
            not math.isfinite(self.poll_frequency_hz)
            or self.poll_frequency_hz <= 0.0
        ):
            raise ValueError("poll_frequency_hz must be positive and finite")

        self.command_speed = int(self.get_parameter("command_speed").value)
        if not 1 <= self.command_speed <= NORMALIZED_MAX:
            raise ValueError(
                f"command_speed must be within [1, {NORMALIZED_MAX}]"
            )

        self.command_timeout_s = float(
            self.get_parameter("command_timeout_s").value
        )
        if (
            not math.isfinite(self.command_timeout_s)
            or self.command_timeout_s <= 0.0
        ):
            raise ValueError("command_timeout_s must be positive and finite")

        self.io_timeout_s = float(self.get_parameter("io_timeout_s").value)
        if not math.isfinite(self.io_timeout_s) or self.io_timeout_s <= 0.0:
            raise ValueError("io_timeout_s must be positive and finite")

        self.disconnect_after_failures = int(
            self.get_parameter("disconnect_after_failures").value
        )
        if self.disconnect_after_failures < 1:
            raise ValueError("disconnect_after_failures must be >= 1")

        self.max_current_ma = int(self.get_parameter("max_current_ma").value)
        if self.max_current_ma < 0:
            raise ValueError("max_current_ma must be non-negative")

        self.turbo = bool(self.get_parameter("turbo").value)

        raw_joint_names = list(self.get_parameter("joint_names").value or [])
        self.joint_names = (
            validate_joint_names(raw_joint_names)
            if raw_joint_names
            else default_joint_names(self.hand_side)
        )

        raw_reset_positions = self.get_parameter("reset_joint_position").value
        if not isinstance(raw_reset_positions, (list, tuple)):
            raise ValueError(
                f"reset_joint_position must contain {REVO2_DOF} finite floats"
            )
        self.reset_joint_position, self._reset_positions_norm = (
            _validate_reset_joint_position(raw_reset_positions)
        )

        joint_state_topic = str(
            self.get_parameter("joint_state_topic").value
        ).strip()
        joint_command_topic = str(
            self.get_parameter("joint_command_topic").value
        ).strip()
        status_topic = str(self.get_parameter("status_topic").value).strip()
        if not (joint_state_topic and joint_command_topic and status_topic):
            raise ValueError("Topic parameters must not be empty")

        self._client: Revo2Client = (
            client
            if client is not None
            else (FakeRevo2Client() if self.use_fake else StarkRevo2Client())
        )
        self._online = False
        self._enabled = False
        self._consecutive_errors = 0
        self._motor_states: tuple[int, ...] = (0,) * REVO2_DOF
        self._last_error = ""
        self._pending_target_norm: tuple[int, ...] | None = None
        self._pending_target_monotonic: float | None = None
        self._last_sent_target_norm: tuple[int, ...] | None = None
        self._last_sent_monotonic: float = 0.0
        self._device_info = Revo2DeviceInfo(
            serial_port=self.serial_port,
            baudrate=self.baudrate,
            slave_id=self.slave_id,
        )

        self._parameter_cb_handle = self.add_on_set_parameters_callback(
            self._on_set_parameters
        )

        self._connect_hardware()

        self._joint_state_pub = self.create_publisher(
            JointState, joint_state_topic, 10
        )
        self._status_pub = self.create_publisher(
            DiagnosticArray, status_topic, 10
        )
        self._joint_cmd_sub = self.create_subscription(
            JointState, joint_command_topic, self._on_joint_command, 10
        )

        self._enable_srv = self.create_service(
            Trigger, "enable_ctrl", self._on_enable_ctrl
        )
        self._disable_srv = self.create_service(
            Trigger, "disable_ctrl", self._on_disable_ctrl
        )
        self._reset_srv = self.create_service(
            Trigger, "reset_ctrl", self._on_reset_ctrl
        )

        self._poll_timer = self.create_timer(
            1.0 / self.poll_frequency_hz, self._poll_once
        )

    @property
    def enabled(self) -> bool:
        """Return whether incoming joint commands are accepted."""
        return self._enabled

    @property
    def online(self) -> bool:
        """Return whether the hand transport is online."""
        return self._online

    def _on_set_parameters(
        self, parameters: list[Parameter]
    ) -> SetParametersResult:
        staged: tuple[list[float], tuple[int, ...]] | None = None
        for parameter in parameters:
            if parameter.name != "reset_joint_position":
                return SetParametersResult(
                    successful=False,
                    reason=(
                        "Only reset_joint_position can be updated at runtime"
                    ),
                )
            if (
                parameter.type_ != Parameter.Type.DOUBLE_ARRAY
                or not isinstance(parameter.value, (list, tuple))
            ):
                return SetParametersResult(
                    successful=False,
                    reason="reset_joint_position must be a double array",
                )
            try:
                staged = _validate_reset_joint_position(parameter.value)
            except ValueError as exc:
                return SetParametersResult(successful=False, reason=str(exc))

        if staged is not None:
            self.reset_joint_position, self._reset_positions_norm = staged
        return SetParametersResult(successful=True)

    def _connect_hardware(
        self, *, enable_on_connect: bool | None = None
    ) -> None:
        config = Revo2ClientConfig(
            serial_port=self.serial_port,
            baudrate=self.baudrate,
            slave_id=self.slave_id,
            expected_hand_side=self.hand_side,  # type: ignore[arg-type]
            explicit_slave_id=self._explicit_slave_id,
            max_current_ma=self.max_current_ma,
            turbo=self.turbo,
            io_timeout_s=self.io_timeout_s,
        )
        try:
            self._device_info = self._client.connect(config)
            self.slave_id = self._device_info.slave_id
            self._online = True
            self._enabled = (
                self.auto_enable
                if enable_on_connect is None
                else enable_on_connect
            )
            self._consecutive_errors = 0
            self._last_error = ""
            self._pending_target_norm = None
            self._pending_target_monotonic = None
            self._last_sent_target_norm = None
            self.get_logger().info(
                f"Connected Revo2 ({self.hand_side}) on "
                f"{self._device_info.serial_port} slave={self.slave_id} "
                f"sn={self._device_info.serial_number} "
                f"fw={self._device_info.firmware_version} "
                f"enabled={self._enabled}"
            )
        except Exception as exc:
            self._online = False
            self._enabled = False
            self._consecutive_errors += 1
            self._last_error = str(exc)
            self.get_logger().error(
                f"Failed to connect Revo2 ({self.hand_side}): {exc}"
            )

    def _record_io_error(self, context: str, exc: Exception) -> None:
        self._consecutive_errors += 1
        self._last_error = str(exc)
        if self._consecutive_errors >= self.disconnect_after_failures:
            if self._online:
                self.get_logger().error(
                    f"Revo2 ({self.hand_side}) marked offline after "
                    f"{self._consecutive_errors} consecutive errors "
                    f"({context}): {exc}"
                )
            self._online = False
            self._pending_target_norm = None
            self._last_sent_target_norm = None
        else:
            self.get_logger().warning(
                f"Revo2 ({self.hand_side}) transient {context} error "
                f"({self._consecutive_errors}/"
                f"{self.disconnect_after_failures}): {exc}"
            )

    def _on_joint_command(self, message: JointState) -> None:
        if not self._enabled or not self._online:
            return
        try:
            ordered_rad = order_command_positions(
                message.name, message.position, self.joint_names
            )
            target_norm = tuple(radians_to_normalized(ordered_rad))
        except ValueError as exc:
            self.get_logger().warning(f"Rejected Revo2 command: {exc}")
            return

        self._pending_target_norm = target_norm
        self._pending_target_monotonic = time.monotonic()

    def _flush_pending_command(self, now: float) -> None:
        if (
            not self._enabled
            or not self._online
            or self._pending_target_norm is None
            or self._pending_target_monotonic is None
        ):
            return
        if now - self._pending_target_monotonic > self.command_timeout_s:
            self._pending_target_norm = None
            return

        target_norm = self._pending_target_norm
        if (
            self._last_sent_target_norm == target_norm
            and (now - self._last_sent_monotonic) < 0.25
        ):
            self._pending_target_norm = None
            return

        try:
            self._client.set_finger_positions_and_speeds(
                target_norm, self.command_speed
            )
            self._last_sent_target_norm = target_norm
            self._last_sent_monotonic = now
            self._pending_target_norm = None
            self._consecutive_errors = 0
            self._last_error = ""
        except Exception as exc:
            self._record_io_error("command write", exc)

    def _poll_once(self) -> None:
        now = time.monotonic()
        self._flush_pending_command(now)

        stamp = self.get_clock().now().to_msg()
        if self._online:
            try:
                status = self._client.get_motor_status()
                self._motor_states = status.states
                self._consecutive_errors = 0
                self._last_error = ""

                js = JointState()
                js.header.stamp = stamp
                js.name = list(self.joint_names)
                js.position = normalized_to_radians(status.positions)
                js.velocity = velocities_from_normalized(status.speeds)
                js.effort = efforts_from_normalized(status.currents)
                self._joint_state_pub.publish(js)
            except Exception as exc:
                self._record_io_error("status poll", exc)

        self._publish_diagnostics(stamp)

    def _publish_diagnostics(self, stamp) -> None:
        diag_array = DiagnosticArray()
        diag_array.header.stamp = stamp

        diag = DiagnosticStatus()
        diag.name = self.get_fully_qualified_name()
        diag.hardware_id = f"revo2_{self.hand_side}"
        if not self._online:
            diag.level = DiagnosticStatus.ERROR
            diag.message = self._last_error or "Offline"
        elif any(state == 2 for state in self._motor_states):
            diag.level = DiagnosticStatus.WARN
            diag.message = "Motor stall reported"
        else:
            diag.level = DiagnosticStatus.OK
            diag.message = "Enabled" if self._enabled else "Disabled"

        diag.values = [
            KeyValue(key="online", value=str(self._online).lower()),
            KeyValue(key="enabled", value=str(self._enabled).lower()),
            KeyValue(key="slave_id", value=str(self.slave_id)),
            KeyValue(
                key="serial_number", value=self._device_info.serial_number
            ),
            KeyValue(
                key="firmware_version",
                value=self._device_info.firmware_version,
            ),
            KeyValue(
                key="consecutive_errors",
                value=str(self._consecutive_errors),
            ),
            KeyValue(
                key="motor_states",
                value=",".join(str(s) for s in self._motor_states),
            ),
        ]
        diag_array.status = [diag]
        self._status_pub.publish(diag_array)

    def _on_enable_ctrl(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if not self._online:
            self._connect_hardware(enable_on_connect=True)
        if not self._online:
            response.success = False
            response.message = (
                f"Revo2 ({self.hand_side}) is offline: {self._last_error}"
            )
            return response
        self._enabled = True
        response.success = True
        response.message = f"Enabled Revo2 ({self.hand_side}) control"
        return response

    def _on_disable_ctrl(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self._enabled = False
        self._pending_target_norm = None
        response.success = True
        response.message = f"Disabled Revo2 ({self.hand_side}) control"
        return response

    def _on_reset_ctrl(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if not self._online:
            response.success = False
            response.message = (
                f"Revo2 ({self.hand_side}) is offline: {self._last_error}"
            )
            return response
        if not self._enabled:
            response.success = False
            response.message = (
                f"Reset failed: Revo2 ({self.hand_side}) control is disabled; "
                "call enable_ctrl first"
            )
            return response
        try:
            target_norm = self._reset_positions_norm
            self._pending_target_norm = None
            self._client.set_finger_positions_and_speeds(
                target_norm, self.command_speed
            )
            self._last_sent_target_norm = target_norm
            self._last_sent_monotonic = time.monotonic()
            self._consecutive_errors = 0
            self._last_error = ""
            response.success = True
            response.message = f"Reset Revo2 ({self.hand_side}) to home pose"
        except Exception as exc:
            self._record_io_error("reset", exc)
            response.success = False
            response.message = f"Reset failed: {exc}"
        return response

    def destroy_node(self) -> bool:
        try:
            self._client.close()
        except Exception as exc:
            self.get_logger().warning(f"Error closing Revo2 client: {exc}")
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Revo2DriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

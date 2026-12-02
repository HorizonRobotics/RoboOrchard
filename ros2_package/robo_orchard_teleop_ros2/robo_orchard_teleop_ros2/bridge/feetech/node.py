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
from typing import Callable

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from robo_orchard_teleop_msg_ros2.msg import TeleopActivationState
from robo_orchard_teleop_ros2.activation.intent import TopicActivationMonitor
from robo_orchard_teleop_ros2.bridge.feetech.friction_assist import (
    AssistDecision,
    AssistHealthLimits,
    FrictionAssistController,
    validate_health,
)
from robo_orchard_teleop_ros2.bridge.feetech.reader import (
    MODE_POSITION,
    AngleSnapshot,
    ServoAngleReader,
    ServoHealth,
    calibrate_position,
)

DEFAULT_JOINT_NAMES = [f"leader_joint_{index}" for index in range(1, 8)]
DEFAULT_JOINT_DIRECTIONS = [1.0] * 7
DEFAULT_JOINT_ZERO_OFFSETS_RAD = [0.0] * 7


def snapshot_positions(
    snapshot: AngleSnapshot,
    servo_ids: tuple[int, ...],
    joint_directions: tuple[float, ...],
    joint_zero_offsets_rad: tuple[float, ...],
) -> list[float]:
    """Convert raw bus angles into calibrated joint positions in radians."""
    if set(snapshot.positions_rad) != set(servo_ids):
        raise ValueError(
            "snapshot must contain exactly the configured servo IDs"
        )
    if len(joint_directions) != len(servo_ids):
        raise ValueError("joint directions must match configured servo IDs")
    if len(joint_zero_offsets_rad) != len(servo_ids):
        raise ValueError("joint zero offsets must match configured servo IDs")
    positions = [
        calibrate_position(
            snapshot.positions_rad[servo_id],
            joint_directions[index],
            joint_zero_offsets_rad[index],
        )
        for index, servo_id in enumerate(servo_ids)
    ]
    if any(not math.isfinite(position) for position in positions):
        raise ValueError("snapshot contains a non-finite joint position")
    return positions


class FeetechBridgeNode(Node):
    """Publish calibrated ``JointState`` samples for one Feetech serial bus."""

    def __init__(
        self,
        reader_factory: Callable[..., ServoAngleReader] = ServoAngleReader,
        *,
        monotonic: Callable[[], float] = time.monotonic,
        **kwargs,
    ) -> None:
        super().__init__("feetech_bridge_node", **kwargs)
        self._monotonic = monotonic
        self._declare_parameters()
        self._validate_parameters()

        self._device = str(self.get_parameter("device").value)
        self._baudrate = int(self.get_parameter("baudrate").value)
        self._servo_ids = tuple(
            int(value) for value in self.get_parameter("servo_ids").value
        )
        self._joint_names = [
            str(value) for value in self.get_parameter("joint_names").value
        ]
        self._joint_directions = tuple(
            float(value)
            for value in self.get_parameter("joint_directions").value
        )
        self._joint_zero_offsets_rad = tuple(
            float(value)
            for value in self.get_parameter("joint_zero_offsets_rad").value
        )
        self._disable_torque_on_start = bool(
            self.get_parameter("disable_torque_on_start").value
        )
        self._max_consecutive_read_failures = int(
            self.get_parameter("max_consecutive_read_failures").value
        )
        self._reader_factory = reader_factory
        self._reader: ServoAngleReader | None = None
        self._consecutive_read_failures = 0

        self._assist: FrictionAssistController | None = None
        self._assist_monitor: TopicActivationMonitor | None = None
        self._assist_limits = AssistHealthLimits()
        self._assist_tick_divider = 1
        self._assist_tick = 0
        self._assist_hz = 0.0
        self._assist_health_hz = 0.0
        self._assist_dither_raw: list[int] = []
        self._assist_ready = False
        self._assist_energized = False
        self._assist_commands: dict[int, int] = {}
        self._assist_publish_suspended = False
        self._assist_next_health_s = 0.0
        self._assist_health_index = 0
        self._assist_health_phase = False
        self._effort_timeout_s = 0.0
        self._joint_to_assist_servo: dict[str, tuple[int, float]] = {}
        self._external_currents: dict[int, tuple[int, float]] = {}
        if bool(self.get_parameter("friction_assist_enabled").value):
            self._setup_friction_assist()

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._publisher = self.create_publisher(
            JointState,
            str(self.get_parameter("output_topic").value),
            qos,
        )
        read_hz = float(self.get_parameter("target_read_hz").value)
        reconnect_interval_s = float(
            self.get_parameter("reconnect_interval_s").value
        )
        self._read_timer = self.create_timer(
            1.0 / read_hz,
            self._read_and_publish,
        )
        self._reconnect_timer = self.create_timer(
            reconnect_interval_s,
            self._try_connect,
        )
        self._try_connect()

    def _declare_parameters(self) -> None:
        self.declare_parameter("device", "")
        self.declare_parameter("baudrate", 1_000_000)
        self.declare_parameter("servo_ids", list(range(1, 8)))
        self.declare_parameter("joint_names", DEFAULT_JOINT_NAMES)
        self.declare_parameter("joint_directions", DEFAULT_JOINT_DIRECTIONS)
        self.declare_parameter(
            "joint_zero_offsets_rad", DEFAULT_JOINT_ZERO_OFFSETS_RAD
        )
        self.declare_parameter("output_topic", "/feetech_bridge/joint_state")
        self.declare_parameter("target_read_hz", 200.0)
        self.declare_parameter("disable_torque_on_start", True)
        self.declare_parameter("reconnect_interval_s", 1.0)
        self.declare_parameter("max_consecutive_read_failures", 3)

        self.declare_parameter("friction_assist_enabled", False)
        self.declare_parameter(
            "friction_assist_activation_topic", "/teleop/activation/state"
        )
        self.declare_parameter("friction_assist_activation_timeout_s", 0.2)
        self.declare_parameter("friction_assist_servo_ids", [0])
        self.declare_parameter("friction_assist_hz", 100.0)
        self.declare_parameter("friction_assist_dither_raw", [0])
        self.declare_parameter("friction_assist_positive_current_raw", [0])
        self.declare_parameter("friction_assist_negative_current_raw", [0])
        self.declare_parameter("friction_assist_velocity_enabled", True)
        self.declare_parameter("friction_assist_max_speed_deg_s", 300.0)
        self.declare_parameter("friction_assist_health_hz", 10.0)
        self.declare_parameter("friction_assist_min_voltage_v", 9.0)
        self.declare_parameter("friction_assist_max_voltage_v", 13.0)
        self.declare_parameter("friction_assist_max_temperature_c", 50)
        self.declare_parameter("friction_assist_max_actual_current_raw", 350)
        self.declare_parameter("effort_command_topic", "")
        self.declare_parameter("effort_command_timeout_s", 0.15)
        self.declare_parameter("effort_command_max_current_raw", 220)

    def _validate_parameters(self) -> None:
        for name in ("device", "output_topic"):
            if not str(self.get_parameter(name).value).strip():
                raise ValueError(f"Parameter '{name}' must not be empty")
        servo_ids = [
            int(value) for value in self.get_parameter("servo_ids").value
        ]
        joint_names = [
            str(value) for value in self.get_parameter("joint_names").value
        ]
        if not servo_ids or len(set(servo_ids)) != len(servo_ids):
            raise ValueError(
                "Parameter 'servo_ids' must contain one or more unique IDs"
            )
        if any(servo_id < 0 or servo_id > 253 for servo_id in servo_ids):
            raise ValueError("Parameter 'servo_ids' values must be in 0..253")
        if len(joint_names) != len(servo_ids) or len(set(joint_names)) != len(
            joint_names
        ):
            raise ValueError(
                "Parameter 'joint_names' must match servo_ids and be unique"
            )
        if any(not name.strip() for name in joint_names):
            raise ValueError(
                "Parameter 'joint_names' values must not be empty"
            )
        joint_directions = [
            float(value)
            for value in self.get_parameter("joint_directions").value
        ]
        if len(joint_directions) != len(servo_ids) or any(
            not math.isfinite(value) or value not in {-1.0, 1.0}
            for value in joint_directions
        ):
            raise ValueError(
                "Parameter 'joint_directions' must match servo_ids and "
                "contain only -1 or 1"
            )
        joint_zero_offsets_rad = [
            float(value)
            for value in self.get_parameter("joint_zero_offsets_rad").value
        ]
        if len(joint_zero_offsets_rad) != len(servo_ids) or any(
            not math.isfinite(value) for value in joint_zero_offsets_rad
        ):
            raise ValueError(
                "Parameter 'joint_zero_offsets_rad' must match servo_ids "
                "and contain finite values"
            )
        for name in ("baudrate", "target_read_hz", "reconnect_interval_s"):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f"Parameter '{name}' must be positive and finite"
                )
        if int(self.get_parameter("max_consecutive_read_failures").value) <= 0:
            raise ValueError(
                "Parameter 'max_consecutive_read_failures' must be positive"
            )
        self._validate_assist_parameters(servo_ids)

    def _validate_assist_parameters(self, servo_ids: list[int]) -> None:
        if not bool(self.get_parameter("friction_assist_enabled").value):
            return
        if not bool(self.get_parameter("disable_torque_on_start").value):
            raise ValueError(
                "friction assist requires disable_torque_on_start=true"
            )
        if not str(
            self.get_parameter("friction_assist_activation_topic").value
        ).strip():
            raise ValueError(
                "Parameter 'friction_assist_activation_topic' must not be "
                "empty"
            )
        assist_ids = [
            int(value)
            for value in self.get_parameter("friction_assist_servo_ids").value
        ]
        unknown = [
            servo_id for servo_id in assist_ids if servo_id not in servo_ids
        ]
        if unknown:
            raise ValueError(
                f"friction assist IDs {unknown} are not on this bus"
            )
        for name in (
            "friction_assist_positive_current_raw",
            "friction_assist_negative_current_raw",
        ):
            if len(self.get_parameter(name).value) != len(assist_ids):
                raise ValueError(f"Parameter '{name}' must match assist IDs")
        for name in (
            "friction_assist_activation_timeout_s",
            "friction_assist_hz",
            "friction_assist_max_speed_deg_s",
            "friction_assist_health_hz",
        ):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f"Parameter '{name}' must be positive and finite"
                )
        read_hz = float(self.get_parameter("target_read_hz").value)
        assist_hz = float(self.get_parameter("friction_assist_hz").value)
        divider = round(read_hz / assist_hz)
        if divider < 1 or abs(read_hz - divider * assist_hz) > 1e-6:
            raise ValueError(
                "Parameter 'target_read_hz' must be a whole multiple of "
                "'friction_assist_hz'"
            )
        AssistHealthLimits(
            min_voltage=float(
                self.get_parameter("friction_assist_min_voltage_v").value
            ),
            max_voltage=float(
                self.get_parameter("friction_assist_max_voltage_v").value
            ),
            max_temperature=int(
                self.get_parameter("friction_assist_max_temperature_c").value
            ),
            max_actual_current_raw=int(
                self.get_parameter(
                    "friction_assist_max_actual_current_raw"
                ).value
            ),
        )
        effort_topic = str(
            self.get_parameter("effort_command_topic").value
        ).strip()
        if effort_topic:
            effort_timeout_s = float(
                self.get_parameter("effort_command_timeout_s").value
            )
            if not math.isfinite(effort_timeout_s) or effort_timeout_s <= 0.0:
                raise ValueError(
                    "Parameter 'effort_command_timeout_s' must be positive "
                    "and finite"
                )
            max_ext = int(
                self.get_parameter("effort_command_max_current_raw").value
            )
            max_actual = int(
                self.get_parameter(
                    "friction_assist_max_actual_current_raw"
                ).value
            )
            if not 0 < max_ext <= max_actual:
                raise ValueError(
                    "Parameter 'effort_command_max_current_raw' must be in "
                    f"1..{max_actual}"
                )

    def _setup_friction_assist(self) -> None:
        """Build the assist controller and subscribe to activation state."""
        self._assist_hz = float(self.get_parameter("friction_assist_hz").value)
        self._assist_health_hz = float(
            self.get_parameter("friction_assist_health_hz").value
        )
        self._assist_dither_raw = [
            int(value)
            for value in self.get_parameter("friction_assist_dither_raw").value
        ]
        self._assist_tick_divider = round(
            float(self.get_parameter("target_read_hz").value) / self._assist_hz
        )
        self._assist_limits = AssistHealthLimits(
            min_voltage=float(
                self.get_parameter("friction_assist_min_voltage_v").value
            ),
            max_voltage=float(
                self.get_parameter("friction_assist_max_voltage_v").value
            ),
            max_temperature=int(
                self.get_parameter("friction_assist_max_temperature_c").value
            ),
            max_actual_current_raw=int(
                self.get_parameter(
                    "friction_assist_max_actual_current_raw"
                ).value
            ),
        )
        self._assist = FrictionAssistController(
            self.get_parameter("friction_assist_servo_ids").value,
            assist_hz=self._assist_hz,
            dither_raw=self._assist_dither_raw,
            max_speed_deg_s=float(
                self.get_parameter("friction_assist_max_speed_deg_s").value
            ),
            assist_config=dict(
                zip(
                    self.get_parameter("friction_assist_servo_ids").value,
                    zip(
                        self.get_parameter(
                            "friction_assist_positive_current_raw"
                        ).value,
                        self.get_parameter(
                            "friction_assist_negative_current_raw"
                        ).value,
                        strict=True,
                    ),
                    strict=True,
                )
            ),
            velocity_enabled=bool(
                self.get_parameter("friction_assist_velocity_enabled").value
            ),
            max_external_current_raw=(
                int(self.get_parameter("effort_command_max_current_raw").value)
                if str(
                    self.get_parameter("effort_command_topic").value
                ).strip()
                else 0
            ),
        )
        self._assist_monitor = TopicActivationMonitor(
            float(
                self.get_parameter(
                    "friction_assist_activation_timeout_s"
                ).value
            ),
            monotonic=self._monotonic,
        )
        self.create_subscription(
            TeleopActivationState,
            str(self.get_parameter("friction_assist_activation_topic").value),
            self._assist_monitor.update,
            1,
        )
        effort_topic = str(
            self.get_parameter("effort_command_topic").value
        ).strip()
        if effort_topic:
            self._effort_timeout_s = float(
                self.get_parameter("effort_command_timeout_s").value
            )
            assist_set = set(self._assist.servo_ids)
            self._joint_to_assist_servo = {
                name: (servo_id, direction)
                for name, servo_id, direction in zip(
                    self._joint_names,
                    self._servo_ids,
                    self._joint_directions,
                    strict=True,
                )
                if servo_id in assist_set
            }
            self.create_subscription(
                JointState,
                effort_topic,
                self._on_effort_command,
                10,
            )

    def _prepare_friction_assist(self) -> None:
        """Verify every assist joint is idle before it can be energized."""
        if self._assist is None or self._reader is None:
            return
        self._assist_ready = False
        self._assist.reset()
        stale: list[int] = []
        energized: list[str] = []
        try:
            for servo_id in self._assist.servo_ids:
                state = self._reader.read_control_state(servo_id)
                if state.torque_enable != 0:
                    energized.append(
                        f"ID {servo_id} mode {state.mode} torque "
                        f"{state.torque_enable}"
                    )
                elif state.mode != MODE_POSITION:
                    stale.append(servo_id)
            for servo_id in stale:
                self._reader.clear_stale_current_control(servo_id)
        except (OSError, RuntimeError, ValueError) as error:
            self.get_logger().error(
                f"Friction assist unavailable on this connection: {error}"
            )
            return
        if energized:
            self.get_logger().error(
                "Friction assist unavailable on this connection: "
                f"{len(energized)} of {len(self._assist.servo_ids)} joints "
                f"are energized where an idle joint was expected "
                f"({'; '.join(energized)}). Stop whatever is driving them "
                "before the assist can arm."
            )
            return
        if stale:
            self.get_logger().warning(
                f"Cleared constant-current mode left on {len(stale)} of "
                f"{len(self._assist.servo_ids)} joints by an earlier run "
                f"({', '.join(f'ID{servo_id}' for servo_id in stale)}). "
                "Their goal-current registers keep the stale value, which "
                "position mode does not read."
            )
        self._assist_ready = True
        joints = ", ".join(
            f"ID{servo_id}:{self._assist_dither_raw[index]}"
            for index, servo_id in enumerate(self._assist.servo_ids)
        )
        self.get_logger().info(
            f"Friction assist armed, dither raw per joint ({joints}) at "
            f"{self._assist_hz / 2.0:.0f} Hz"
        )

    def _service_friction_assist(self, snapshot: AngleSnapshot) -> None:
        if self._assist is None or self._assist_monitor is None:
            return
        self._assist_tick += 1
        if self._assist_tick < self._assist_tick_divider:
            return
        self._assist_tick = 0
        now_s = snapshot.monotonic_time_s
        active, _reason = self._assist_monitor.status()
        if self._assist_publish_suspended:
            if not self._assist_monitor.is_held():
                self._resume_after_assist_fault()
            return
        if not self._assist_ready or self._reader is None:
            if active:
                self.get_logger().error(
                    "Friction assist is NOT armed; the leader arms have no "
                    "assist. See the arming error from this connection.",
                    throttle_duration_sec=5.0,
                )
            return
        external = self._active_external_currents(self._monotonic(), active)
        decision = self._assist.update(
            snapshot.positions_rad,
            now_s,
            active,
            external_currents_raw=external,
        )
        if decision.fault is not None:
            self._fail_friction_assist(decision.fault)
            return
        try:
            transitioned = self._apply_assist_decision(decision)
            if not transitioned:
                self._poll_assist_health(now_s)
        except (OSError, RuntimeError, ValueError) as error:
            self._fail_friction_assist(str(error))

    def _apply_assist_decision(self, decision: AssistDecision) -> bool:
        if decision.energize:
            if not self._assist_energized:
                self._reader.enable_current_control(
                    self._assist.servo_ids, enable_torque=False
                )
                self._assist_energized = True
                self._reader.write_goal_currents(decision.commands)
                self._assist_commands = decision.commands
                self._reader.set_current_control_torque_enabled(True)
                self.get_logger().info("Friction assist engaged")
                return True
            if decision.commands != self._assist_commands:
                self._reader.write_goal_currents(decision.commands)
                self._assist_commands = decision.commands
        elif self._assist_energized:
            self._reader.disable_current_control(torque_off_first=True)
            self._assist_energized = False
            self._assist_commands = {}
            self.get_logger().info("Friction assist released")
            return True
        return False

    def _poll_assist_health(self, now_s: float) -> None:
        if not self._assist_energized or now_s < self._assist_next_health_s:
            return
        servo_id = self._assist.servo_ids[self._assist_health_index]
        self._assist_health_index = (self._assist_health_index + 1) % len(
            self._assist.servo_ids
        )
        self._read_validated_assist_health(servo_id)
        self._assist_next_health_s = now_s + 1.0 / self._assist_health_hz
        if any(self._assist_dither_raw):
            self._assist_health_phase = not self._assist_health_phase
            if self._assist_health_phase:
                self._assist_next_health_s += 1.0 / self._assist_hz

    def _read_validated_assist_health(self, servo_id: int) -> ServoHealth:
        """Read one health sample, retrying once before stopping assist."""
        try:
            health = self._reader.read_health(servo_id)
            validate_health(self._assist_limits, health)
            return health
        except (OSError, RuntimeError, ValueError) as first_error:
            time.sleep(0.01)
            health = self._reader.read_health(servo_id)
            validate_health(self._assist_limits, health)
            self.get_logger().warning(
                f"ID {servo_id} health reread after: {first_error}"
            )
            return health

    def _on_effort_command(self, message: JointState) -> None:
        if len(message.name) != len(message.effort):
            return
        now_s = self._monotonic()
        for name, effort in zip(message.name, message.effort, strict=True):
            target = self._joint_to_assist_servo.get(name)
            if target is None or not math.isfinite(float(effort)):
                continue
            servo_id, direction = target
            raw_current = int(round(float(effort) * direction))
            self._external_currents[servo_id] = (raw_current, now_s)

    def _active_external_currents(
        self, now_s: float, active: bool
    ) -> dict[int, int]:
        if not active or not self._external_currents:
            self._external_currents.clear()
            return {}
        fresh: dict[int, int] = {}
        stale_ids: list[int] = []
        for servo_id, (
            raw_current,
            stamp_s,
        ) in self._external_currents.items():
            if now_s - stamp_s <= self._effort_timeout_s:
                fresh[servo_id] = raw_current
            else:
                stale_ids.append(servo_id)
        for servo_id in stale_ids:
            self._external_currents.pop(servo_id, None)
        return fresh

    def _fail_friction_assist(self, reason: str) -> None:
        """De-energize and withhold joint state until activation releases."""
        self._external_currents.clear()
        self._stop_assist_output()
        self._assist_publish_suspended = True
        if self._assist is not None:
            self._assist.reset()
        if self._assist_monitor is not None:
            self._assist_monitor.require_rearm()
        self.get_logger().error(
            f"Friction assist stopped: {reason}. Leader joint state is "
            "withheld until activation is released."
        )

    def _resume_after_assist_fault(self) -> None:
        self._assist_publish_suspended = False
        if self._assist is not None:
            self._assist.reset()
        self.get_logger().warning(
            "Activation released; leader joint state resumed"
        )

    def _stop_assist_output(self) -> None:
        if self._reader is not None and self._assist_energized:
            try:
                self._reader.disable_current_control(torque_off_first=True)
            except (OSError, RuntimeError, ValueError) as error:
                self.get_logger().error(
                    f"Cannot leave current control cleanly: {error}"
                )
        self._assist_energized = False
        self._assist_commands = {}

    def _try_connect(self) -> None:
        if self._reader is not None:
            return
        reader = self._reader_factory(
            device=self._device,
            baudrate=self._baudrate,
            servo_ids=self._servo_ids,
            disable_torque_on_start=self._disable_torque_on_start,
            logger=self.get_logger().info,
        )
        try:
            reader.open()
        except (OSError, RuntimeError) as error:
            reader.close()
            self.get_logger().warning(
                f"Cannot connect to Feetech bus: {error}"
            )
            return
        self._reader = reader
        self._consecutive_read_failures = 0
        self.get_logger().info(f"Connected to Feetech bus on {self._device}")
        self._prepare_friction_assist()

    def _read_and_publish(self) -> None:
        if self._reader is None:
            return
        try:
            snapshot = self._reader.read_snapshot()
        except (OSError, RuntimeError) as error:
            self.get_logger().warning(f"Feetech bus read failed: {error}")
            snapshot = None
        if snapshot is None:
            self._consecutive_read_failures += 1
            if (
                self._consecutive_read_failures
                >= self._max_consecutive_read_failures
            ):
                self.get_logger().warning(
                    "Feetech bus read failure limit reached; reconnecting"
                )
                self._disconnect()
            return
        try:
            positions = snapshot_positions(
                snapshot,
                self._servo_ids,
                self._joint_directions,
                self._joint_zero_offsets_rad,
            )
        except ValueError as error:
            self.get_logger().warning(
                f"Rejected Feetech bus snapshot: {error}"
            )
            self._disconnect()
            return
        self._consecutive_read_failures = 0
        if not self._assist_publish_suspended:
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = self._joint_names
            message.position = positions
            self._publisher.publish(message)
        self._service_friction_assist(snapshot)

    def _disconnect(self) -> None:
        self._external_currents.clear()
        self._stop_assist_output()
        self._assist_ready = False
        if self._assist is not None:
            self._assist.reset()
        if self._reader is not None:
            self._reader.close()
            self._reader = None
        self._consecutive_read_failures = 0

    def destroy_node(self) -> None:
        self._disconnect()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FeetechBridgeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

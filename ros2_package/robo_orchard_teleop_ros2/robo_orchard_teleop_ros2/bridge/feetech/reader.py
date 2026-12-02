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
from dataclasses import dataclass
from types import MappingProxyType
from typing import TYPE_CHECKING, Callable, Mapping, Sequence

if TYPE_CHECKING:
    from scservo_sdk.group_sync_read import GroupSyncRead
    from scservo_sdk.port_handler import PortHandler
    from scservo_sdk.protocol_packet_handler import protocol_packet_handler

from robo_orchard_teleop_ros2.bridge.feetech.protocol import (
    checked_packet_handler,
)

ADDR_MODE = 33
ADDR_TORQUE_ENABLE = 40
ADDR_GOAL_TORQUE = 44
ADDR_LOCK = 55
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
ADDR_STATUS = 65
ADDR_PRESENT_CURRENT = 69
LEN_POSITION = 2
TORQUE_DISABLE = 0
TORQUE_ENABLE = 1
MODE_POSITION = 0
MODE_CONSTANT_CURRENT = 2
STEPS_PER_REV = 4096
POSITION_UNIT_RAD = 2.0 * math.pi / STEPS_PER_REV
MAX_SIGN_BIT15_MAGNITUDE = 0x7FFF
# HLS ADDR_GOAL_TORQUE polarity is opposite to positive encoder motion.
HLS_TORQUE_REGISTER_POLARITY = -1


@dataclass(frozen=True)
class AngleSnapshot:
    sequence: int
    monotonic_time_s: float
    raw_positions: Mapping[int, int]
    positions_rad: Mapping[int, float]


@dataclass(frozen=True)
class ServoHealth:
    voltage_v: float
    temperature_c: int
    status: int
    current_raw: int


@dataclass(frozen=True)
class ServoControlState:
    model: int
    mode: int
    torque_enable: int
    goal_torque_raw: int
    eeprom_lock: int


@dataclass(frozen=True)
class _CurrentControlRestoreState:
    mode: int
    goal_torque_raw: int


def decode_sign_bit15(raw: int) -> int:
    magnitude = int(raw) & 0x7FFF
    return -magnitude if int(raw) & 0x8000 else magnitude


def encode_sign_bit15(value: int) -> int:
    value = int(value)
    if abs(value) > MAX_SIGN_BIT15_MAGNITUDE:
        raise ValueError("signed value magnitude must not exceed 32767")
    return abs(value) | (0x8000 if value < 0 else 0)


def raw_to_radians(raw: int) -> float:
    return decode_sign_bit15(raw) * POSITION_UNIT_RAD


def shortest_angular_delta(current_rad: float, start_rad: float) -> float:
    return (current_rad - start_rad + math.pi) % (2.0 * math.pi) - math.pi


def calibrate_position(
    raw_position_rad: float,
    direction: float,
    zero_offset_rad: float,
) -> float:
    values = (raw_position_rad, direction, zero_offset_rad)
    if any(not math.isfinite(float(value)) for value in values):
        raise ValueError("position calibration values must be finite")
    if float(direction) not in {-1.0, 1.0}:
        raise ValueError("position calibration direction must be -1 or 1")
    return float(direction) * (
        float(raw_position_rad) - float(zero_offset_rad)
    )


def import_sdk() -> tuple[
    type[PortHandler],
    Callable[[int], protocol_packet_handler],
    type[GroupSyncRead],
    int,
]:
    """Load SDK factories lazily without opening a serial connection."""
    try:
        from scservo_sdk import (
            COMM_SUCCESS,
            GroupSyncRead,
            PortHandler,
        )
    except ImportError as error:
        raise RuntimeError(
            "Cannot import scservo_sdk; install feetech-servo-sdk first"
        ) from error
    return PortHandler, checked_packet_handler, GroupSyncRead, COMM_SUCCESS


class ServoAngleReader:
    def __init__(
        self,
        device: str,
        baudrate: int,
        servo_ids: Sequence[int],
        disable_torque_on_start: bool = True,
        logger: Callable[[str], None] | None = None,
        sync_write_factory=None,
    ) -> None:
        if not str(device).strip():
            raise ValueError("device must not be empty")
        if int(baudrate) <= 0:
            raise ValueError("baudrate must be positive")
        if not servo_ids or len(set(servo_ids)) != len(servo_ids):
            raise ValueError("servo_ids must contain one or more unique IDs")
        if any(
            int(servo_id) < 0 or int(servo_id) > 253 for servo_id in servo_ids
        ):
            raise ValueError("servo IDs must be in the range 0..253")

        self.device = str(device)
        self.baudrate = int(baudrate)
        self.servo_ids = tuple(int(servo_id) for servo_id in servo_ids)
        self.disable_torque_on_start = bool(disable_torque_on_start)
        self._logger = logger or (lambda _message: None)
        self._sync_write_factory = sync_write_factory
        self._port = None
        self._packet = None
        self._group = None
        self._comm_success: int | None = None
        self._sequence = 0
        self._current_control_restore: dict[
            int, _CurrentControlRestoreState
        ] = {}

    @property
    def is_open(self) -> bool:
        return self._port is not None and self._group is not None

    def open(self) -> None:
        if self.is_open:
            return
        port_handler, packet_handler, group_sync_read, comm_success = (
            import_sdk()
        )
        port = port_handler(self.device)
        packet = packet_handler(0)
        if not port.openPort():
            raise OSError(f"Cannot open serial device {self.device}")
        try:
            if not port.setBaudRate(self.baudrate):
                raise OSError(f"Cannot set baudrate to {self.baudrate}")
            for servo_id in self.servo_ids:
                model, result, error = packet.ping(port, servo_id)
                if result != comm_success or error != 0:
                    raise OSError(
                        f"Servo ID {servo_id} did not respond: "
                        f"result={result}, error=0x{error:02X}"
                    )
                self._logger(f"Servo ID {servo_id} online, model {model}")
            if self.disable_torque_on_start:
                for servo_id in self.servo_ids:
                    result, error = packet.write1ByteTxRx(
                        port,
                        servo_id,
                        ADDR_TORQUE_ENABLE,
                        TORQUE_DISABLE,
                    )
                    if result != comm_success or error != 0:
                        raise OSError(
                            f"Cannot disable torque for servo ID {servo_id}: "
                            f"result={result}, error=0x{error:02X}"
                        )
            group = group_sync_read(
                port,
                packet,
                ADDR_PRESENT_POSITION,
                LEN_POSITION,
            )
            for servo_id in self.servo_ids:
                if not group.addParam(servo_id):
                    raise OSError(
                        f"Cannot add servo ID {servo_id} to synchronous read"
                    )
        except Exception:
            port.closePort()
            raise
        self._port = port
        self._packet = packet
        self._group = group
        self._comm_success = comm_success
        self._sequence = 0

    def read_snapshot(self) -> AngleSnapshot | None:
        if (
            not self.is_open
            or self._packet is None
            or self._comm_success is None
        ):
            raise RuntimeError("reader is not open")
        result = self._group.txRxPacket()
        if result != self._comm_success:
            return None
        raw_positions: dict[int, int] = {}
        for servo_id in self.servo_ids:
            if not self._group.isAvailable(
                servo_id,
                ADDR_PRESENT_POSITION,
                LEN_POSITION,
            ):
                return None
            raw_positions[servo_id] = int(
                self._group.getData(
                    servo_id,
                    ADDR_PRESENT_POSITION,
                    LEN_POSITION,
                )
            )
        positions_rad = {
            servo_id: raw_to_radians(raw_position)
            for servo_id, raw_position in raw_positions.items()
        }
        self._sequence += 1
        return AngleSnapshot(
            sequence=self._sequence,
            monotonic_time_s=time.monotonic(),
            raw_positions=MappingProxyType(raw_positions),
            positions_rad=MappingProxyType(positions_rad),
        )

    def _require_open(self) -> None:
        if self._port is None or self._packet is None:
            raise RuntimeError("reader is not open")

    def _check_result(self, result: int, error: int, action: str) -> None:
        if result != self._comm_success or error != 0:
            raise OSError(
                f"{action} failed: result={result}, error=0x{error:02X}"
            )

    def _read_one(self, servo_id: int, address: int, action: str) -> int:
        self._require_open()
        value, result, error = self._packet.read1ByteTxRx(
            self._port, servo_id, address
        )
        self._check_result(result, error, action)
        return int(value)

    def _read_two(self, servo_id: int, address: int, action: str) -> int:
        self._require_open()
        value, result, error = self._packet.read2ByteTxRx(
            self._port, servo_id, address
        )
        self._check_result(result, error, action)
        return int(value)

    def _write_one(
        self, servo_id: int, address: int, value: int, action: str
    ) -> None:
        self._require_open()
        result, error = self._packet.write1ByteTxRx(
            self._port, servo_id, address, int(value)
        )
        self._check_result(result, error, action)

    def _write_two(
        self, servo_id: int, address: int, value: int, action: str
    ) -> None:
        self._require_open()
        result, error = self._packet.write2ByteTxRx(
            self._port, servo_id, address, int(value)
        )
        self._check_result(result, error, action)

    @property
    def current_control_ids(self) -> tuple[int, ...]:
        return tuple(self._current_control_restore)

    def read_control_state(self, servo_id: int) -> ServoControlState:
        self._require_open()
        if servo_id not in self.servo_ids:
            raise ValueError("servo ID must be on the configured bus")
        model, result, error = self._packet.ping(self._port, servo_id)
        self._check_result(result, error, "read servo model")
        return ServoControlState(
            model=int(model),
            mode=self._read_one(servo_id, ADDR_MODE, "read mode"),
            torque_enable=self._read_one(
                servo_id, ADDR_TORQUE_ENABLE, "read torque enable"
            ),
            goal_torque_raw=self._read_two(
                servo_id, ADDR_GOAL_TORQUE, "read goal torque"
            ),
            eeprom_lock=self._read_one(servo_id, ADDR_LOCK, "read lock"),
        )

    def clear_stale_current_control(self, servo_id: int) -> None:
        """Return a joint left in constant-current mode to an idle one.

        A run that dies mid-dither never reaches its restore path, so the
        joint comes back in mode 2. Only call this while its torque is off:
        an energized joint is still driving and must not be reconfigured
        underneath itself. Address 44 is deliberately left alone -- its
        pre-assist value differs per servo and is unrecoverable once the run
        that recorded it is gone, and nothing reads it in position mode.
        """
        self._require_open()
        if servo_id not in self.servo_ids:
            raise ValueError("servo ID must be on the configured bus")
        self._write_one(
            servo_id,
            ADDR_TORQUE_ENABLE,
            TORQUE_DISABLE,
            f"disable torque for servo ID {servo_id}",
        )
        self._write_one(
            servo_id,
            ADDR_MODE,
            MODE_POSITION,
            f"clear current-control mode for servo ID {servo_id}",
        )

    def enable_current_control(
        self, servo_ids: Sequence[int], *, enable_torque: bool = True
    ) -> None:
        """Enter volatile HLS constant-current mode with a zero command.

        HLS address 55 is expected to remain locked, so address 33 changes are
        runtime-only. The previous mode and address-44 value are restored when
        current control is disabled. Torque is deliberately left disabled if
        any setup or verification step fails.
        """
        self._require_open()
        ids = tuple(int(value) for value in servo_ids)
        if not ids or len(ids) != len(set(ids)):
            raise ValueError(
                "current-control IDs must be non-empty and unique"
            )
        if any(servo_id not in self.servo_ids for servo_id in ids):
            raise ValueError(
                "current-control IDs must be on the configured bus"
            )
        if self._current_control_restore:
            raise RuntimeError("current control is already active")

        restore: dict[int, _CurrentControlRestoreState] = {}
        touched: list[int] = []
        try:
            for servo_id in ids:
                lock = self._read_one(
                    servo_id,
                    ADDR_LOCK,
                    f"read EEPROM lock for servo ID {servo_id}",
                )
                if lock != 1:
                    raise RuntimeError(
                        f"servo ID {servo_id} EEPROM lock is {lock}; "
                        "refusing a persistent mode change"
                    )
                mode = self._read_one(
                    servo_id, ADDR_MODE, f"read mode for servo ID {servo_id}"
                )
                goal = self._read_two(
                    servo_id,
                    ADDR_GOAL_TORQUE,
                    f"read goal torque for servo ID {servo_id}",
                )
                restore[servo_id] = _CurrentControlRestoreState(mode, goal)
                self._write_one(
                    servo_id,
                    ADDR_TORQUE_ENABLE,
                    TORQUE_DISABLE,
                    f"disable torque for servo ID {servo_id}",
                )
                touched.append(servo_id)
                self._write_two(
                    servo_id,
                    ADDR_GOAL_TORQUE,
                    0,
                    f"zero goal current for servo ID {servo_id}",
                )
                self._write_one(
                    servo_id,
                    ADDR_MODE,
                    MODE_CONSTANT_CURRENT,
                    f"select current mode for servo ID {servo_id}",
                )
                actual_mode = self._read_one(
                    servo_id,
                    ADDR_MODE,
                    f"verify current mode for servo ID {servo_id}",
                )
                if actual_mode != MODE_CONSTANT_CURRENT:
                    raise OSError(
                        f"servo ID {servo_id} rejected current mode: "
                        f"read back {actual_mode}"
                    )
            self._current_control_restore = restore
            if enable_torque:
                self.set_current_control_torque_enabled(True)
        except Exception:
            self._current_control_restore = restore
            self._best_effort_disable_current_control(touched)
            raise

    def _make_sync_write(self, address: int, length: int):
        if self._sync_write_factory is None:
            try:
                from scservo_sdk import GroupSyncWrite
            except ImportError as error:
                raise RuntimeError(
                    "Cannot import GroupSyncWrite from scservo_sdk"
                ) from error
            factory = GroupSyncWrite
        else:
            factory = self._sync_write_factory
        return factory(self._port, self._packet, address, length)

    def write_goal_currents(self, currents_raw: Mapping[int, int]) -> None:
        """Write signed currents where positive drives raw encoder angle up."""
        self._require_open()
        if set(currents_raw) != set(self._current_control_restore):
            raise ValueError(
                "current command IDs must exactly match active control IDs"
            )
        group = self._make_sync_write(ADDR_GOAL_TORQUE, 2)
        for servo_id in self.current_control_ids:
            register_current = HLS_TORQUE_REGISTER_POLARITY * int(
                currents_raw[servo_id]
            )
            encoded = encode_sign_bit15(register_current)
            data = [encoded & 0xFF, (encoded >> 8) & 0xFF]
            if not group.addParam(servo_id, data):
                raise OSError(f"cannot queue current for servo ID {servo_id}")
        result = group.txPacket()
        if result != self._comm_success:
            raise OSError(f"current synchronous write failed: result={result}")

    def set_current_control_torque_enabled(self, enabled: bool) -> None:
        """Enable or disable torque without leaving current-control mode."""
        self._require_open()
        if not self._current_control_restore:
            raise RuntimeError("current control is not active")
        if not enabled:
            self.write_goal_currents(
                {servo_id: 0 for servo_id in self.current_control_ids}
            )
        value = TORQUE_ENABLE if enabled else TORQUE_DISABLE
        action = "enable" if enabled else "disable"
        for servo_id in self.current_control_ids:
            self._write_one(
                servo_id,
                ADDR_TORQUE_ENABLE,
                value,
                f"{action} torque for servo ID {servo_id}",
            )

    def read_health(self, servo_id: int) -> ServoHealth:
        if int(servo_id) not in self.servo_ids:
            raise ValueError("servo ID must be on the configured bus")
        voltage = self._read_one(
            servo_id, ADDR_PRESENT_VOLTAGE, "read voltage"
        )
        temperature = self._read_one(
            servo_id, ADDR_PRESENT_TEMPERATURE, "read temperature"
        )
        status = self._read_one(servo_id, ADDR_STATUS, "read status")
        current = self._read_two(
            servo_id, ADDR_PRESENT_CURRENT, "read current"
        )
        return ServoHealth(
            voltage_v=0.1 * voltage,
            temperature_c=temperature,
            status=status,
            current_raw=decode_sign_bit15(current),
        )

    def _best_effort_disable_current_control(
        self,
        servo_ids: Sequence[int] | None = None,
        *,
        torque_off_first: bool = False,
    ) -> None:
        ids = tuple(servo_ids or self.current_control_ids)
        if not ids or self._port is None or self._packet is None:
            self._current_control_restore = {}
            return
        if torque_off_first:
            for servo_id in ids:
                try:
                    self._write_one(
                        servo_id,
                        ADDR_TORQUE_ENABLE,
                        TORQUE_DISABLE,
                        f"immediately disable torque for servo ID {servo_id}",
                    )
                except Exception as error:
                    self._logger(str(error))
        try:
            active_ids = tuple(
                servo_id
                for servo_id in ids
                if servo_id in self._current_control_restore
            )
            if active_ids:
                self.write_goal_currents(
                    {servo_id: 0 for servo_id in active_ids}
                )
        except Exception as error:
            self._logger(f"Cannot zero HLS current during cleanup: {error}")
        for servo_id in ids:
            try:
                self._write_one(
                    servo_id,
                    ADDR_TORQUE_ENABLE,
                    TORQUE_DISABLE,
                    f"disable torque for servo ID {servo_id}",
                )
            except Exception as error:
                self._logger(str(error))
            state = self._current_control_restore.get(servo_id)
            if state is None:
                continue
            try:
                self._write_one(
                    servo_id,
                    ADDR_MODE,
                    state.mode,
                    f"restore mode for servo ID {servo_id}",
                )
                self._write_two(
                    servo_id,
                    ADDR_GOAL_TORQUE,
                    state.goal_torque_raw,
                    f"restore goal torque for servo ID {servo_id}",
                )
            except Exception as error:
                self._logger(str(error))
        self._current_control_restore = {}

    def disable_current_control(
        self, *, torque_off_first: bool = False
    ) -> None:
        self._best_effort_disable_current_control(
            torque_off_first=torque_off_first
        )

    def close(self) -> None:
        self._best_effort_disable_current_control()
        if self._port is not None:
            self._port.closePort()
        self._port = None
        self._packet = None
        self._group = None
        self._comm_success = None

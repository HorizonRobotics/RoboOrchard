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
import asyncio
import inspect
import threading
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any, Protocol

from robo_orchard_revo2_ros2.kinematics import (
    NORMALIZED_MAX,
    REVO2_DOF,
    HandSide,
)

BAUDRATE_ATTR_BY_BPS: dict[int, str] = {
    19200: "Baud19200",
    57600: "Baud57600",
    115200: "Baud115200",
    460800: "Baud460800",
    1000000: "Baud1Mbps",
    2000000: "Baud2Mbps",
    3000000: "Baud3Mbps",
    4000000: "Baud4Mbps",
    5000000: "Baud5Mbps",
}

FINGER_ATTRS: tuple[str, ...] = (
    "Thumb",
    "ThumbAux",
    "Index",
    "Middle",
    "Ring",
    "Pinky",
)


@dataclass(frozen=True)
class Revo2ClientConfig:
    """Connection and initialization options for a single Revo2 hand."""

    serial_port: str = ""
    baudrate: int = 460800
    slave_id: int = 126
    expected_hand_side: HandSide | None = None
    explicit_slave_id: bool = False
    max_current_ma: int = 800
    turbo: bool = True
    io_timeout_s: float = 0.05


@dataclass(frozen=True)
class Revo2DeviceInfo:
    """Device identity reported by the hand after opening transport."""

    serial_port: str
    baudrate: int
    slave_id: int
    serial_number: str = ""
    firmware_version: str = ""
    hand_side: HandSide | None = None


@dataclass(frozen=True)
class Revo2MotorStatus:
    """Normalized 6-motor status frame in BrainCo SDK order."""

    positions: tuple[int, ...]
    speeds: tuple[int, ...]
    currents: tuple[int, ...]
    states: tuple[int, ...]


class Revo2Client(Protocol):
    """Synchronous driver contract used by :class:`Revo2DriverNode`."""

    def connect(self, config: Revo2ClientConfig) -> Revo2DeviceInfo: ...

    def get_motor_status(self) -> Revo2MotorStatus: ...

    def set_finger_positions_and_speeds(
        self, positions: Sequence[int], speed: int
    ) -> None: ...

    def close(self) -> None: ...


def _state_to_int(value: Any) -> int:
    int_val = getattr(value, "int_value", None)
    if int_val is not None:
        return int(int_val)
    return int(value)


def _extract_hand_side(info: Any, sdk_module: Any) -> HandSide | None:
    raw_hand_type = getattr(info, "hand_type", None)
    if raw_hand_type is None:
        return None
    hand_type_cls = getattr(sdk_module, "HandType", None)
    if hand_type_cls is not None:
        if raw_hand_type == getattr(hand_type_cls, "Left", None):
            return "left"
        if raw_hand_type == getattr(hand_type_cls, "Right", None):
            return "right"
    name = str(getattr(raw_hand_type, "name", raw_hand_type)).strip().lower()
    if name in ("left", "handtype.left"):
        return "left"
    if name in ("right", "handtype.right"):
        return "right"
    int_val = getattr(raw_hand_type, "int_value", None)
    if int_val == 0:
        return "left"
    if int_val == 1:
        return "right"
    return None


def _validate_normalized_positions(positions: Sequence[int]) -> list[int]:
    if len(positions) != REVO2_DOF:
        raise ValueError(
            f"Expected {REVO2_DOF} finger positions, got {len(positions)}"
        )
    return [min(max(int(pos), 0), NORMALIZED_MAX) for pos in positions]


class FakeRevo2Client:
    """In-memory Revo2 client for ``use_fake:=true`` bring-up and testing."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._connected = False
        self._positions: list[int] = [0] * REVO2_DOF
        self._speeds: list[int] = [0] * REVO2_DOF
        self._currents: list[int] = [0] * REVO2_DOF
        self._states: list[int] = [0] * REVO2_DOF
        self._info: Revo2DeviceInfo | None = None

    def connect(self, config: Revo2ClientConfig) -> Revo2DeviceInfo:
        if config.io_timeout_s <= 0.0:
            raise ValueError("io_timeout_s must be positive")
        with self._lock:
            self._connected = True
            self._info = Revo2DeviceInfo(
                serial_port=config.serial_port or "fake://revo2",
                baudrate=config.baudrate,
                slave_id=config.slave_id,
                serial_number=f"FAKE-REVO2-{config.slave_id}",
                firmware_version="fake-2.0.9",
                hand_side=config.expected_hand_side,
            )
            return self._info

    def get_motor_status(self) -> Revo2MotorStatus:
        with self._lock:
            if not self._connected:
                raise RuntimeError("FakeRevo2Client is not connected")
            return Revo2MotorStatus(
                positions=tuple(self._positions),
                speeds=tuple(self._speeds),
                currents=tuple(self._currents),
                states=tuple(self._states),
            )

    def set_finger_positions_and_speeds(
        self, positions: Sequence[int], speed: int
    ) -> None:
        if not 1 <= int(speed) <= NORMALIZED_MAX:
            raise ValueError(f"speed must be within [1, {NORMALIZED_MAX}]")
        target = _validate_normalized_positions(positions)
        with self._lock:
            if not self._connected:
                raise RuntimeError("FakeRevo2Client is not connected")
            self._positions = target
            self._speeds = [0] * REVO2_DOF

    def close(self) -> None:
        with self._lock:
            self._connected = False


class StarkRevo2Client:
    """Serialize async ``bc_stark_sdk`` Modbus RS-485 calls on one worker loop.

    All SDK coroutines run on a single dedicated background event loop so
    half-duplex RS-485 transactions never overlap and ``rclpy`` callbacks
    never block on event-loop setup.
    """

    def __init__(self, sdk_module: Any | None = None) -> None:
        if sdk_module is None:
            from bc_stark_sdk import main_mod as sdk_module
        self._sdk = sdk_module
        self._io_lock = threading.Lock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._ctx: Any | None = None
        self._slave_id: int = 126
        self._timeout_s: float = 0.05

    def _ensure_loop(self) -> asyncio.AbstractEventLoop:
        if self._loop is not None and self._loop.is_running():
            return self._loop
        ready = threading.Event()
        holder: dict[str, asyncio.AbstractEventLoop] = {}

        def _run() -> None:
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            holder["loop"] = loop
            ready.set()
            loop.run_forever()
            pending = asyncio.all_tasks(loop)
            for task in pending:
                task.cancel()
            if pending:
                loop.run_until_complete(
                    asyncio.gather(*pending, return_exceptions=True)
                )
            loop.close()

        thread = threading.Thread(
            target=_run, name="revo2_stark_io", daemon=True
        )
        thread.start()
        if not ready.wait(timeout=2.0) or "loop" not in holder:
            raise RuntimeError("Failed to start Revo2 asyncio I/O loop")
        self._loop = holder["loop"]
        self._thread = thread
        return self._loop

    def _run_coro(self, coro: Any, timeout_s: float) -> Any:
        loop = self._ensure_loop()
        future = asyncio.run_coroutine_threadsafe(coro, loop)
        return future.result(timeout=timeout_s)

    def _resolve_baudrate(self, baudrate_bps: int) -> Any:
        attr = BAUDRATE_ATTR_BY_BPS.get(int(baudrate_bps))
        if attr is None:
            supported = sorted(BAUDRATE_ATTR_BY_BPS.keys())
            raise ValueError(
                f"Unsupported Revo2 baudrate {baudrate_bps}; "
                f"expected one of {supported}"
            )
        return getattr(self._sdk.Baudrate, attr)

    @staticmethod
    def _coerce_detected_baudrate(
        raw_baud: Any, default_baudrate_enum: Any
    ) -> Any:
        if raw_baud is None:
            return default_baudrate_enum
        if hasattr(raw_baud, "to_bps") or isinstance(raw_baud, str):
            return raw_baud
        return BAUDRATE_ATTR_BY_BPS.get(int(raw_baud), default_baudrate_enum)

    @classmethod
    def _unpack_auto_detect(
        cls,
        detected: Any,
        default_baudrate_enum: Any,
        fallback_slave_id: int,
    ) -> tuple[str, Any, int]:
        if isinstance(detected, Sequence) and not isinstance(
            detected, (str, bytes)
        ):
            if (
                len(detected) == 4
                and isinstance(detected[1], str)
                and not hasattr(detected[0], "port_name")
            ):
                _protocol, port_name, raw_baud, raw_slave = detected
                if not port_name:
                    raise RuntimeError("No Modbus Revo2 device auto-detected")
                baud_enum = cls._coerce_detected_baudrate(
                    raw_baud, default_baudrate_enum
                )
                return str(port_name), baud_enum, int(raw_slave)
            if len(detected) == 3 and isinstance(detected[0], str):
                port_name, raw_baud, raw_slave = detected
                if not port_name:
                    raise RuntimeError("No Modbus Revo2 device auto-detected")
                baud_enum = cls._coerce_detected_baudrate(
                    raw_baud, default_baudrate_enum
                )
                return str(port_name), baud_enum, int(raw_slave)
            if not detected:
                raise RuntimeError("No Modbus Revo2 device auto-detected")
            first = detected[0]
            if hasattr(first, "port_name"):
                return (
                    str(first.port_name),
                    getattr(first, "baudrate", default_baudrate_enum),
                    int(getattr(first, "slave_id", fallback_slave_id)),
                )
        if hasattr(detected, "port_name"):
            return (
                str(detected.port_name),
                getattr(detected, "baudrate", default_baudrate_enum),
                int(getattr(detected, "slave_id", fallback_slave_id)),
            )
        raise RuntimeError("No Modbus Revo2 device auto-detected")

    async def _close_ctx_async(self, ctx: Any) -> None:
        if ctx is None:
            return
        try:
            close_res = self._sdk.modbus_close(ctx)
            if inspect.isawaitable(close_res):
                await close_res
        except Exception:
            pass

    async def _connect_async(
        self, config: Revo2ClientConfig
    ) -> Revo2DeviceInfo:
        if self._ctx is not None:
            old_ctx = self._ctx
            self._ctx = None
            await self._close_ctx_async(old_ctx)

        baud_enum = self._resolve_baudrate(config.baudrate)
        port_name = config.serial_port.strip()
        slave_id = int(config.slave_id)
        if not port_name:
            detected = await self._sdk.auto_detect_modbus_revo2(None, True)
            port_name, detected_baud, detected_slave = (
                self._unpack_auto_detect(detected, baud_enum, slave_id)
            )
            if isinstance(detected_baud, str):
                baud_enum = getattr(self._sdk.Baudrate, detected_baud)
            elif detected_baud is not None:
                baud_enum = detected_baud
            if config.explicit_slave_id and slave_id > 0:
                if detected_slave > 0 and detected_slave != slave_id:
                    raise RuntimeError(
                        f"Auto-detected Revo2 on {port_name} has "
                        f"slave_id={detected_slave}, expected "
                        f"explicit slave_id={slave_id}"
                    )
            elif detected_slave > 0:
                slave_id = detected_slave

        ctx = await self._sdk.modbus_open(port_name, baud_enum)
        try:
            info = await ctx.get_device_info(slave_id)
            reported_side = _extract_hand_side(info, self._sdk)
            if (
                config.expected_hand_side is not None
                and reported_side is not None
                and reported_side != config.expected_hand_side
            ):
                raise RuntimeError(
                    f"Connected Revo2 on {port_name} (slave={slave_id}) "
                    f"reports hand_type='{reported_side}', expected "
                    f"hand_side='{config.expected_hand_side}'"
                )
            await ctx.set_finger_unit_mode(
                slave_id, self._sdk.FingerUnitMode.Normalized
            )
            if config.max_current_ma > 0:
                current_ma = int(config.max_current_ma)
                finger_id_cls = getattr(self._sdk, "FingerId", None)
                set_max_fn = getattr(ctx, "set_finger_max_current", None)
                if finger_id_cls is not None and callable(set_max_fn):
                    for attr in FINGER_ATTRS:
                        fid = getattr(finger_id_cls, attr, None)
                        if fid is not None:
                            await set_max_fn(slave_id, fid, current_ma)
            set_turbo_fn = getattr(ctx, "set_turbo_mode_enabled", None)
            if callable(set_turbo_fn):
                await set_turbo_fn(slave_id, bool(config.turbo))
        except Exception:
            await self._close_ctx_async(ctx)
            raise

        self._ctx = ctx
        self._slave_id = slave_id
        to_bps = getattr(baud_enum, "to_bps", None)
        resolved_bps = int(to_bps()) if callable(to_bps) else config.baudrate
        return Revo2DeviceInfo(
            serial_port=port_name,
            baudrate=resolved_bps,
            slave_id=slave_id,
            serial_number=str(getattr(info, "serial_number", "") or ""),
            firmware_version=str(getattr(info, "firmware_version", "") or ""),
            hand_side=reported_side,
        )

    def connect(self, config: Revo2ClientConfig) -> Revo2DeviceInfo:
        if config.io_timeout_s <= 0.0:
            raise ValueError("io_timeout_s must be positive")
        with self._io_lock:
            self._timeout_s = float(config.io_timeout_s)
            return self._run_coro(
                self._connect_async(config),
                timeout_s=max(self._timeout_s, 3.0),
            )

    async def _poll_async(self) -> Revo2MotorStatus:
        if self._ctx is None:
            raise RuntimeError("StarkRevo2Client is not connected")
        status = await self._ctx.get_motor_status(self._slave_id)
        positions = tuple(int(v) for v in status.positions)
        speeds = tuple(int(v) for v in status.speeds)
        currents = tuple(int(v) for v in status.currents)
        states = tuple(_state_to_int(v) for v in status.states)
        for label, values in (
            ("positions", positions),
            ("speeds", speeds),
            ("currents", currents),
            ("states", states),
        ):
            if len(values) != REVO2_DOF:
                raise RuntimeError(
                    f"Expected {REVO2_DOF} motor {label}, got {len(values)}"
                )
        return Revo2MotorStatus(
            positions=positions,
            speeds=speeds,
            currents=tuple(currents),
            states=states,
        )

    def get_motor_status(self) -> Revo2MotorStatus:
        with self._io_lock:
            return self._run_coro(
                self._poll_async(), timeout_s=self._timeout_s
            )

    async def _command_speeds_async(
        self, positions: list[int], speed: int
    ) -> None:
        if self._ctx is None:
            raise RuntimeError("StarkRevo2Client is not connected")
        await self._ctx.set_finger_positions_and_speeds(
            self._slave_id,
            positions,
            [int(speed)] * REVO2_DOF,
        )

    def set_finger_positions_and_speeds(
        self, positions: Sequence[int], speed: int
    ) -> None:
        clamped_speed = min(max(int(speed), 1), NORMALIZED_MAX)
        target = _validate_normalized_positions(positions)
        with self._io_lock:
            self._run_coro(
                self._command_speeds_async(target, clamped_speed),
                timeout_s=self._timeout_s,
            )

    def close(self) -> None:
        with self._io_lock:
            ctx = self._ctx
            self._ctx = None
            loop = self._loop
            thread = self._thread
            self._loop = None
            self._thread = None

            if ctx is not None:
                try:
                    res = self._sdk.modbus_close(ctx)
                    if (
                        inspect.isawaitable(res)
                        and loop is not None
                        and loop.is_running()
                    ):
                        asyncio.run_coroutine_threadsafe(res, loop).result(
                            timeout=2.0
                        )
                except Exception:
                    pass

            if loop is not None and loop.is_running():
                loop.call_soon_threadsafe(loop.stop)
            if thread is not None and thread.is_alive():
                thread.join(timeout=2.0)

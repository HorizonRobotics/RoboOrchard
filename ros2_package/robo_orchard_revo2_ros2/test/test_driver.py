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

import threading
from types import SimpleNamespace

import pytest

from robo_orchard_revo2_ros2.driver import (
    FINGER_ATTRS,
    FakeRevo2Client,
    Revo2ClientConfig,
    StarkRevo2Client,
)


class _MockBaudrate:
    def __init__(self, bps: int) -> None:
        self._bps = bps

    def to_bps(self) -> int:
        return self._bps


class _MockDeviceContext:
    def __init__(self) -> None:
        self.calls: list[tuple] = []
        self.thread_ids: set[int] = set()
        self.positions = [100, 200, 300, 400, 500, 600]

    def __init_hand_type(self):
        return getattr(self, "hand_type", None)

    async def get_device_info(self, slave_id: int):
        self.thread_ids.add(threading.get_ident())
        self.calls.append(("get_device_info", slave_id))
        return SimpleNamespace(
            serial_number=f"SN-{slave_id}",
            firmware_version="2.4.1",
            hand_type=self.__init_hand_type(),
        )

    async def set_finger_unit_mode(self, slave_id: int, mode):
        self.thread_ids.add(threading.get_ident())
        self.calls.append(("set_finger_unit_mode", slave_id, mode))

    async def set_finger_max_current(
        self, slave_id: int, finger_id: str, current_ma: int
    ):
        self.thread_ids.add(threading.get_ident())
        self.calls.append(
            ("set_finger_max_current", slave_id, finger_id, int(current_ma))
        )

    async def set_turbo_mode_enabled(self, slave_id: int, enabled: bool):
        self.thread_ids.add(threading.get_ident())
        self.calls.append(("set_turbo_mode_enabled", slave_id, bool(enabled)))

    async def get_motor_status(self, slave_id: int):
        self.thread_ids.add(threading.get_ident())
        self.calls.append(("get_motor_status", slave_id))
        return SimpleNamespace(
            positions=list(self.positions),
            speeds=[10, -10, 0, 20, -20, 30],
            currents=[5, 6, 7, 8, 9, 10],
            states=[SimpleNamespace(int_value=1)] * 6,
        )

    async def set_finger_positions_and_speeds(
        self, slave_id: int, positions: list[int], speeds: list[int]
    ):
        self.thread_ids.add(threading.get_ident())
        self.positions = list(positions)
        self.calls.append(
            (
                "set_finger_positions_and_speeds",
                slave_id,
                list(positions),
                list(speeds),
            )
        )


def _make_mock_sdk(ctx: _MockDeviceContext, detected=None):
    closed_contexts: list = []
    opened_args: list = []

    async def modbus_open(port_name: str, baudrate):
        opened_args.append((port_name, baudrate))
        return ctx

    def modbus_close(client):
        closed_contexts.append(client)

    async def auto_detect_modbus_revo2(port_name=None, quick=True):
        return detected

    sdk = SimpleNamespace(
        Baudrate=SimpleNamespace(
            Baud19200=_MockBaudrate(19200),
            Baud57600=_MockBaudrate(57600),
            Baud115200=_MockBaudrate(115200),
            Baud460800=_MockBaudrate(460800),
            Baud1Mbps=_MockBaudrate(1000000),
            Baud2Mbps=_MockBaudrate(2000000),
            Baud3Mbps=_MockBaudrate(3000000),
            Baud4Mbps=_MockBaudrate(4000000),
            Baud5Mbps=_MockBaudrate(5000000),
        ),
        FingerUnitMode=SimpleNamespace(Normalized="NORMALIZED"),
        FingerId=SimpleNamespace(**{attr: attr for attr in FINGER_ATTRS}),
        HandType=SimpleNamespace(Left="LEFT", Right="RIGHT"),
        StarkProtocolType=SimpleNamespace(Modbus="MODBUS"),
        modbus_open=modbus_open,
        modbus_close=modbus_close,
        auto_detect_modbus_revo2=auto_detect_modbus_revo2,
        opened_args=opened_args,
        closed_contexts=closed_contexts,
    )
    return sdk


def test_fake_revo2_client_lifecycle() -> None:
    client = FakeRevo2Client()
    with pytest.raises(RuntimeError):
        client.get_motor_status()

    info = client.connect(Revo2ClientConfig(slave_id=127))
    assert info.slave_id == 127
    client.set_finger_positions_and_speeds(
        [100, 200, 300, 400, 500, 1200], 800
    )
    status = client.get_motor_status()
    assert status.positions == (100, 200, 300, 400, 500, 1000)

    with pytest.raises(ValueError, match="speed"):
        client.set_finger_positions_and_speeds([0] * 6, 0)

    client.close()
    with pytest.raises(RuntimeError):
        client.get_motor_status()


def test_stark_revo2_client_serializes_async_calls_on_background_thread() -> (
    None
):
    ctx = _MockDeviceContext()
    sdk = _make_mock_sdk(ctx)
    client = StarkRevo2Client(sdk_module=sdk)
    try:
        info = client.connect(
            Revo2ClientConfig(
                serial_port="/dev/ttyUSB0",
                baudrate=460800,
                slave_id=126,
                max_current_ma=800,
                turbo=True,
            )
        )
        assert info.serial_port == "/dev/ttyUSB0"
        assert info.baudrate == 460800
        assert info.slave_id == 126
        assert info.serial_number == "SN-126"
        assert info.firmware_version == "2.4.1"

        client.set_finger_positions_and_speeds(
            [150, 800, 300, 300, 300, 300], 800
        )
        status = client.get_motor_status()
        assert status.positions == (150, 800, 300, 300, 300, 300)
        assert status.states == (1, 1, 1, 1, 1, 1)

        assert len(ctx.thread_ids) == 1
        assert threading.get_ident() not in ctx.thread_ids
        assert (
            "set_finger_unit_mode",
            126,
            "NORMALIZED",
        ) in ctx.calls
        for attr in FINGER_ATTRS:
            assert ("set_finger_max_current", 126, attr, 800) in ctx.calls
        assert ("set_turbo_mode_enabled", 126, True) in ctx.calls
        assert (
            "set_finger_positions_and_speeds",
            126,
            [150, 800, 300, 300, 300, 300],
            [800] * 6,
        ) in ctx.calls
    finally:
        client.close()

    assert sdk.closed_contexts == [ctx]


def test_stark_revo2_client_auto_detect_4tuple_and_guards() -> None:
    ctx = _MockDeviceContext()
    ctx.hand_type = "RIGHT"
    detected_4tuple = ("MODBUS", "/dev/ttyUSB1", _MockBaudrate(1000000), 127)
    sdk = _make_mock_sdk(ctx, detected=detected_4tuple)
    client = StarkRevo2Client(sdk_module=sdk)
    try:
        info = client.connect(
            Revo2ClientConfig(
                serial_port="",
                baudrate=460800,
                slave_id=127,
                expected_hand_side="right",
                explicit_slave_id=False,
            )
        )
        assert info.serial_port == "/dev/ttyUSB1"
        assert info.baudrate == 1000000
        assert info.slave_id == 127
        assert info.hand_side == "right"

        # Explicit slave_id mismatch during auto-detect must fail closed.
        with pytest.raises(RuntimeError, match="expected explicit slave_id"):
            client.connect(
                Revo2ClientConfig(
                    serial_port="",
                    baudrate=460800,
                    slave_id=126,
                    expected_hand_side="right",
                    explicit_slave_id=True,
                )
            )

        # Mismatched hardware HandType must fail closed and close transport.
        with pytest.raises(RuntimeError, match="hand_type='right'"):
            client.connect(
                Revo2ClientConfig(
                    serial_port="/dev/ttyUSB1",
                    baudrate=460800,
                    slave_id=127,
                    expected_hand_side="left",
                )
            )
    finally:
        client.close()


def test_stark_revo2_client_rejects_invalid_baudrate() -> None:
    ctx = _MockDeviceContext()
    sdk = _make_mock_sdk(ctx)
    client = StarkRevo2Client(sdk_module=sdk)
    try:
        with pytest.raises(ValueError, match="Unsupported Revo2 baudrate"):
            client.connect(
                Revo2ClientConfig(serial_port="/dev/ttyUSB0", baudrate=9600)
            )
    finally:
        client.close()

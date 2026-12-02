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
import time
import types
from collections import deque
from contextlib import contextmanager
from pathlib import Path
from unittest import mock

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from robo_orchard_teleop_ros2.bridge.feetech import (  # noqa: E402
    protocol,
    reader,
)
from robo_orchard_teleop_ros2.bridge.feetech.friction_assist import (  # noqa: E402
    MAX_COMMAND_RAW,
    AssistHealthLimits,
    FrictionAssistController,
    validate_health,
)
from robo_orchard_teleop_ros2.bridge.feetech.reader import (  # noqa: E402
    AngleSnapshot,
    ServoControlState,
    ServoHealth,
)


def _status_packet(
    servo_id: int, data: list[int] | tuple[int, ...] = (), error: int = 0
) -> list[int]:
    body = [servo_id, len(data) + 2, error, *data]
    return [255, 255, *body, (~sum(body)) & 255]


class _FakePacketHandler:
    """Minimal PacketHandler double matching scservo_sdk's wire contract."""

    def __init__(self, _endianness: int) -> None:
        self.tx_rx_responses: deque[tuple[list[int] | None, int, int]] = (
            deque()
        )
        self.rx_responses: deque[tuple[list[int], int]] = deque()

    def txRxPacket(self, _port, _request: list[int]):  # noqa: N802
        return self.tx_rx_responses.popleft()

    def rxPacket(self, _port):  # noqa: N802
        return self.rx_responses.popleft()


def _install_fake_scservo_sdk():
    scservo_def = types.ModuleType("scservo_sdk.scservo_def")
    scservo_def.BROADCAST_ID = 0xFE
    scservo_def.COMM_SUCCESS = 0
    scservo_def.COMM_RX_CORRUPT = -6
    scservo_def.INST_READ = 2

    sdk = types.ModuleType("scservo_sdk")
    sdk.PacketHandler = _FakePacketHandler
    sdk.COMM_SUCCESS = 0
    sdk.scservo_def = scservo_def
    return {"scservo_sdk": sdk, "scservo_sdk.scservo_def": scservo_def}


def test_checked_packet_handler_validates_read_and_write_reply_lengths():
    with mock.patch.dict(sys.modules, _install_fake_scservo_sdk()):
        handler = protocol.checked_packet_handler(0)

        # Read 1 byte at address 63 on servo 3: valid 1-byte payload succeeds,
        # corrupted 2-byte payload fails with COMM_RX_CORRUPT (-6).
        read_req = [0xFF, 0xFF, 3, 4, 2, 63, 1, 0]
        handler.tx_rx_responses.append((_status_packet(3, [33]), 0, 0))
        assert handler.txRxPacket(None, read_req)[1] == 0

        handler.tx_rx_responses.append((_status_packet(3, [33, 8]), 0, 0))
        assert handler.txRxPacket(None, read_req)[1] == -6

        # Write ack must carry an empty payload.
        write_req = [0xFF, 0xFF, 3, 4, 3, 40, 0, 0]
        handler.tx_rx_responses.append((_status_packet(3, [0]), 0, 0))
        assert handler.txRxPacket(None, write_req)[1] == -6

        # Synchronous readRx skips other servo IDs and checks payload length.
        handler.rx_responses.append((_status_packet(4, [1, 2]), 0))
        handler.rx_responses.append((_status_packet(3, [0, 8]), 0))
        assert handler.readRx(None, 3, 2) == ([0, 8], 0, 0)

        handler.rx_responses.append((_status_packet(3, [0]), 0))
        assert handler.readRx(None, 3, 2) == ([], -6, 0)


class _BusSim:
    """In-memory servo register bus for ServoAngleReader verification."""

    def __init__(self, servo_ids=(1, 2)):
        self.closed = False
        self.registers = {
            sid: {
                33: 0,  # mode
                40: 1,  # torque_enable
                44: 500,  # goal_torque
                55: 1,  # lock
                56: 1024 * sid,  # position
                62: 120,  # 12.0V
                63: 32,  # 32C
                65: 0,  # status
                69: 15,  # current
            }
            for sid in servo_ids
        }
        self.write_log: list[tuple[int, int, int]] = []

    def openPort(self):  # noqa: N802
        return True

    def setBaudRate(self, _baudrate):  # noqa: N802
        return True

    def closePort(self):  # noqa: N802
        self.closed = True


class _BusPacket:
    def __init__(self, _endian):
        pass

    def ping(self, port: _BusSim, servo_id: int):
        if servo_id not in port.registers:
            return 0, -1, 0
        return 4106, 0, 0

    def read1ByteTxRx(self, port: _BusSim, servo_id: int, address: int):  # noqa: N802
        return port.registers[servo_id][address], 0, 0

    def read2ByteTxRx(self, port: _BusSim, servo_id: int, address: int):  # noqa: N802
        return port.registers[servo_id][address], 0, 0

    def write1ByteTxRx(  # noqa: N802
        self, port: _BusSim, servo_id: int, address: int, value: int
    ):
        port.registers[servo_id][address] = value
        port.write_log.append((servo_id, address, value))
        return 0, 0

    def write2ByteTxRx(  # noqa: N802
        self, port: _BusSim, servo_id: int, address: int, value: int
    ):
        port.registers[servo_id][address] = value
        port.write_log.append((servo_id, address, value))
        return 0, 0


class _BusSyncRead:
    def __init__(self, port: _BusSim, _packet, address: int, length: int):
        self.port = port
        self.address = address
        self.length = length
        self.ids: list[int] = []

    def addParam(self, servo_id: int):  # noqa: N802
        self.ids.append(servo_id)
        return True

    def txRxPacket(self):  # noqa: N802
        return 0

    def isAvailable(self, servo_id: int, _address: int, _length: int):  # noqa: N802
        return servo_id in self.port.registers

    def getData(self, servo_id: int, address: int, _length: int):  # noqa: N802
        return self.port.registers[servo_id][address]


class _BusSyncWrite:
    def __init__(self, port: _BusSim, _packet, address: int, _length: int):
        self.port = port
        self.address = address
        self.staged: dict[int, int] = {}

    def addParam(self, servo_id: int, data: list[int]):  # noqa: N802
        self.staged[servo_id] = data[0] | (data[1] << 8)
        return True

    def txPacket(self):  # noqa: N802
        for sid, value in self.staged.items():
            self.port.registers[sid][self.address] = value
            self.port.write_log.append((sid, self.address, value))
        return 0


def test_reader_angle_calibration_and_current_control_lifecycle(monkeypatch):
    assert reader.raw_to_radians(1024) == pytest.approx(math.pi / 2.0)
    assert reader.raw_to_radians(0x8000 | 1024) == pytest.approx(
        -math.pi / 2.0
    )
    assert reader.calibrate_position(
        math.pi + 0.2, -1.0, math.pi
    ) == pytest.approx(-0.2)

    bus = _BusSim(servo_ids=(1, 11))
    monkeypatch.setattr(
        reader,
        "import_sdk",
        lambda: (lambda _dev: bus, _BusPacket, _BusSyncRead, 0),
    )
    dev = reader.ServoAngleReader(
        "/dev/ttyUSB0",
        1_000_000,
        [1, 11],
        disable_torque_on_start=True,
        sync_write_factory=_BusSyncWrite,
    )
    dev.open()
    assert bus.registers[1][40] == 0
    assert bus.registers[11][40] == 0

    snap = dev.read_snapshot()
    assert snap is not None
    assert set(snap.positions_rad) == {1, 11}

    # Enter current control, apply signed current, and verify clean restore.
    dev.enable_current_control([1], enable_torque=False)
    assert bus.registers[1][33] == 2
    assert bus.registers[1][44] == 0
    # Positive command drives raw encoder up (register polarity = -1).
    dev.write_goal_currents({1: 25})
    assert (
        reader.decode_sign_bit15(bus.registers[1][44])
        == 25 * reader.HLS_TORQUE_REGISTER_POLARITY
    )
    dev.set_current_control_torque_enabled(True)
    assert bus.registers[1][40] == 1

    dev.disable_current_control(torque_off_first=True)
    assert bus.registers[1][40] == 0
    assert bus.registers[1][33] == 0
    assert bus.registers[1][44] == 500
    dev.close()
    assert bus.closed


def test_friction_assist_controller_activation_and_overspeed_fault():
    controller = FrictionAssistController(
        (1, 2),
        assist_hz=100.0,
        dither_raw=[100, 100],
        max_speed_deg_s=200.0,
        assist_config={1: (20, -20), 2: (20, -20)},
    )
    with pytest.raises(ValueError, match="exceeds"):
        FrictionAssistController(
            (1,),
            assist_hz=100.0,
            dither_raw=[MAX_COMMAND_RAW],
            max_speed_deg_s=200.0,
            assist_config={1: (20, -20)},
        )

    # Seed tick never energizes; inactive ticks stay de-energized.
    assert not controller.update({1: 0.0, 2: 0.0}, 0.0, True).energize
    assert not controller.update({1: 0.0, 2: 0.0}, 0.01, False).energize

    # Active tick with dither energizes with alternating opposite-phase dither.
    active_decision = controller.update({1: 0.0, 2: 0.0}, 0.02, True)
    assert active_decision.energize
    assert active_decision.commands[1] == -active_decision.commands[2]

    # Two consecutive overspeed samples while energized trigger a fault.
    controller.update({1: 0.5, 2: 0.0}, 0.03, True)
    fault_decision = controller.update({1: 1.0, 2: 0.0}, 0.04, True)
    assert not fault_decision.energize
    assert fault_decision.fault is not None

    validate_health(
        AssistHealthLimits(),
        ServoHealth(
            voltage_v=12.0, temperature_c=30, status=0, current_raw=20
        ),
    )
    with pytest.raises(RuntimeError):
        validate_health(
            AssistHealthLimits(),
            ServoHealth(
                voltage_v=12.0, temperature_c=30, status=0, current_raw=450
            ),
        )


class _Logger:
    def __init__(self):
        self.records: list[tuple[str, str]] = []

    def info(self, msg, **_kwargs):
        self.records.append(("info", str(msg)))

    def warning(self, msg, **_kwargs):
        self.records.append(("warning", str(msg)))

    def error(self, msg, **_kwargs):
        self.records.append(("error", str(msg)))


class _StubNode:
    overrides: dict = {}

    def __init__(self, name: str, **_kwargs):
        self.node_name = name
        self._parameters = {}
        self._logger = _Logger()
        self.subscriptions: list[tuple[str, object]] = []
        self.publishers: list[tuple[str, object]] = []
        self.services: list[str] = []
        self.timers: list[tuple[float, object]] = []

    def declare_parameter(self, name: str, default_value, descriptor=None):
        self._parameters[name] = type(self).overrides.get(name, default_value)

    def get_parameter(self, name: str):
        return types.SimpleNamespace(value=self._parameters[name])

    def create_publisher(self, _msg_type, topic: str, _qos):
        pub = types.SimpleNamespace(
            messages=[], publish=lambda m: pub.messages.append(m)
        )
        self.publishers.append((topic, pub))
        return pub

    def create_subscription(self, _msg_type, topic: str, callback, _depth):
        self.subscriptions.append((topic, callback))
        return object()

    def create_service(self, _srv_type, name: str, _callback):
        self.services.append(name)
        return object()

    def create_timer(self, period_s: float, callback):
        self.timers.append((period_s, callback))
        return object()

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(to_msg=lambda: "stamp")
        )


class _JointState:
    def __init__(
        self,
        name: list[str] | None = None,
        position: list[float] | None = None,
        effort: list[float] | None = None,
    ) -> None:
        self.header = types.SimpleNamespace(stamp=None)
        self.name = list(name or [])
        self.position = list(position or [])
        self.effort = list(effort or [])


class _TeleopActivationState:
    UNAVAILABLE = 0
    INACTIVE = 1
    ACTIVE = 2
    PENDING = 3

    def __init__(self, state: int = 1):
        self.state = state


def _ros_stubs():
    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda *a, **kw: None
    rclpy.shutdown = lambda *a, **kw: None
    rclpy.spin = lambda *a, **kw: None
    rclpy.ok = lambda: True

    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = _StubNode
    rclpy_exec = types.ModuleType("rclpy.executors")
    rclpy_exec.ExternalShutdownException = RuntimeError
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1)
    rclpy_qos.QoSProfile = lambda **kw: types.SimpleNamespace(**kw)

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.JointState = _JointState

    teleop_msgs = types.ModuleType("robo_orchard_teleop_msg_ros2")
    teleop_msgs_msg = types.ModuleType("robo_orchard_teleop_msg_ros2.msg")
    teleop_msgs_msg.TeleopActivationState = _TeleopActivationState

    return {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "rclpy.executors": rclpy_exec,
        "rclpy.qos": rclpy_qos,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "robo_orchard_teleop_msg_ros2": teleop_msgs,
        "robo_orchard_teleop_msg_ros2.msg": teleop_msgs_msg,
    }


def _load_bridge_node_module():
    with mock.patch.dict(sys.modules, _ros_stubs()):
        sys.modules.pop("robo_orchard_teleop_ros2.activation.intent", None)
        sys.modules.pop("robo_orchard_teleop_ros2.bridge.feetech.node", None)
        from robo_orchard_teleop_ros2.bridge.feetech import node as mod

        return mod


class _FakeReader:
    def __init__(self, **kwargs):
        self.servo_ids = tuple(kwargs["servo_ids"])
        self.started_s = time.monotonic()
        self.calls: list[tuple] = []
        self.positions_rad = {sid: 0.1 * sid for sid in self.servo_ids}
        self.next_snapshot_none = False
        self.health = ServoHealth(
            voltage_v=12.0, temperature_c=30, status=0, current_raw=10
        )
        self._seq = 0

    def open(self):
        self.calls.append(("open",))

    def close(self):
        self.calls.append(("close",))

    def read_snapshot(self):
        if self.next_snapshot_none:
            return None
        self._seq += 1
        return AngleSnapshot(
            sequence=self._seq,
            monotonic_time_s=self.started_s + self._seq * 0.005,
            raw_positions={sid: 0 for sid in self.servo_ids},
            positions_rad=dict(self.positions_rad),
        )

    def read_control_state(self, _servo_id):
        return ServoControlState(
            model=4106,
            mode=0,
            torque_enable=0,
            goal_torque_raw=0,
            eeprom_lock=1,
        )

    def clear_stale_current_control(self, servo_id):
        self.calls.append(("clear_stale", servo_id))

    def read_health(self, _servo_id):
        return self.health

    def enable_current_control(self, servo_ids, *, enable_torque=True):
        self.calls.append(("enable", tuple(servo_ids), enable_torque))

    def write_goal_currents(self, currents_raw):
        self.calls.append(("write", dict(currents_raw)))

    def set_current_control_torque_enabled(self, enabled):
        self.calls.append(("torque", bool(enabled)))

    def disable_current_control(self, *, torque_off_first=False):
        self.calls.append(("disable", torque_off_first))


class _Clock:
    def __init__(self, now: float = 0.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now


@contextmanager
def _bridge_node(mod, *, clock: _Clock | None = None, **overrides):
    settings = {"device": "/dev/ttyUSB0"}
    settings.update(overrides)
    readers: list[_FakeReader] = []
    node_clock = clock or _Clock()

    def factory(**kwargs):
        inst = _FakeReader(**kwargs)
        readers.append(inst)
        return inst

    _StubNode.overrides = settings
    try:
        node = mod.FeetechBridgeNode(
            reader_factory=factory, monotonic=node_clock
        )
        yield node, readers
    finally:
        _StubNode.overrides = {}


def test_passive_bridge_publishes_arbitrary_bus_joints_without_activation():
    mod = _load_bridge_node_module()
    servo_ids = [1, 2, 11, 12]
    joint_names = ["r_j1", "r_j2", "l_j1", "l_j2"]
    with _bridge_node(
        mod,
        servo_ids=servo_ids,
        joint_names=joint_names,
        joint_directions=[1.0, -1.0, 1.0, -1.0],
        joint_zero_offsets_rad=[0.0, 0.2, 0.0, 1.2],
        max_consecutive_read_failures=2,
    ) as (node, readers):
        # Passive mode creates no activation subscription and no services.
        assert node.node_name == "feetech_bridge_node"
        assert node.subscriptions == []
        assert node.services == []
        topic, pub = node.publishers[0]
        assert topic == "/feetech_bridge/joint_state"

        node._read_and_publish()
        assert len(pub.messages) == 1
        msg = pub.messages[0]
        assert msg.name == joint_names
        assert msg.position == pytest.approx([0.1, 0.0, 1.1, 0.0])

        # Consecutive read failures disconnect and reconnect cleanly.
        readers[0].next_snapshot_none = True
        node._read_and_publish()
        node._read_and_publish()
        assert ("close",) in readers[0].calls
        node._try_connect()
        assert len(readers) == 2


def test_active_friction_assist_gates_on_activation_and_recovers_on_release():
    mod = _load_bridge_node_module()
    clock = _Clock()
    with _bridge_node(
        mod,
        clock=clock,
        servo_ids=[1, 2],
        joint_names=["j1", "j2"],
        joint_directions=[1.0, 1.0],
        joint_zero_offsets_rad=[0.0, 0.0],
        target_read_hz=200.0,
        friction_assist_enabled=True,
        friction_assist_hz=100.0,
        friction_assist_servo_ids=[1],
        friction_assist_positive_current_raw=[20],
        friction_assist_negative_current_raw=[-20],
        friction_assist_dither_raw=[100],
    ) as (node, readers):
        assert len(node.subscriptions) == 1
        act_topic, act_cb = node.subscriptions[0]
        assert act_topic == "/teleop/activation/state"
        _, pub = node.publishers[0]

        # Arm and activate via shared TopicActivationMonitor.
        act_cb(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        act_cb(_TeleopActivationState(_TeleopActivationState.ACTIVE))

        # Seed tick + active assist tick energizes current control.
        for _ in range(4):
            node._read_and_publish()
        assert ("enable", (1,), False) in readers[0].calls
        assert ("torque", True) in readers[0].calls

        # Stale activation heartbeats de-energize current control fail-closed.
        clock.now = 0.25
        for _ in range(2):
            node._read_and_publish()
        assert ("disable", True) in readers[0].calls
        assert not node._assist_energized

        # Rearm and re-engage before testing health-fault suspension.
        act_cb(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        act_cb(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        for _ in range(4):
            node._read_and_publish()
        assert node._assist_energized

        # Fault on unsafe health sample withholds JointState until release.
        readers[0].health = ServoHealth(
            voltage_v=12.0, temperature_c=65, status=0, current_raw=10
        )
        for _ in range(30):
            act_cb(_TeleopActivationState(_TeleopActivationState.ACTIVE))
            node._read_and_publish()
        assert node._assist_publish_suspended
        count_while_suspended = len(pub.messages)
        node._read_and_publish()
        assert len(pub.messages) == count_while_suspended

        # Continued ACTIVE heartbeats must NOT clear suspension.
        act_cb(_TeleopActivationState(_TeleopActivationState.ACTIVE))
        for _ in range(2):
            node._read_and_publish()
        assert node._assist_publish_suspended
        assert len(pub.messages) == count_while_suspended

        # Releasing activation clears suspension and resumes publication.
        act_cb(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        for _ in range(2):
            node._read_and_publish()
        assert not node._assist_publish_suspended
        node._read_and_publish()
        assert len(pub.messages) > count_while_suspended


def test_external_effort_command_direction_slew_and_timeout():
    mod = _load_bridge_node_module()
    clock = _Clock(1.0)
    with _bridge_node(
        mod,
        clock=clock,
        servo_ids=[8, 18],
        joint_names=["leader_right_gripper", "leader_left_gripper"],
        joint_directions=[1.0, -1.0],
        joint_zero_offsets_rad=[0.0, 0.0],
        target_read_hz=200.0,
        friction_assist_enabled=True,
        friction_assist_hz=100.0,
        friction_assist_servo_ids=[8, 18],
        friction_assist_positive_current_raw=[0, 0],
        friction_assist_negative_current_raw=[0, 0],
        friction_assist_dither_raw=[0, 0],
        effort_command_topic="/feetech_bridge/effort_cmd",
        effort_command_timeout_s=0.1,
        effort_command_max_current_raw=200,
    ) as (node, readers):
        subs = dict(node.subscriptions)
        act_cb = subs["/teleop/activation/state"]
        eff_cb = subs["/feetech_bridge/effort_cmd"]

        act_cb(_TeleopActivationState(_TeleopActivationState.INACTIVE))
        act_cb(_TeleopActivationState(_TeleopActivationState.ACTIVE))

        # Two independent teleop publishers send partial JointState efforts.
        eff_cb(_JointState(name=["leader_right_gripper"], effort=[180.0]))
        eff_cb(_JointState(name=["leader_left_gripper"], effort=[250.0]))

        # Calibrated effort maps by joint_directions into raw encoder-space
        # current (+180 dir=+1 -> +180; +250 dir=-1 -> -200); ServoAngleReader
        # applies HLS_TORQUE_REGISTER_POLARITY when encoding ADDR_GOAL_TORQUE.
        for _ in range(35):
            act_cb(_TeleopActivationState(_TeleopActivationState.ACTIVE))
            node._read_and_publish()
        writes = [c[1] for c in readers[0].calls if c[0] == "write"]
        assert writes[-1] == {8: 180, 18: -200}

        # Stale effort commands expire to zero and de-energize when dither=0.
        clock.now = 1.25
        for _ in range(40):
            act_cb(_TeleopActivationState(_TeleopActivationState.ACTIVE))
            node._read_and_publish()
        assert not node._assist_energized


def test_hls_register_polarity_preserves_wire_level_torque_signs(monkeypatch):
    from robo_orchard_teleop_ros2.bridge.feetech.mapping import (
        gripper_haptic_wall_effort,
    )

    bus = _BusSim(servo_ids=(1, 18))
    monkeypatch.setattr(
        reader,
        "import_sdk",
        lambda: (lambda _dev: bus, _BusPacket, _BusSyncRead, 0),
    )
    dev = reader.ServoAngleReader(
        "/dev/ttyUSB0",
        1_000_000,
        [1, 18],
        disable_torque_on_start=True,
        sync_write_factory=_BusSyncWrite,
    )
    dev.open()
    dev.enable_current_control([1, 18], enable_torque=True)

    # 1. Positive raw velocity (+10 raw assist) encodes -10 into reg 44.
    # 2. Left gripper squeeze (open->closed increases raw rad, teleop_dir=-1,
    #    follower_close_direction=-1) emits negative effort (-220) to open the
    #    leader trigger (decrease raw rad), encoding +220 into reg 44.
    effort = gripper_haptic_wall_effort(
        target_rad=1.0,
        follower_rad=2.0,
        leader_to_follower_direction=-1.0,
        follower_close_direction=-1.0,
        deadband_rad=0.25,
        stiffness_raw_per_rad=730.0,
        max_effort_raw=220.0,
    )
    assert effort == pytest.approx(-220.0)
    dev.write_goal_currents({1: 10, 18: int(round(effort * 1.0))})
    assert reader.decode_sign_bit15(bus.registers[1][44]) == -10
    assert reader.decode_sign_bit15(bus.registers[18][44]) == 220
    dev.close()

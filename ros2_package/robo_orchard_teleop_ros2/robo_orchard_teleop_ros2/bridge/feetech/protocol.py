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
from typing import TYPE_CHECKING, Sequence

if TYPE_CHECKING:
    from scservo_sdk.port_handler import PortHandler
    from scservo_sdk.protocol_packet_handler import protocol_packet_handler


def _matches_response(
    packet: Sequence[int] | None, servo_id: int, payload_length: int
) -> bool:
    return (
        packet is not None
        and len(packet) == payload_length + 6
        and packet[2] == servo_id
        and packet[3] == payload_length + 2
    )


def checked_packet_handler(endianness: int) -> protocol_packet_handler:
    """Validate reply sizes on an SDK instance, not the SDK globally."""
    from scservo_sdk import PacketHandler
    from scservo_sdk.scservo_def import (
        BROADCAST_ID,
        COMM_RX_CORRUPT,
        COMM_SUCCESS,
        INST_READ,
    )

    handler = PacketHandler(endianness)
    original_tx_rx = handler.txRxPacket

    def checked_tx_rx(
        port: PortHandler, request: list[int]
    ) -> tuple[list[int] | None, int, int]:
        response, result, error = original_tx_rx(port, request)
        if result != COMM_SUCCESS or request[2] == BROADCAST_ID:
            return response, result, error
        expected_length = request[6] if request[4] == INST_READ else 0
        if not _matches_response(response, request[2], expected_length):
            return response, COMM_RX_CORRUPT, error
        return response, result, error

    def checked_read_rx(
        port: PortHandler, servo_id: int, length: int
    ) -> tuple[list[int], int, int]:
        while True:
            response, result = handler.rxPacket(port)
            if result != COMM_SUCCESS:
                return [], result, 0
            if response[2] != servo_id:
                continue
            if not _matches_response(response, servo_id, length):
                return [], COMM_RX_CORRUPT, response[4]
            return list(response[5:-1]), COMM_SUCCESS, response[4]

    handler.txRxPacket = checked_tx_rx
    handler.readRx = checked_read_rx
    return handler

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

from robo_orchard_pico_msg_ros2.msg import VRState
from robo_orchard_teleop_msg_ros2.msg import TeleopActivationState
from robo_orchard_teleop_ros2.activation.intent import TopicActivationMonitor

__all__ = [
    "InactiveActivationIntent",
    "TeleopActivationState",
    "TopicActivationIntent",
]


class TopicActivationIntent(TopicActivationMonitor):
    """Adapt activation-state heartbeats to VRTeleOp's intent contract."""

    def is_active(self, _message: VRState) -> bool:
        active, _ = self.status()
        return active

    def is_pressed(self, _message: VRState) -> bool:
        """Return whether a fresh heartbeat reports the control held."""
        return self.is_held()

    def reset(self) -> None:
        """Keep keyboard state when only the teleop session resets."""
        # Fault paths call require_rearm() explicitly when release is required.
        return None


class InactiveActivationIntent:
    """Keep an unselected teleop side inactive."""

    def is_active(self, _message: VRState) -> bool:
        return False

    def is_pressed(self, _message: VRState) -> bool:
        return False

    def reset(self) -> None:
        return None

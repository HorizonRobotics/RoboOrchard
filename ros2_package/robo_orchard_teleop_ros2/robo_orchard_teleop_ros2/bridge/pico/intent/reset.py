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

from collections.abc import Callable
from dataclasses import dataclass
from time import monotonic_ns
from typing import Literal

from robo_orchard_pico_msg_ros2.msg import VRState

__all__ = ["DisabledResetIntent", "ResetIntent"]


@dataclass
class State:
    """Manages the state for long-press reset activation."""

    start_time_ns: int = 0
    is_held: bool = False
    take_action: bool = False


class ResetIntent:
    """Manages the logic for a one-shot reset action on a long-press.

    Detects if a user holds down a specific button (X for left, A for right)
    for a given local monotonic duration. Returns ``True`` for a single frame
    when the threshold is met and will not return ``True`` again until the
    button has been fully released and re-pressed for the duration.
    """

    def __init__(
        self,
        source_type: Literal["X", "A"],
        thresh: float = 2.0,
        *,
        clock_ns: Callable[[], int] = monotonic_ns,
    ):
        self.source_type = source_type
        self.thresh_ns = int(thresh * 1e9)
        self._clock_ns = clock_ns
        self._state = State()

    def _check_reset_trigger(
        self, is_button_pressed: bool, current_time_ns: int
    ) -> bool:
        should_reset_now = False

        if is_button_pressed:
            if not self._state.is_held:
                self._state.is_held = True
                self._state.take_action = False
                self._state.start_time_ns = current_time_ns

            if not self._state.take_action:
                elapsed_duration_ns = (
                    current_time_ns - self._state.start_time_ns
                )
                if elapsed_duration_ns >= self.thresh_ns:
                    should_reset_now = True
                    self._state.take_action = True
        else:
            self._state.is_held = False

        return should_reset_now

    def should_reset(self, msg: VRState) -> bool:
        """Check whether a one-shot reset should trigger on this frame."""
        if self.source_type == "X":
            is_pressed = msg.left_controller.x_button
        elif self.source_type == "A":
            is_pressed = msg.right_controller.a_button
        else:
            raise ValueError(f"Invalid source type: {self.source_type}")

        return self._check_reset_trigger(is_pressed, int(self._clock_ns()))

    def reset(self) -> None:
        """Discard any accumulated hold state."""
        self._state = State()


class DisabledResetIntent:
    """Ignore Pico reset buttons when keyboard input owns reset actions."""

    def should_reset(self, _msg: VRState) -> bool:
        return False

    def reset(self) -> None:
        pass

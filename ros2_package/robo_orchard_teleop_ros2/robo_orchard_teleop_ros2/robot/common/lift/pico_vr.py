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
from typing import Any

from rclpy.node import Node, ParameterDescriptor
from sensor_msgs.msg import JointState

from robo_orchard_pico_msg_ros2.msg import VRState
from robo_orchard_teleop_msg_ros2.msg import ControlMode
from robo_orchard_teleop_ros2.robot.common.pico_utils import (
    node_clock_now_s,
    sanitize_stick_axis,
)


class LiftPicoVRTeleOpNode(Node):
    """Integrate right-stick Y into lift position candidates in meters.

    Targets for the configured lift joint require fresh position feedback and
    remain within a bounded lead of that feedback; ``axis_y_sign`` sets lift
    direction. Candidates are routed by Control Manager, not sent directly to
    hardware.
    """

    DEFAULT_NODE_NAME = "lift_pico_vr_teleop"
    ROBOT_LABEL = "Lift"
    DEFAULT_JOINT_CMD_TOPIC = "/teleop/lift_joint_cmd"
    DEFAULT_JOINT_NAME = "joint1"
    DEFAULT_MAX_POSITION = 0.6
    DEFAULT_TARGET_LEAD_LIMIT = 0.015
    DEFAULT_AXIS_Y_SIGN = -1.0

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(self.DEFAULT_NODE_NAME, **kwargs)

        self.declare_parameter(
            "vr_topic",
            "/pico_bridge/vr_state",
            ParameterDescriptor(description="Input Pico VRState topic."),
        )
        self.declare_parameter(
            "joint_cmd_topic",
            self.DEFAULT_JOINT_CMD_TOPIC,
            ParameterDescriptor(description="Lift override JointState topic."),
        )
        self.declare_parameter(
            "state_topic",
            "/lift/motor_states",
            ParameterDescriptor(description="Input lift JointState topic."),
        )
        self.declare_parameter(
            "control_status_topic",
            "/robot/control/status",
            ParameterDescriptor(description="Control Manager status topic."),
        )
        self.declare_parameter(
            "joint_name",
            self.DEFAULT_JOINT_NAME,
            ParameterDescriptor(
                description="Lift joint name in JointState feedback/command."
            ),
        )
        self.declare_parameter(
            "teleop_frequency_hz",
            30.0,
            ParameterDescriptor(description="Command publish frequency."),
        )
        self.declare_parameter(
            "deadzone",
            0.08,
            ParameterDescriptor(description="Joystick deadzone in [0, 1)."),
        )
        self.declare_parameter(
            "stale_timeout_s",
            0.5,
            ParameterDescriptor(
                description="Timeout for VR input and lift position feedback."
            ),
        )
        self.declare_parameter(
            "min_position",
            0.0,
            ParameterDescriptor(description="Lift lower position bound in m."),
        )
        self.declare_parameter(
            "max_position",
            self.DEFAULT_MAX_POSITION,
            ParameterDescriptor(description="Lift upper position bound in m."),
        )
        self.declare_parameter(
            "position_rate",
            0.08,
            ParameterDescriptor(
                description="Lift target position change rate in m/s."
            ),
        )
        self.declare_parameter(
            "target_lead_limit",
            self.DEFAULT_TARGET_LEAD_LIMIT,
            ParameterDescriptor(
                description=(
                    "Max distance in meters that lift target can lead the "
                    "measured lift position."
                )
            ),
        )
        self.declare_parameter(
            "axis_y_sign",
            self.DEFAULT_AXIS_Y_SIGN,
            ParameterDescriptor(
                description="Sign for right axis_y -> lift position delta."
            ),
        )

        self.vr_topic = str(self.get_parameter("vr_topic").value).strip()
        self.joint_cmd_topic = str(
            self.get_parameter("joint_cmd_topic").value
        ).strip()
        self.state_topic = str(self.get_parameter("state_topic").value).strip()
        self.control_status_topic = str(
            self.get_parameter("control_status_topic").value
        ).strip()
        if not self.vr_topic:
            raise ValueError("vr_topic must not be empty")
        if not self.joint_cmd_topic:
            raise ValueError("joint_cmd_topic must not be empty")
        if not self.state_topic:
            raise ValueError("state_topic must not be empty")
        if not self.control_status_topic:
            raise ValueError("control_status_topic must not be empty")

        self.joint_name = str(self.get_parameter("joint_name").value).strip()
        if not self.joint_name:
            raise ValueError("joint_name must not be empty")
        self.teleop_frequency_hz = float(
            self.get_parameter("teleop_frequency_hz").value
        )
        if (
            not math.isfinite(self.teleop_frequency_hz)
            or self.teleop_frequency_hz <= 0.0
        ):
            raise ValueError("teleop_frequency_hz must be positive and finite")
        self.deadzone = float(self.get_parameter("deadzone").value)
        if not math.isfinite(self.deadzone) or not 0.0 <= self.deadzone < 1.0:
            raise ValueError("deadzone must be in [0, 1)")
        self.stale_timeout_s = float(
            self.get_parameter("stale_timeout_s").value
        )
        if (
            not math.isfinite(self.stale_timeout_s)
            or self.stale_timeout_s <= 0.0
        ):
            raise ValueError("stale_timeout_s must be positive and finite")
        self.min_position = float(self.get_parameter("min_position").value)
        self.max_position = float(self.get_parameter("max_position").value)
        if (
            not math.isfinite(self.min_position)
            or not math.isfinite(self.max_position)
            or self.min_position > self.max_position
        ):
            raise ValueError(
                "min_position and max_position must be finite with "
                "min_position <= max_position"
            )
        self.target_position = self.min_position
        self.position_rate = float(self.get_parameter("position_rate").value)
        if not math.isfinite(self.position_rate) or self.position_rate <= 0.0:
            raise ValueError("position_rate must be positive and finite")
        self.target_lead_limit = float(
            self.get_parameter("target_lead_limit").value
        )
        if (
            not math.isfinite(self.target_lead_limit)
            or self.target_lead_limit < 0.0
        ):
            raise ValueError(
                "target_lead_limit must be finite and non-negative"
            )
        self.axis_y_sign = float(self.get_parameter("axis_y_sign").value)
        if not math.isfinite(self.axis_y_sign):
            raise ValueError("axis_y_sign must be finite")

        self._right_axis_y = 0.0
        self._last_valid_vr_time_s: float | None = None
        self._last_timer_time_s = self._now_s()
        self._last_state_time_s: float | None = None
        self._current_position: float | None = None
        self._control_mode: str | None = None
        self._motion_active = False

        self._lift_pub = self.create_publisher(
            JointState,
            self.joint_cmd_topic,
            1,
        )
        self._vr_sub = self.create_subscription(
            VRState,
            self.vr_topic,
            self._on_vr_state,
            1,
        )
        self._state_sub = self.create_subscription(
            JointState,
            self.state_topic,
            self._on_state,
            1,
        )
        self._control_status_sub = self.create_subscription(
            ControlMode,
            self.control_status_topic,
            self._on_control_status,
            10,
        )
        self._timer = self.create_timer(
            1.0 / self.teleop_frequency_hz,
            self._publish_joint_cmd,
        )

        self.get_logger().info(
            f"{self.ROBOT_LABEL} lift Pico VR teleop initialized: "
            f"vr_topic={self.vr_topic}, "
            f"joint_cmd_topic={self.joint_cmd_topic}, "
            f"state_topic={self.state_topic}, "
            f"range=[{self.min_position}, {self.max_position}], "
            f"position_rate={self.position_rate}"
        )

    def _now_s(self) -> float:
        return node_clock_now_s(self)

    def _sanitize_axis(self, value: float) -> float:
        return sanitize_stick_axis(value, self.deadzone)

    def _on_control_status(self, msg: ControlMode) -> None:
        self._control_mode = str(msg.data)
        if self._control_mode != ControlMode.TAKEOVER:
            self._motion_active = False
            if self._current_position is not None:
                self.target_position = self._current_position

    def _is_routing_suppressed(self) -> bool:
        return (
            self._control_mode is not None
            and self._control_mode != ControlMode.TAKEOVER
        )

    def _on_vr_state(self, msg: VRState) -> None:
        now_s = self._now_s()
        right_controller = msg.right_controller
        self._last_valid_vr_time_s = now_s

        if right_controller.status == 0:
            self._right_axis_y = 0.0
        else:
            self._right_axis_y = self._sanitize_axis(right_controller.axis_y)

    def _on_state(self, msg: JointState) -> None:
        position_index = self._joint_position_index(msg)
        if position_index is None:
            return

        position = float(msg.position[position_index])
        if not math.isfinite(position):
            return
        current_position = self._clamp_position(position)
        self._current_position = current_position
        if not self._has_fresh_state() or not self._motion_active:
            self.target_position = current_position
        self._last_state_time_s = self._now_s()

    def _joint_position_index(self, msg: JointState) -> int | None:
        if msg.name:
            try:
                position_index = msg.name.index(self.joint_name)
            except ValueError:
                return None
        elif len(msg.position) == 1:
            position_index = 0
        else:
            return None

        if position_index >= len(msg.position):
            return None
        return position_index

    def _has_fresh_vr_state(self) -> bool:
        if self._last_valid_vr_time_s is None:
            return False
        return (
            self._now_s() - self._last_valid_vr_time_s < self.stale_timeout_s
        )

    def _has_fresh_state(self) -> bool:
        if self._last_state_time_s is None:
            return False
        return self._now_s() - self._last_state_time_s < self.stale_timeout_s

    def _publish_joint_cmd(self) -> None:
        now_s = self._now_s()
        elapsed_s = now_s - self._last_timer_time_s
        self._last_timer_time_s = now_s

        if not self._has_fresh_state():
            # Keep the pending hold until feedback can replace the old target.
            return

        if self._is_routing_suppressed():
            self._motion_active = False
            assert self._current_position is not None
            self.target_position = self._current_position
            return

        if not self._has_fresh_vr_state() or self._right_axis_y == 0.0:
            self._hold_at_current_position()
            return

        position_delta = (
            self.axis_y_sign
            * self._right_axis_y
            * self.position_rate
            * max(0.0, elapsed_s)
        )
        self.target_position = self._clamp_position(
            self.target_position + position_delta
        )
        self.target_position = self._clamp_target_to_current_window(
            self.target_position
        )
        self._publish_position(self.target_position)
        self._motion_active = True

    def _hold_at_current_position(self) -> None:
        if not self._motion_active:
            return
        assert self._current_position is not None
        self.target_position = self._current_position
        self._publish_position(self.target_position)
        self._motion_active = False

    def _publish_position(self, position: float) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [self.joint_name]
        msg.position = [position]
        self._lift_pub.publish(msg)

    def _clamp_position(self, position: float) -> float:
        return max(
            self.min_position,
            min(self.max_position, position),
        )

    def _clamp_target_to_current_window(self, target_position: float) -> float:
        assert self._current_position is not None
        lead_limit = max(0.0, self.target_lead_limit)
        min_position = self._clamp_position(
            self._current_position - lead_limit
        )
        max_position = self._clamp_position(
            self._current_position + lead_limit
        )
        return max(min_position, min(max_position, target_position))

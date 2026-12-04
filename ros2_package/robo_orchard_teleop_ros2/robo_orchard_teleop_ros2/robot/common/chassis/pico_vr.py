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

from geometry_msgs.msg import Twist
from rclpy.node import Node, ParameterDescriptor

from robo_orchard_pico_msg_ros2.msg import VRState
from robo_orchard_teleop_msg_ros2.msg import ControlMode
from robo_orchard_teleop_ros2.robot.common.pico_utils import (
    node_clock_now_s,
    sanitize_stick_axis,
)


class ChassisPicoVRTeleOpNode(Node):
    """Publish left-stick Twist candidates for Control Manager routing.

    Linear speed is in m/s and yaw rate is in rad/s. Holding the left stick
    button toggles local activation; this does not change the Manager mode.
    """

    DEFAULT_NODE_NAME = "chassis_pico_vr_teleop"
    ROBOT_LABEL = "Chassis"
    DEFAULT_CMD_VEL_TOPIC = "/teleop/cmd_vel"

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(self.DEFAULT_NODE_NAME, **kwargs)

        self.declare_parameter(
            "vr_topic",
            "/pico_bridge/vr_state",
            ParameterDescriptor(description="Input Pico VRState topic."),
        )
        self.declare_parameter(
            "cmd_vel_topic",
            self.DEFAULT_CMD_VEL_TOPIC,
            ParameterDescriptor(description="Chassis override Twist topic."),
        )
        self.declare_parameter(
            "control_status_topic",
            "/robot/control/status",
            ParameterDescriptor(description="Control Manager status topic."),
        )
        self.declare_parameter(
            "teleop_frequency_hz",
            30.0,
            ParameterDescriptor(description="Command publish frequency."),
        )
        self.declare_parameter(
            "max_linear_x",
            0.2,
            ParameterDescriptor(description="Max forward/backward speed."),
        )
        self.declare_parameter(
            "max_angular_z",
            0.2,
            ParameterDescriptor(description="Max yaw rate."),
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
                description="Stop if no valid VR frame arrives."
            ),
        )
        self.declare_parameter(
            "toggle_hold_time_s",
            1.0,
            ParameterDescriptor(
                description=(
                    "Long-press duration for left axis click to toggle "
                    "chassis control."
                )
            ),
        )
        self.declare_parameter(
            "axis_y_sign",
            1.0,
            ParameterDescriptor(description="Sign for axis_y -> linear.x."),
        )
        self.declare_parameter(
            "axis_x_sign",
            -1.0,
            ParameterDescriptor(description="Sign for axis_x -> angular.z."),
        )

        self.vr_topic = str(self.get_parameter("vr_topic").value).strip()
        self.cmd_vel_topic = str(
            self.get_parameter("cmd_vel_topic").value
        ).strip()
        self.control_status_topic = str(
            self.get_parameter("control_status_topic").value
        ).strip()
        if not self.vr_topic:
            raise ValueError("vr_topic must not be empty")
        if not self.cmd_vel_topic:
            raise ValueError("cmd_vel_topic must not be empty")
        if not self.control_status_topic:
            raise ValueError("control_status_topic must not be empty")

        self.teleop_frequency_hz = float(
            self.get_parameter("teleop_frequency_hz").value
        )
        if (
            not math.isfinite(self.teleop_frequency_hz)
            or self.teleop_frequency_hz <= 0.0
        ):
            raise ValueError("teleop_frequency_hz must be positive and finite")
        self.max_linear_x = float(self.get_parameter("max_linear_x").value)
        if not math.isfinite(self.max_linear_x) or self.max_linear_x < 0.0:
            raise ValueError("max_linear_x must be finite and non-negative")
        self.max_angular_z = float(self.get_parameter("max_angular_z").value)
        if not math.isfinite(self.max_angular_z) or self.max_angular_z < 0.0:
            raise ValueError("max_angular_z must be finite and non-negative")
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
        self.toggle_hold_time_s = float(
            self.get_parameter("toggle_hold_time_s").value
        )
        if (
            not math.isfinite(self.toggle_hold_time_s)
            or self.toggle_hold_time_s < 0.0
        ):
            raise ValueError(
                "toggle_hold_time_s must be finite and non-negative"
            )
        self.axis_y_sign = float(self.get_parameter("axis_y_sign").value)
        self.axis_x_sign = float(self.get_parameter("axis_x_sign").value)
        if not math.isfinite(self.axis_y_sign) or not math.isfinite(
            self.axis_x_sign
        ):
            raise ValueError("axis_x_sign and axis_y_sign must be finite")

        self._axis_x = 0.0
        self._axis_y = 0.0
        self._last_valid_vr_time_s: float | None = None
        self._toggle_press_start_s: float | None = None
        self._toggle_consumed = False
        self._control_active = False

        self._cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 1)
        self._vr_sub = self.create_subscription(
            VRState,
            self.vr_topic,
            self._on_vr_state,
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
            self._publish_cmd_vel,
        )

        self.get_logger().info(
            f"{self.ROBOT_LABEL} chassis Pico VR teleop initialized: "
            f"vr_topic={self.vr_topic}, cmd_vel_topic={self.cmd_vel_topic}, "
            f"max_linear_x={self.max_linear_x}, "
            f"max_angular_z={self.max_angular_z}, deadzone={self.deadzone}, "
            f"toggle_hold_time_s={self.toggle_hold_time_s}"
        )

    def _now_s(self) -> float:
        return node_clock_now_s(self)

    @property
    def control_active(self) -> bool:
        """Whether chassis control is currently active."""
        return self._control_active

    def _sanitize_axis(self, value: float) -> float:
        return sanitize_stick_axis(value, self.deadzone)

    def _on_control_status(self, msg: ControlMode) -> None:
        if msg.data == ControlMode.RESETTING:
            self._deactivate_and_stop("control manager resetting")

    def _on_vr_state(self, msg: VRState) -> None:
        now_s = self._now_s()
        left_controller = msg.left_controller
        self._last_valid_vr_time_s = now_s

        if left_controller.status == 0:
            self._deactivate_and_stop("left controller is invalid")
        else:
            self._axis_x = self._sanitize_axis(left_controller.axis_x)
            self._axis_y = self._sanitize_axis(left_controller.axis_y)
            self._update_toggle_state(left_controller.axis_click, now_s)

    def _update_toggle_state(self, is_pressed: bool, now_s: float) -> None:
        if not is_pressed:
            self._reset_toggle_state()
            return

        if self._toggle_press_start_s is None:
            self._toggle_press_start_s = now_s
            return

        press_duration_s = now_s - self._toggle_press_start_s
        if (
            press_duration_s >= self.toggle_hold_time_s
            and not self._toggle_consumed
        ):
            self._control_active = not self._control_active
            self._toggle_consumed = True
            if self._control_active:
                self.get_logger().info(
                    f"{self.ROBOT_LABEL} chassis control activated."
                )
            else:
                self.get_logger().info(
                    f"{self.ROBOT_LABEL} chassis control deactivated."
                )
                self.publish_stop()

    def _reset_toggle_state(self) -> None:
        self._toggle_press_start_s = None
        self._toggle_consumed = False

    def _has_fresh_vr_state(self) -> bool:
        if self._last_valid_vr_time_s is None:
            return False
        return (
            self._now_s() - self._last_valid_vr_time_s < self.stale_timeout_s
        )

    def _deactivate_and_stop(self, reason: str) -> None:
        was_active = self._control_active
        self._control_active = False
        self._axis_x = 0.0
        self._axis_y = 0.0
        self._reset_toggle_state()
        if was_active:
            self.get_logger().warn(
                f"{self.ROBOT_LABEL} chassis control deactivated: {reason}."
            )
        self.publish_stop()

    def _publish_cmd_vel(self) -> None:
        if not self._has_fresh_vr_state():
            self._deactivate_and_stop("VR state is stale")
            return

        if not self._control_active:
            self.publish_stop()
            return

        msg = Twist()
        msg.linear.x = self.axis_y_sign * self._axis_y * self.max_linear_x
        msg.angular.z = self.axis_x_sign * self._axis_x * self.max_angular_z
        self._cmd_pub.publish(msg)

    def publish_stop(self) -> None:
        """Publish a zero-velocity candidate on the override topic."""
        self._cmd_pub.publish(Twist())

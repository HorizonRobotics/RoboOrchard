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

import rclpy

from robo_orchard_teleop_ros2.robot.common.lift.pico_vr import (
    LiftPicoVRTeleOpNode,
)


class HexfellowLiftPicoVRTeleOpNode(LiftPicoVRTeleOpNode):
    """Hexfellow Pico VR lift position teleop node."""

    DEFAULT_NODE_NAME = "hexfellow_lift_pico_vr_teleop"
    ROBOT_LABEL = "Hexfellow"
    DEFAULT_JOINT_CMD_TOPIC = "/hexfellow_teleop/lift_joint_cmd"
    DEFAULT_JOINT_NAME = "joint1"
    DEFAULT_MAX_POSITION = 0.6
    DEFAULT_TARGET_LEAD_LIMIT = 0.015
    DEFAULT_AXIS_Y_SIGN = -1.0


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = HexfellowLiftPicoVRTeleOpNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

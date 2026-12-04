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


class G1dLiftPicoVRTeleOpNode(LiftPicoVRTeleOpNode):
    """Unitree G1-D Pico VR telescopic lift position teleop node."""

    DEFAULT_NODE_NAME = "g1d_lift_pico_vr_teleop"
    ROBOT_LABEL = "G1-D"
    DEFAULT_JOINT_CMD_TOPIC = "/g1d_teleop/lift_joint_cmd"
    DEFAULT_JOINT_NAME = "lift_joint"
    DEFAULT_MAX_POSITION = 0.42
    DEFAULT_TARGET_LEAD_LIMIT = 0.10
    DEFAULT_AXIS_Y_SIGN = 1.0


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = G1dLiftPicoVRTeleOpNode()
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

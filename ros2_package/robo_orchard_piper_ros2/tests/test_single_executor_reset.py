# Project RoboOrchard
#
# Copyright (c) 2026 Horizon Robotics. All Rights Reserved.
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

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

PKG_DIR = Path(__file__).resolve().parents[1]


def test_reset_ctrl_flushes_queued_dds_joint_commands() -> None:
    """Verify DDS joint_cmd published during reset_ctrl is discarded."""
    check = subprocess.run(
        [
            sys.executable,
            "-c",
            "import rclpy, sensor_msgs.msg, std_srvs.srv, geometry_msgs.msg",
        ],
        capture_output=True,
        check=False,
    )
    if check.returncode != 0:
        pytest.skip("Real rclpy runtime not available in environment")

    script = textwrap.dedent(
        f"""
        import sys
        import time
        import types
        sys.path.insert(0, {str(PKG_DIR)!r})

        fake_piper_msg = types.ModuleType("robo_orchard_piper_msg_ros2")
        fake_piper_msg.msg = types.ModuleType(
            "robo_orchard_piper_msg_ros2.msg"
        )
        from std_msgs.msg import String
        fake_piper_msg.msg.PiperStatusMsg = String
        sys.modules.setdefault("robo_orchard_piper_msg_ros2", fake_piper_msg)
        sys.modules.setdefault(
            "robo_orchard_piper_msg_ros2.msg", fake_piper_msg.msg
        )

        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_srvs.srv import Trigger

        fake_bridge = types.ModuleType("robo_orchard_piper_ros2.ros_bridge")
        fake_bridge.DEFAULT_JOINT_NAMES = (
            "joint1",
            "joint2",
            "joint3",
            "joint4",
            "joint5",
            "joint6",
            "gripper",
        )
        fake_bridge.validate_joint_names = list
        fake_bridge.create_piper = lambda *a, **k: types.SimpleNamespace(
            GetArmStatus=lambda: types.SimpleNamespace(
                arm_status=types.SimpleNamespace(
                    ctrl_mode=0x01, teach_status=0
                )
            )
        )
        fake_bridge.enable_arm_ctrl = lambda *a, **k: None
        fake_bridge.set_ctrl_method = lambda *a, **k: None
        fake_bridge.switch_piper_ctrl_mode = lambda *a, **k: True
        fake_bridge.get_arm_status = lambda *a, **k: String()

        sent_positions = []

        def fake_get_arm_state(_piper, names):
            msg = JointState()
            msg.name = list(names)
            msg.position = [0.0] * 7
            return msg

        fake_bridge.get_arm_state = fake_get_arm_state
        from geometry_msgs.msg import PoseStamped
        fake_bridge.get_arm_ee_pose = lambda _piper: PoseStamped()
        fake_bridge.joint_control = lambda *_a, **_k: None
        sys.modules["robo_orchard_piper_ros2.ros_bridge"] = fake_bridge

        import robo_orchard_piper_ros2.single as single_mod
        single_mod.time.sleep = lambda _s: None

        rclpy.init()
        driver = single_mod.PiperSingleControlNode()
        driver.destroy_timer(driver.timer)
        driver._enable_flag = True

        probe = Node("piper_reset_probe")
        cmd_pub = probe.create_publisher(JointState, "joint_cmd", 1)
        reset_cli = probe.create_client(Trigger, "reset_ctrl")

        executor = SingleThreadedExecutor()
        executor.add_node(driver)
        executor.add_node(probe)

        deadline = time.monotonic() + 3.0
        while (
            cmd_pub.get_subscription_count() == 0
            or not reset_cli.service_is_ready()
        ) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

        published_stale = False

        def fake_joint_control(_piper, *, joint_data, **_kw):
            global published_stale
            sent_positions.append(list(joint_data.position))
            if not published_stale:
                published_stale = True
                stale = JointState()
                stale.name = list(driver.joint_names)
                stale.position = [0.9, 0.9, -0.9, 0.9, 0.9, 0.9, 0.05]
                cmd_pub.publish(stale)
                time.sleep(0.05)

        single_mod.joint_control = fake_joint_control

        fut = reset_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

        assert fut.done() and fut.result().success is True
        assert published_stale is True

        for _ in range(10):
            executor.spin_once(timeout_sec=0.02)

        stale_target = [0.9, 0.9, -0.9, 0.9, 0.9, 0.9, 0.05]
        assert all(pos != stale_target for pos in sent_positions), (
            f"Stale DDS joint_cmd leaked: {{sent_positions[-1]}}"
        )

        executor.remove_node(probe)
        executor.remove_node(driver)
        probe.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()
        """
    )
    env = dict(os.environ)
    env["ROS_LOCALHOST_ONLY"] = "1"
    result = subprocess.run(
        [sys.executable, "-c", script],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    if "ModuleNotFoundError: No module named 'rclpy'" in result.stderr:
        pytest.skip("rclpy not installed")
    assert result.returncode == 0, (
        f"STDOUT:\n{result.stdout}\nSTDERR:\n{result.stderr}"
    )

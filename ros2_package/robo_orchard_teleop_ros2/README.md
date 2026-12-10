# RoboOrchard Teleop ROS 2

Teleoperation for RoboOrchard robots using leader arms, Pico VR controllers,
or Wuji gloves. The package also provides teleoperation input for DAgger.

## Teleoperation modes

- **Aloha leader-follower** — control a Piper follower from a leader arm.
- **Feetech leader-follower** — read one or more Feetech serial servos on
  `/feetech_bridge/joint_state` via `feetech_bridge_node` and map each arm's
  joints to follower commands via `feetech_joint_teleop_node`.
- **Pico VR** — control arm poses and grippers; use the controller sticks
  for Hexfellow or Unitree G1-D chassis motion and lift position.
- **Wuji glove** — control Wuji Hand1 or Wuji Hand2.

| Robot | Aloha | Feetech | Pico VR | Wuji glove |
| --- | :---: | :---: | :---: | :---: |
| Piper | ✅ | — | ✅ | — |
| Marvin | — | — | ✅ | — |
| Franka FR3 | — | — | ✅ | — |
| Unitree G1-D | — | ✅ | ✅ | — |
| Unitree G1-D Plus | — | ✅ | ✅ | — |
| Hexfellow chassis/lift | — | — | ✅ | — |
| Wuji Hand1 / Wuji Hand2 | — | — | — | ✅ |
| Marvin + Wuji Hand1 / Wuji Hand2 | — | — | ✅ | ✅ |

## Requirements

Building this package requires Eigen, pybind11, Python development headers,
Pinocchio and URDFDOM. On Ubuntu 22.04, the following installs the C++
dependencies used by the [development image](../../projects/HoloBrain/dev/Dockerfile):

```bash
sudo apt-get install libeigen3-dev pybind11-dev python3-dev
python3 -m pip install --target /path/to/teleop-deps \
  "pin==2.7.0" "cmeel-eigen==3.4.1" "cmeel-urdfdom==3.1.1.1" \
  "cmeel-urdfdom-headers==1.1.2"
export CMAKE_PREFIX_PATH="/path/to/teleop-deps/cmeel.prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
```

Replace `/path/to/teleop-deps` with a persistent dependency directory, keep it
available at runtime, and build in the same shell. Environments with these
dependencies already installed only need their prefix on `CMAKE_PREFIX_PATH`.
Build and source the workspace using the [ROS 2 workspace instructions](../README.md).
Install the additional official dependencies for your devices:

| Device | Dependencies / setup |
| --- | --- |
| Piper | [Piper driver and SDK](../robo_orchard_piper_ros2/README.md) |
| Marvin | [Marvin control and kinematics SDKs](../robo_orchard_marvin_ros2/README.md) |
| Franka FR3 | [`libfranka` and `franka_ros2`](../robo_orchard_franka_ros2/README.md#dependencies) |
| Unitree G1-D / G1-D Plus | [Unitree SDK2 and G1-D driver](../robo_orchard_g1d_ros2/README.md) |
| Hexfellow chassis/lift | `hex_bridge`, `hex_device_msgs`, `hex_device_ros_wrapper` |
| Wuji Hand1 | [`wujihand_bringup`](https://github.com/wuji-technology/wujihandros2) |
| Wuji Hand2 | [Wuji SDK C 2026.10.26](../robo_orchard_wuji2_ros2/README.md) |
| Wuji glove | [Wuji Python SDK 2026.10.26 and glove setup](../robo_orchard_wuji_glove_ros2/README.md#vendor-sdk) |
| BrainCo Revo2 | [`bc-stark-sdk==2.0.9` and Revo2 driver](../robo_orchard_revo2_ros2/README.md) |
| Feetech leader bus | `feetech-servo-sdk`, `pyserial` (`python3-serial`) |
| Pico VR | [XRoboToolkit-PC-Service-Pybind](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind), with [this binding patch](patches/py_bindings.cpp) replacing `bindings/py_bindings.cpp` |

## Quick start

Managed teleoperation requires one Control Manager, configured through
`control_manager_config_file`. Choose a launch from [launch/](launch/) and
use `--show-args` to view its parameters and defaults:

```bash
ros2 launch robo_orchard_teleop_ros2 <launch_file> --show-args
```

For Feetech leader arms, copy [config/feetech_bridge.example.yaml](config/feetech_bridge.example.yaml)
to configure the serial bus (`servo_ids`, `joint_names`, `joint_directions`,
and `joint_zero_offsets_rad`) and launch the bus bridge with
[launch/feetech_bridge.launch.py](launch/feetech_bridge.launch.py). Copy
[config/feetech_joint_teleop.example.yaml](config/feetech_joint_teleop.example.yaml)
for each follower arm (`feetech_joint_teleop_node`), supplying explicit joint
offsets and limits before startup:

- **Coordinate layers** — `feetech_bridge_node` publishes calibrated leader
  angles on `/feetech_bridge/joint_state` (`friction_assist_*` currents act in
  raw encoder space where positive drives raw angle up, while
  `effort_command_topic` takes calibrated leader joint effort; HLS register
  polarity is handled inside the driver). `feetech_joint_teleop_node` binds
  those leader joints to a follower URDF via
  `q_target = direction * scale * q_leader + offset`.
- **Calibrating a new follower arm** — place the follower in a known reference
  pose `q_follower_ref` and hold the leader in the matching posture to read
  `q_leader_ref`. Jog each leader joint slightly along the follower URDF's
  positive rotation direction: set `joint_directions[i]` to `+1.0` if
  `q_leader` increases or `-1.0` if it decreases, then compute
  `joint_offsets_rad[i] = q_follower_ref[i] - joint_directions[i] * joint_scales[i] * q_leader_ref[i]`.
- **Trailing gripper & haptic wall** — when `has_gripper: true`, derive the
  last entry's `direction`, `scale`, and `offset` from the open and closed
  endpoints `(q_leader_open -> q_follower_open, q_leader_closed -> q_follower_closed)`.
  To enable squeeze resistance, wire `gripper_haptic_effort_topic` to the
  bridge's `effort_command_topic` (with `friction_assist_enabled: true` and the
  gripper servo ID in `friction_assist_servo_ids`), and set
  `gripper_close_direction` to `-1.0` if closing decreases the follower gripper
  coordinate (for example `5.4 -> 0.0`) or `+1.0` if closing increases it.

For Unitree G1-D and G1-D Plus teleoperation:
- **G1-D Plus** (`has_gripper:=true has_head:=true`): copy
  [config/feetech_g1d_left_teleop.example.yaml](config/feetech_g1d_left_teleop.example.yaml),
  [config/feetech_g1d_right_teleop.example.yaml](config/feetech_g1d_right_teleop.example.yaml),
  and [config/g1d_feetech_control_manager.example.yaml](config/g1d_feetech_control_manager.example.yaml)
  for [launch/g1d_feetech_teleop.launch.py](launch/g1d_feetech_teleop.launch.py),
  or copy [config/g1d_pico_control_manager.example.yaml](config/g1d_pico_control_manager.example.yaml)
  and launch [launch/g1d_pico_teleop.launch.py](launch/g1d_pico_teleop.launch.py)
  for Pico VR control of dual 8-DoF arms + Dex1 grippers, chassis, and lift.
- **G1-D** (`has_gripper:=false has_head:=false release_motion_mode:=true`):
  drive 7-DoF flange-only arms via either launch (pairing external hands
  separately); for Feetech, set `has_gripper: false` and trim the 8-element
  `leader_joint_names`, `follower_joint_names`, `joint_directions`,
  `joint_scales`, `joint_offsets_rad`, and `joint_*_limits_rad` arrays to the
  first 7 arm joints. Pass `start_driver:=false` when `g1d_driver.launch.py`
  runs standalone.
- **Waist & head power**: `auto_enable_waist` and `auto_enable_head` default to
  `false` so the torso and head remain unpowered at startup rather than snapping
  to a target; pass `auto_enable_waist:=true` / `auto_enable_head:=true` (or
  call `/robot/waist/enable_ctrl` and `/robot/head/enable_ctrl`) once positioned
  when rigid holding is desired.

For BrainCo Revo2 dexterous hands, run `revo2_pico_vr_teleop` alongside
[robo_orchard_revo2_ros2](../robo_orchard_revo2_ros2/README.md) (`revo2_driver`
/ `revo2_dual_driver`) to map the Pico controller trigger (`0.0 -> 1.0`)
linearly onto a collision-free power grasp (`open_pose_rad -> close_pose_rad`,
with `open_pose_rad` pre-abducting the thumb into opposition so closing has no
trigger deadzone). Hold the corresponding Pico Grip button
(`operator_input_source:=pico`, or arm `/teleop/activation/state` with
`operator_input_source:=keyboard`) to publish 6-DOF `JointState` commands to
`/robot/<side>_hand/joint_cmd`; output is suppressed and requires re-arming
whenever `/robot/control/status` enters `RESETTING` or `VRState` goes stale:

```bash
ros2 run robo_orchard_teleop_ros2 revo2_pico_vr_teleop
```

Wuji glove launches (including DAgger and Marvin combinations) require
`hand_serial_number` for each Hand2 when starting multiple Hand2 devices.
For example, use `hand_model:=wuji_hand_2`, `hand_side:=left,right` and
`hand_serial_number:=000123,000456`. A single Hand2 supports automatic discovery.

Teleop launches forward optional `reset_joint_position` override arguments to
the underlying hardware drivers. Every launch argument defaults to `""`, which
omits the launch override and preserves each driver's node/YAML default (while
still supporting runtime updates via `ros2 param set`):
- **Piper**: `left_reset_joint_position` and `right_reset_joint_position` on
  2-arm launches (including `hexfellow_piper_pico_teleop_compat.launch.py` via
  scoped inheritance), plus `left_master_reset_joint_position` and
  `right_master_reset_joint_position` on 4-arm `piper_dagger_compat.launch.py`
  and `piper_aloha_compat.launch.py`.
- **Franka + Robotiq** (`franka_pico_teleop.launch.py`):
  `reset_joint_position` (7-DoF arm rad) and `robotiq_reset_joint_position`
  (single-element opening in m when `enable_robotiq:=true`).
  [config/franka_robotiq_manager.example.yaml](config/franka_robotiq_manager.example.yaml)
  wires `/robot/franka/reset_ctrl` and `/robotiq/reset_ctrl` into
  `reset_services` (`enable_services` stays `[]` because Robotiq activation may
  sweep the fingers and `TAKEOVER` does not invoke `enable_services`; call
  `/robotiq/enable_ctrl` once or set `auto_enable:=true` before teleop or
  reset, and use `/robotiq/disable_ctrl` to disable gripper motion).
- **Marvin** (`marvin_pico_teleop.launch.py`,
  `marvin_wuji_keyboard_teleop.launch.py`): `left_reset_joint_position` and
  `right_reset_joint_position` (7-DoF M6S home poses in rad).
- **Unitree G1-D / G1-D Plus** (`g1d_pico_teleop.launch.py`,
  `g1d_feetech_teleop.launch.py`): `left_reset_joint_position`,
  `right_reset_joint_position`, `waist_reset_joint_position`, and
  `head_reset_joint_position`.
- **Wuji Hand2**: shared `hand2_reset_joint_position` plus per-side
  `hand2_left_reset_joint_position` and `hand2_right_reset_joint_position`
  overrides on Wuji glove and Marvin + Wuji launches.

Pico launches accept the startup parameter `teleop_frequency_hz` for the
control loop (IK where applicable and command publication). Defaults remain
30 Hz, or 90 Hz for Franka; its optional Robotiq uses
`robotiq_teleop_frequency_hz` (30 Hz). Existing Robotiq/Hexfellow node
configurations, engagement nodes and Hexfellow launch commands must replace
`publish_hz` with `teleop_frequency_hz`; Franka/Marvin teleop configurations
must replace `control_frequency_hz` with the same name. This does not change
the Pico bridge's input rate or the Marvin driver's separate control frequency.
Franka + Robotiq command forwarding uses the arm's `teleop_frequency_hz`.

The built package's `ik_tests` target requires IKPy for independent model
comparisons (`python3 -m pip install "ikpy==4.5.0"`). Missing extensions or
test dependencies fail this target. Source-only checks under `tests/` do not
validate the compiled IK implementation in `test/test_ik.py`.

## Hexfellow tracking and routing

The existing Hexfellow teleop launches route Twist commands directly to the
official driver through Control Manager and do not require the optional
[HexFellow tracking wrapper](../robo_orchard_hexfellow_ros2/). For autonomous
chassis poses with the same Pico controls, use that package's combined launch.
It starts the tracker and uses separate autonomous Path and override Twist
channels, both ending at the tracker. The tracker must be the only publisher
to the driver's chassis velocity topic. Do not run the old and new combined
launches together.

Hexfellow teleop launches accept `start_drivers:=false` when another launch
owns the official chassis/lift drivers. Unlike `enable_*_bridge`, this omits
the entire official `multi_bringup` include, including its driver adapters.
The dual Piper compatibility composition inherits this switch.

Hexfellow Pico launches accept `chassis_stale_timeout_s` and
`lift_stale_timeout_s`, both defaulting to **0.5 seconds**, including the
dual Piper and tracking compositions. Each forwards to its adapter's
`stale_timeout_s` node parameter, whose default is also 0.5 seconds.
The chassis stops and deactivates local control when valid VR input expires.
The lift timeout covers both VR input and position feedback: expired input
holds the latest measured position once when feedback is fresh; expired
feedback suppresses commands until fresh feedback arrives. These are
startup parameters and can be set independently, for example
`chassis_stale_timeout_s:=0.5 lift_stale_timeout_s:=0.4`.

Control Manager excludes Twist, Path and PoseStamped channels from history
and replay. Set `replay_time_s: 0` only when joint-position replay (including
lift commands) should also be disabled. With replay enabled, replayable
channels still replay all-or-none.

Manager STOP suppresses candidate forwarding and publishes neutral Twist
commands on entry; source changes and RESET also neutralize velocity outputs.
These are best-effort ROS publications, not physical stop acknowledgments.
The hardware driver must implement command-timeout stopping; neither the
adapter nor Manager can stop a robot after downstream communication fails.

## DAgger Control

Use Control Manager to switch between autonomous inference and human takeover.

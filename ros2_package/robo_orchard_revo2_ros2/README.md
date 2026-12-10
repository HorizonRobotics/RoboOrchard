# BrainCo Revo2 ROS 2 Driver

Standalone `ament_python` ROS 2 driver for the 6-DOF BrainCo Revo2 dexterous
hand over RS-485 Modbus, built on the official `bc-stark-sdk` Python package.

## Requirements and Installation

Supported environment: Ubuntu 22.04 and ROS 2 Humble with Python 3.10+.

Install the BrainCo Stark SDK before building or running the node:

```bash
python3 -m pip install bc-stark-sdk==2.0.9
```

Grant your Linux user access to the RS-485 USB serial adapter (typically the
`dialout` group), then re-login so group membership takes effect:

```bash
sudo usermod -aG dialout "$USER"
```

From the repository root, build and test the package:

```bash
source /opt/ros/humble/setup.bash
make ros2-build extra_args="--packages-select robo_orchard_revo2_ros2"
make ros2-test extra_args="--packages-select robo_orchard_revo2_ros2"
source ros2_package/install/setup.bash
```

## Quick Start

### Simulated Bring-up (`use_fake:=true`)

Validate topics and services without hardware:

```bash
ros2 launch robo_orchard_revo2_ros2 revo2_driver.launch.py \
  hand_side:=right use_fake:=true
```

### Single Hand (RS-485 Modbus)

By default, `slave_id:=0` selects `126` (`0x7E`) for `left` and `127` (`0x7F`)
for `right` under `/robot/<hand_side>_hand`:

```bash
ros2 launch robo_orchard_revo2_ros2 revo2_driver.launch.py \
  hand_side:=left serial_port:=/dev/ttyUSB0 baudrate:=460800
```

If `serial_port` is omitted (empty) in single-hand mode, the driver calls the
SDK's Modbus Revo2 auto-detection routine; if an explicit `slave_id` (`1..247`)
is also configured, mismatched detected IDs are rejected, and hardware
`DeviceInfo.hand_type` is verified against `hand_side` on connect. When
multiple hands or serial adapters are attached, pass explicit `serial_port`
paths (prefer `/dev/serial/by-id/...`).

### Dual Hands

Launch both left (`/robot/left_hand`, slave `126`) and right
(`/robot/right_hand`, slave `127`) drivers (both `left_serial_port` and
`right_serial_port` are required and must be distinct when `use_fake:=false`):

```bash
ros2 launch robo_orchard_revo2_ros2 revo2_dual_driver.launch.py \
  left_serial_port:=/dev/ttyUSB0 right_serial_port:=/dev/ttyUSB1
```

Each hand uses its own serial port instance; if two hands share one RS-485
transceiver, run a single bus master rather than two separate processes on the
same port.

## Topics, Services, and Parameters

All default topics and services are relative to the node namespace (for
example `/robot/left_hand`):

| Interface | Type | Description |
| --- | --- | --- |
| `joint_states` | `sensor_msgs/msg/JointState` | 6 active joints: `position` (rad), `velocity` (rad/s), `effort` (normalized motor current `-1000..1000`) |
| `joint_cmd` | `sensor_msgs/msg/JointState` | Target joint positions in radians; matched by `name` (or 6 ordered values if `name` is empty) |
| `status` | `diagnostic_msgs/msg/DiagnosticArray` | `hardware_id: revo2_<hand_side>` with `online`, `enabled`, `slave_id`, `serial_number`, `firmware_version`, `consecutive_errors`, `motor_states` |
| `enable_ctrl` | `std_srvs/srv/Trigger` | Reconnect if offline and enable `joint_cmd` execution |
| `disable_ctrl` | `std_srvs/srv/Trigger` | Gate off incoming `joint_cmd` messages |
| `reset_ctrl` | `std_srvs/srv/Trigger` | Write `reset_joint_position` to all 6 joints and return immediately once dispatched over Modbus (rejected while disabled) |

`reset_joint_position` (`double[]`, built-in default
`[0.0, 1.242672, 0.0, 0.0, 0.0, 0.0]`; optional launch arguments
`reset_joint_position` and `left_reset_joint_position` /
`right_reset_joint_position` default to `""`, preserving node/YAML defaults)
requires 6 finite radian targets within each joint's `[0.0, upper_rad]` bounds
and can be updated dynamically at runtime via `ros2 param set`. All other
parameters are startup-only; see
[`config/revo2_driver.example.yaml`](config/revo2_driver.example.yaml) for
static defaults.

## 6 Active URDF Joint Convention

Joint states and commands use the 6 active Revo2 URDF joints in BrainCo SDK
motor index order `[Thumb, ThumbAux, Index, Middle, Ring, Pinky]`. SDK
normalized positions `[0, 1000]` map linearly to `[0.0, upper_rad]`:

| SDK Index | Finger | Active URDF Joint | Range (rad) | Max Velocity (rad/s) |
| --- | --- | --- | --- | --- |
| `0` | Thumb Flex | `<side>_thumb_proximal_joint` | `[0.0, 1.04720]` | `2.5303` |
| `1` | Thumb Aux (Opposition) | `<side>_thumb_metacarpal_joint` | `[0.0, 1.55334]` | `2.6175` |
| `2` | Index | `<side>_index_proximal_joint` | `[0.0, 1.41]` | `2.2685` |
| `3` | Middle | `<side>_middle_proximal_joint` | `[0.0, 1.41]` | `2.2685` |
| `4` | Ring | `<side>_ring_proximal_joint` | `[0.0, 1.41]` | `2.2685` |
| `5` | Pinky | `<side>_pinky_proximal_joint` | `[0.0, 1.41]` | `2.2685` |

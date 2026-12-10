# Unitree G1-D / G1-D Plus ROS 2 Driver

ROS 2 Humble driver (`g1d_driver_node`) for the Unitree G1-D and G1-D Plus
robots, built on the official
[Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2).

## Requirements and Build

1. Clone or extract `unitree_sdk2` on the target machine (`x86_64` or `aarch64`):

```bash
git clone https://github.com/unitreerobotics/unitree_sdk2.git /path/to/unitree_sdk2
```

2. Install ROS 2 Humble dependencies declared in [`package.xml`](package.xml),
   then build with `UNITREE_SDK_ROOT`:

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_package --packages-select robo_orchard_g1d_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DUNITREE_SDK_ROOT=/path/to/unitree_sdk2
source install/setup.bash
```

Ensure `unitree_sdk2/thirdparty/lib/<arch>` remains accessible at runtime.

## Quick Start (G1-D Plus vs. G1-D)

**G1-D Plus** (2-DoF active head + built-in Dex1 grippers):

```bash
ros2 launch robo_orchard_g1d_ros2 g1d_driver.launch.py \
  interface:=<nic_name> \
  robot_description_file:=/path/to/g1d_plus.urdf \
  has_gripper:=true \
  has_head:=true
```

**G1-D** (fixed head + flange-only 7-DoF arms with external hands, releasing
built-in motion mode):

```bash
ros2 launch robo_orchard_g1d_ros2 g1d_driver.launch.py \
  interface:=<nic_name> \
  robot_description_file:=/path/to/g1_d.urdf \
  has_gripper:=false \
  has_head:=false \
  release_motion_mode:=true
```

## ROS 2 Interfaces

### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `/robot/left/joint_state` | `sensor_msgs/msg/JointState` | Left 7-DoF arm (+ Dex1 gripper when `has_gripper:=true`) |
| `/robot/right/joint_state` | `sensor_msgs/msg/JointState` | Right 7-DoF arm (+ Dex1 gripper when `has_gripper:=true`) |
| `/robot/left/ee_pose` | `geometry_msgs/msg/PoseStamped` | Left end-effector pose in `base_frame` |
| `/robot/right/ee_pose` | `geometry_msgs/msg/PoseStamped` | Right end-effector pose in `base_frame` |
| `/robot/waist/joint_state` | `sensor_msgs/msg/JointState` | Waist yaw and pitch feedback |
| `/robot/head/joint_state` | `sensor_msgs/msg/JointState` | Neck pitch and yaw feedback (`has_head:=true`) |
| `/lift/motor_states` | `sensor_msgs/msg/JointState` | Telescopic lift height (`m`) and velocity (`m/s`) |
| `/chassis/odom` | `nav_msgs/msg/Odometry` | Mobile base odometry |
| `/robot/g1d/status` | `diagnostic_msgs/msg/DiagnosticArray` | Driver phase, error counters, motor states and temperatures |

### Subscribed Topics & Services

| Interface | Type | Description |
| --- | --- | --- |
| `/robot/<left\|right>/joint_cmd` | `sensor_msgs/msg/JointState` | Arm (7-DoF) and optional gripper position targets |
| `/robot/<left\|right>/enable_ctrl` | `std_srvs/srv/Trigger` | Soft-enable selected arm |
| `/robot/<left\|right>/reset_ctrl` | `std_srvs/srv/Trigger` | Move arm smoothly to configured reset posture and hold |
| `/robot/waist/joint_cmd` | `sensor_msgs/msg/JointState` | Waist position targets (when enabled) |
| `/robot/waist/enable_ctrl` | `std_srvs/srv/Trigger` | Soft-enable waist |
| `/robot/waist/reset_ctrl` | `std_srvs/srv/Trigger` | Move waist smoothly to configured reset posture and hold |
| `/robot/head/joint_cmd` | `sensor_msgs/msg/JointState` | Head position targets (`has_head:=true`, when enabled) |
| `/robot/head/enable_ctrl` | `std_srvs/srv/Trigger` | Soft-enable head (`has_head:=true`) |
| `/robot/head/reset_ctrl` | `std_srvs/srv/Trigger` | Move head smoothly to configured reset posture and hold (`has_head:=true`) |
| `/lift/joint_cmd` | `sensor_msgs/msg/JointState` | Target lift height (`position`, `m`) or normalized speed (`velocity`) |
| `/chassis/cmd_vel` | `geometry_msgs/msg/Twist` | Base planar velocity command |

## Key Parameters

See [`config/g1d_driver.yaml`](config/g1d_driver.yaml) for full defaults:

- `interface` (`string`, required): Network interface connected to the robot DDS bus.
- `sdk_domain_id` (`int`, default `0`): Unitree SDK2 DDS domain ID.
- `robot_description_file` (`string`, required): Path to the G1-D or G1-D Plus URDF for FK.
- `has_gripper` (`bool`, default `true`): Expose 8-DoF arm+Dex1 gripper (`true`) or 7-DoF flange-only (`false`).
- `gripper_lower_rad` / `gripper_upper_rad` (`double[2]`, default `[-0.3, -0.3]` / `[5.4, 5.4]`): Per-side gripper bounds (`has_gripper:=true`).
- `gripper_velocity_rad_s` (`double`, default `20.0`) & `gripper_max_tracking_error_rad` (`double`, default `0.45`): Dex1 gripper slew rate and per-step tracking lead window (`gripper_kp: 5.0`, `gripper_kd: 0.05`).
- `has_head` (`bool`, default `true`): Expose 2-DoF neck interface (`true` for G1-D Plus, `false` for G1-D).
- `release_motion_mode` (`bool`, default `false`): Release built-in `MotionSwitcher` mode before checking the motor bus.
- `enabled_side` / `auto_enable_side` (`string`, default `"both"`): Allowed and startup-enabled arms.
- `auto_enable_waist` / `auto_enable_head` (`bool`, default `false`): Startup enable flags for waist and head.
- `<left|right|waist|head>_reset_joint_position` (`double[]`): Target posture reached and held on `reset_ctrl` (arms default to zero rad plus open gripper when `has_gripper:=true`; waist and head default to `[0.0, 0.0]`). Configurable via launch arguments (all four `*_reset_joint_position` launch arguments default to `""`, preserving node/YAML defaults) and dynamically updatable at runtime via `ros2 param set /g1d_driver <group>_reset_joint_position ...` when no reset is running on that group.

# Planar Chassis Pose Tracker

Generic ROS 2 Humble package that converts **one** observation-relative target
in a `nav_msgs/Path` (containing exactly one `PoseStamped` per tick) into
planar feedback `geometry_msgs/Twist` commands for velocity-driven mobile
bases, while multiplexing managed teleoperation `Twist` commands.

It has no robot-specific SDK dependencies. Control Manager remains the
authority for routing, and Deploy remains embodiment-agnostic.

When enabled, `chassis_tracker` must be the **only publisher** to the driver's
`/chassis/cmd_vel`. Wire Control Manager's autonomous `Path` output to
`target_topic` and its separate override `Twist` output to `teleop_topic`; do
not also route teleop directly to `/chassis/cmd_vel`.

## Quick Start

Start the node with your existing mobile base driver, Control Manager, and
Deploy runtime:

```bash
ros2 run robo_orchard_chassis_ros2 chassis_tracker --ros-args \
  --params-file $(ros2 pkg prefix --share robo_orchard_chassis_ros2)/config/tracker.yaml
```

Override topics, expected frames, gains, limits, or timeouts via a custom YAML
parameter file or `--ros-args -p ...`.

### Control Manager and Deploy Wiring

Configure two separate typed chassis routes in Control Manager so both end at
`chassis_tracker`:

| Channel | Message type | Autonomous input | Override input | Manager output |
| --- | --- | --- | --- | --- |
| `chassis_pose` | `nav_msgs/msg/Path` | `/chassis_pose_algo_cmd` | — | `/robot/chassis/pose_target` |
| `chassis_teleop` | `geometry_msgs/msg/Twist` | — | `/<teleop>/cmd_vel` | `/robot/chassis/teleop_cmd_vel` |

And declare the matching Deploy `PoseCommandChannel`:

```json
{
  "kind": "pose_command",
  "server_output_key": "mobile_traj",
  "topic": "/chassis_pose_algo_cmd",
  "frame_id": "base_link"
}
```

The autonomous chain is:
`mobile_traj [T, 7] xyz, wxyz` → Deploy `PoseCommandChannel` → single-pose
`Path` → Control Manager → `chassis_tracker` + `/chassis/odom` → driver
`/chassis/cmd_vel` (`Twist`).

## Frames and Time

Default odometry is `/chassis/odom` (`nav_msgs/Odometry`), with `odom` parent
(`odom_frame`) and `base_link` child (`body_frame`). Targets on
`/robot/chassis/pose_target` are `Path` messages with exactly one pose. Both
headers must name `body_frame`: this is the body frame **at the Path's original
observation timestamp**, not the current body frame or the inner pose's sample
time. Empty or multi-pose Paths and mismatched frames are rejected. The inner
stamp must follow the outer stamp; it is
`observation_time + (original_row_index + 1) / control_frequency`, rounded to
nanoseconds.

Target `x/y/z` are meters and quaternion is ROS `xyzw`. Every component must be
finite and the quaternion nonzero. The tracker projects onto `x/y/yaw`;
`z/roll/pitch` are intentionally not controlled. Autonomous output populates
only `linear.x` and `angular.z`; all other `Twist` components are zero.

The 35-second `history_duration` exceeds the usual 30-second HTTP timeout.
Odometry `x/y` and shortest-angle `yaw` are interpolated between bracketing
samples without extrapolation or current-odometry fallback. Each observation
stamp latches its reference pose once; subsequent rows retain that origin even
after history pruning. Observation and odometry must share a ROS clock.

Receipt freshness uses monotonic wall time, not the intentionally historical
target header. Default `command_timeout` and `odom_timeout` are 0.5 s, and
`status_timeout` is 3.0 s (accommodating 1 Hz status heartbeats). Backward
odometry stamps, wrong frames, invalid poses, or a sample-to-sample jump
exceeding `reset_distance` (1.0 m) or `reset_angle` (1.0 rad) cancel the
active target and clear odometry history.

## Feedback and Stopping

Uses reference-velocity feedforward plus proportional body-frame error:
`v = vr * cos(etheta) + longitudinal_gain * ex`,
`omega = wr + lateral_gain * vr * ey + heading_gain * sin(etheta)`.
Here `ex`/`ey` are target position errors in the current body frame (meters),
and `etheta` is target minus current yaw. Positive gains default to `2.0`,
`4.0`, and `4.0` respectively. Signed reference forward speed `vr` and yaw
rate `wr` come from successive accepted targets in the same observation chunk
divided by their inner pose sample-stamp interval.

Linear and angular speeds saturate at `max_linear_speed` (0.3 m/s) and
`max_angular_speed` (0.3 rad/s), scaling together when either limit is reached
to preserve curvature. At `vr = 0`, pure lateral error is not corrected; this
is local trajectory tracking for nonholonomic/planar bases rather than global
arbitrary-pose regulation.

Only fresh `auto` `ControlMode` plus fresh `enabled` `InferenceStatus` permit
autonomous feedback. Mode exit, inference disable, stale state/odom/target,
and invalid input cancel the target and publish zero `Twist`; returning to
`auto` cannot resume a cancelled observation.

In fresh `takeover`, finite `Twist` messages from `teleop_topic` pass through
**all six components unchanged**, without requiring inference or odometry. The
output timer leaves fresh teleop alone and publishes zero if teleop or mode
expires. Orderly shutdown requests a final zero `Twist`. Configure an
independent hardware/driver watchdog and emergency stop for process or network
failures.

## Testing

Run unit tests without ROS hardware:

```bash
PYTHONPATH=ros2_package/robo_orchard_chassis_ros2 \
  python -m pytest ros2_package/robo_orchard_chassis_ros2/tests
```

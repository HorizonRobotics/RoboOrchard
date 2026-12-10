# robo_orchard_piper_ros2

This package includes the ros2 control node of the piper arm.

Adapt from the original [piper_ros](https://github.com/agilexrobotics/piper_ros)

## Single-arm services and reset posture

`single_ctrl` exposes `enable_ctrl` and `reset_ctrl` (`std_srvs/srv/Trigger`).
`reset_ctrl` smoothly interpolates the arm from its measured state to
`reset_joint_position` over 3 seconds when CAN control is enabled and flushes
any `joint_cmd` queued in DDS while the blocking reset ran before returning.

`reset_joint_position` (`double[]`, built-in default
`[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]`: 6 arm joints in radians within
`[[-2.618, 2.618], [0.0, 3.14], [-2.967, 0.0], [-1.745, 1.745], [-1.22, 1.22], [-2.0944, 2.0944]]`
plus gripper opening in `[0.0, 0.1]` m) is validated on startup and can be
updated dynamically at runtime via `ros2 param set`. All other parameters are
startup-only.

## Single-arm feedback and TF

`single_ctrl` publishes the SDK end-effector feedback on `ee_pose`
(`geometry_msgs/PoseStamped`) and, by default, broadcasts the same pose as a
dynamic transform on `/tf`. Both use the same timestamp from the node clock
in the existing 200 Hz feedback callback.

| Node parameter | Default | Meaning |
| --- | --- | --- |
| `base_frame_id` | `base_link` | Reference frame of the SDK pose and TF parent. |
| `ee_frame_id` | `end_effector` | SDK end-effector frame and TF child. |
| `publish_ee_tf` | `true` | Enable dynamic end-effector TF broadcasting. |

Frame IDs must be non-empty and different. `ee_pose.header.frame_id` is always
set to `base_frame_id`, including when `publish_ee_tf` is false. Disabling TF
does not disable any feedback topics or change arm control behavior.

The frame names label the SDK coordinate systems; they do not transform the
pose into another base frame or apply a tool/TCP offset. Use additional
transforms if the robot description or tool frames differ from the SDK frames.
ROS namespaces and topic remappings do not prefix these frame IDs. Disable
this broadcaster if another node already owns the same end-effector TF frame.

## Mainline dual-arm launches

The teleop package's `piper_control_compat.launch.py`,
`piper_dagger_compat.launch.py`, `piper_aloha_compat.launch.py`,
`piper_pico_dagger_compat.launch.py`, and
`piper_pico_teleop_compat.launch.py` expose the driver frame parameters with
these role-specific defaults:

| Role | Base frame | End-effector frame | Publish TF |
| --- | --- | --- | --- |
| Left follower | `left_base_link` | `left_end_effector` | `true` |
| Right follower | `right_base_link` | `right_end_effector` | `true` |
| Left master | `left_master_base_link` | `left_master_end_effector` | `false` |
| Right master | `right_master_base_link` | `right_master_end_effector` | `false` |

Override follower frames with `left_base_frame_id`, `left_ee_frame_id`,
`right_base_frame_id`, and `right_ee_frame_id`. `publish_ee_tf` controls TF for
both followers. The four-arm Aloha/Dagger launches also expose
`left_master_base_frame_id`, `left_master_ee_frame_id`,
`right_master_base_frame_id`, `right_master_ee_frame_id`, and
`publish_master_ee_tf`. The Aloha wrapper forwards all these arguments to
Dagger. Master pose topics still carry their own base frame when TF is off.

For hand-eye calibration, match `base_frame_name` to the driver's
`base_frame_id` and `end_effector_frame_name` to its `ee_frame_id`. With
calibration TF publishing enabled, eye-in-hand forms the chain
`base -> end_effector -> camera`; eye-to-hand connects the camera and the
moving end effector to the same base. The driver publishes only the dynamic
`base -> end_effector` edge, not calibration results or the transform between
the two arm bases.

The separate `aloha_ctrl` and `aloha_raw_ctrl` implementations, including
`piper_aloha_raw_compat.launch.py`, are unchanged and do not gain this TF
broadcaster.

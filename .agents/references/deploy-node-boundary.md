# Deploy Node Boundary

## Scope

This reference applies to `ros2_package/robo_orchard_deploy_ros2/`.

The deploy node is the runtime bridge between a robot's ROS 2 interfaces and
a model inference service. It owns the flow from observations to inference to
control publication, while remaining independent of any specific robot,
controller implementation, or model architecture.

## Data Flow

1. Subscribe to the observation topics declared by the user.
2. Synchronize and decode the received ROS 2 messages.
3. Map each observation channel to its configured model-server input key.
4. Request inference from the configured model service.
5. Validate and sequence the model's action response.
6. Encode and publish each action channel to its configured ROS 2 command
   topic.

The synchronous and asynchronous nodes may schedule this flow differently,
but they must share the same observation, inference, and action contracts.

## Configuration Boundary

- Robot-facing topic names, ROS 2 message types, joint names, and QoS choices
  belong in user configuration, not in deploy-node orchestration code.
- Observation channels expose depth, reliability, durability, and history as
  explicit QoS fields. Their defaults must remain equivalent to the previous
  normal subscription behavior: keep-last depth 10, reliable, and volatile.
- Model-facing request and response field names also belong in channel
  configuration through `server_input_key` and `server_output_key`.
- A channel is the adapter between one model field and one ROS 2 topic. The
  deploy node coordinates channels without assuming a particular embodiment,
  number of arms, joint layout, or controller topic namespace.
- The model service contract and the robot topic contract are independent.
  Changing one side should require an adapter or configuration change, not
  robot-specific branches in the deploy nodes.
- Joint observations preserve paired ROS `name` and `position` lists and
  send them as JSON under the existing channel key. Name selection must
  reorder both lists together. Global naming belongs in the driver/project,
  not a second set of model-facing aliases inside Deploy.

## Current Channel Support

Observation channels derive from `ObsChannelBase`. The current implementation
supports:

- `ImageChannel` for image observations.
- `CameraInfoChannel` for camera projection data.
- `JointStateChannel` for measured joint positions.

Action channels derive from `ActionChannelBase`. The current implementation
supports:

- `JointCommandChannel`: joint-position commands using
  `sensor_msgs/msg/JointState`.
- `PoseCommandChannel`: observation-relative `[T, 7]` xyz meters and
  quaternion wxyz, normalized and published as a `nav_msgs/msg/Path` with
  exactly one PoseStamped per control tick.
  The configured `frame_id` names the reference body frame at the original
  observation timestamp. Every Path retains that request's reference stamp:
  the latest ROS message header stamp in the approximately synchronized
  snapshot (an approximate common acquisition reference). Pose reference-timestamp context
  stays local to the request/chunk, including async pending handovers;
  explicit `observation_config.timestamp_channel` optionally forwards
  `timestamp_ns` in the HTTP multipart payload. The inner pose stamp is the observation time
  plus `(original_row_index + 1) / control_frequency`, rounded to nanoseconds.
  Both headers name the body frame at observation time. Inner sample times
  determine velocity differences, not coordinate references or a new schedule.
  Pose RTC tails are unsupported because their
  origin cannot be reused without transformation.

The optional `velocity` and `effort` fields populated by
`JointCommandChannel` are auxiliary fields of that joint-position message;
they do not make the channel a velocity-control or force-control interface.

## Extension Boundary

- Add a new observation representation by deriving a channel from
  `ObsChannelBase`, registering it in the observation discriminated union, and
  adding the corresponding message decoder.
- Add a new control mode by deriving a channel from `ActionChannelBase`,
  registering it in the action discriminated union, and adding the
  corresponding action encoder and publisher behavior.
- Velocity control, effort/force control, Cartesian pose control, trajectory
  control, or other higher-level modes should use distinct action-channel
  kinds with explicit message semantics. Do not overload
  `JointCommandChannel` or infer control mode from a topic name.
- Each new channel must define its units, ordering, shape, timing semantics,
  message type, validation rules, and mapping to the model-server field.
- Keep robot SDK calls and controller-specific behavior outside the generic
  deploy node. Adapt them behind ROS 2 topics and message types.

## Ownership by Module

- `config.py` and `src/config.cpp` define channel schemas and validate
  configuration contracts.
- `src/obs_manager.cpp` subscribes, synchronizes (`approx_time_sync.hpp`),
  decodes/encodes (NPY/JPEG/JSON), and snapshots observations.
- `src/model_request.cpp` owns model-service HTTP multipart request and
  response transport.
- `src/action_exec.cpp`, `src/command_limiter.cpp`, and
  `src/trajectory_stitcher.cpp` validate action sequences, apply step limiting
  and OSQP trajectory stitching, and publish control messages.
- `src/sync_node.cpp` and `src/async_node.cpp` orchestrate scheduling and node
  lifecycle without adding embodiment-specific conversions.

## Invariants

- Never hardcode a robot's topic names, message types, or joint names in the
  generic node path.
- Reject missing, malformed, or dimensionally inconsistent model outputs
  before publishing them.
- Reject inconsistent channel horizons and malformed pose rows before
  executing a chunk. Validate individual joint rows when publishing them.
- Keep observation decoding and action encoding explicit and testable at the
  channel boundary.
- Only joint-position channels enter joint limiters and stitchers.
  Deploy never invents a zero/identity pose on exhaustion or
  invalidation. Downstream controllers own tracking, odometry, velocity
  generation, and stopping using fresh Deploy enabled status, routing state,
  and target freshness/command timeout.
- Preserve the separation between model transport, ROS 2 transport, and robot
  control semantics.

## C++ Runtime & Transport Notes

- `sync_node` and `async_node` are implemented in C++ (`src/sync_node.cpp`, `src/async_node.cpp`) using `config.cpp`, `obs_manager.cpp`, `model_request.cpp`, `action_exec.cpp`, and `trajectory_stitcher.cpp` (OSQP v1.x).
- Image channels support `transport_encoding` (`"npy"` or `"jpeg"` with `jpeg_quality`), and `observation_config.timestamp_channel` optionally forwards `timestamp_ns` in the inference request.

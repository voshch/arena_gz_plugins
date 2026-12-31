# arena_gz_plugins

gz-sim 10 (Jetty) C++ plugins for Arena-Rosnav: server-side **system** plugins
(`PedSkeletonPlugin`, `ArticulatedDrive`, `CarryWeld`, `RobotTeleport`, `ObjectPoses`, `RenderPoses`, `ClockPublisher`) and a **GUI** plugin (`ViewportCamera`).

## PedSkeletonPlugin

Drives Gazebo **actor** pedestrians from the `arena_peds` topic (`arena_people_msgs/PedestrianFrame`): it positions
each actor and poses its skeleton per bone from the wire body pose, so the
in-sim body renders the same articulated gait as Isaac.

### What it does

`Configure` starts an `rclcpp` node on a dedicated spin thread that discovers and
subscribes to every `*/arena_peds` topic (any number of env namespaces), or to
every topic ending in `<topic_suffix>` when the plugin SDF sets one. Each `PreUpdate` (sim thread) snapshots the latest pedestrian state and,
for every actor whose `Name` matches a frame row's `name`:

1. **Position** — sets `components::TrajectoryPose` to the ped's world pose and
   zeroes `components::Pose`. gz renders an actor at `Pose * TrajectoryPose`, so
   zeroing `Pose` makes `TrajectoryPose` the absolute pose. Between the ~10 Hz
   `arena_peds` samples the position is dead-reckoned by the ped's twist (re-anchored
   on each fresh sample, clamped to `kMaxExtrap`) so the body slides smoothly instead
   of stepping.
2. **Skeleton**: sets `components::BoneTransforms`, the local transform of every
   skin bone, from the ped's `body_rotations` row and driven joints (see below). Templates that cannot be
   bone-driven fall back to the clip scrub: when moving, `components::AnimationName`
   is the `walk` clip and `components::AnimationTime` advances by
   `speed / kWalkRefSpeed` per second, where `kWalkRefSpeed` is walk.dae's natural
   stride speed (1.384 m over its 5.79 s clip = 0.239 m/s), keeping the feet planted
   at the ped's ground speed. Below `kIdleSpeed` it switches to the stationary `idle`
   clip, advanced in real time, so the body stands with light motion instead of a
   frozen walk frame.

`arena_peds` carries the full active ped set per message, so a name that was present
and is now absent has been **ejected**: the plugin drops its state and removes the
actor entity (`RequestRemoveEntity`), so despawn is driven entirely by topic absence
(no `set_pose`/delete from the runtime needed).

Both components flow through gz's `RenderUtil` to the GUI **and** `gpu_lidar`.

### Per-bone driving

`components::BoneTransforms` (gz-sim) carries each skeleton bone's local transform
by name and takes precedence over `AnimationName`/`AnimationTime` on the render side.
The `rig/<name>.rig` beside the actor SDF maps the body rig of
`BODY.md` onto the skin. It is a stored numpy zip read without dependencies:
`joints` names each joint with its parent index and neutral-stance world rotation,
`bones` the skin bones following a joint with an `offset` quaternion and a `weight`
(several rows for one joint are a chain), `soles` the joints whose bones carry the
sole points and `drivers` the driven joints with their `bones` and `axes`. A file with
`rig/version` above 1 is ignored with a warning. Wire joints the rig lacks are ignored
and rig joints missing from the wire stay in their stance.
The rest pose is the `idle` clip's first frame per bone (the skin transform for the
root and for bones without a channel). Each tick the ped's `body_rotations` row (a NaN rotation keeps the joint's stance), buffered
per ped and sampled 1.5 periods behind sim time, composes down the joint parents to a
world rotation per joint `G`, a mapped bone's world rotation is `G * offset`, a chain
bone takes the cumulative weight share of its joint's angle, and the bone's local
rotation is taken against its parent bone. `body_root_offset` moves the top bone. Bones
the rig does not map keep their neutral local rotation, the first frame of an optional
`neutral` clip (the rest pose without one) with the mapped bones at the stance. Each
driven joint (`driven_name`, `driven_position`) turns its driver's bone about its axis on top of that neutral
rotation. A blend weight slerps from the rest pose to that wire pose and ramps to zero
when the wire is older than 0.5 s, so a ped without a fresh wire shows the rest pose.
The actor then stands on its lowest sole point: a heel and a toe point per foot, the
lowest skin vertices behind and ahead of the foot's middle, ride on the bones of the
`soles` joints, and the actor moves along the wire pose's up axis each tick until the
lowest of them is level with the pose, the floor for a standing ped. A rig with a
`from: distance` driver (a wheelchair) has none and keeps the SDF ground offset. A
template without a `.rig` file, a `.dae` idle clip or a skin skeleton keeps
the clip-scrub path. The pose math is in `include/arena_gz_plugins/BodyRig.hh`.

`BoneTransforms` is not in stock gz-sim 10. It comes from the gz-sim overlay that
`arena feature gazebo update` builds, which then rebuilds this package. CMake checks
for the component, and a build against stock gz-sim warns and clip-scrubs every
actor.

```xml
<plugin filename="PedSkeletonPlugin" name="arena_gz_plugins::PedSkeletonPlugin">
  <enabled>true</enabled>
  <topic_suffix>/sim_peds</topic_suffix>
</plugin>
```

### gpu_lidar rationale

Arena uses `gpu_lidar`, a rendering sensor that forces a server-side render scene
even headless. The actor (positioned and animated by this plugin) is therefore in
the scene during the lidar sweep, so the robot perceives a moving, articulated body
rather than a static capsule. That makes the in-sim animation perceptually
load-bearing in headless RL training, not just cosmetic.

### Launch toggle

```
ped_skeleton_enabled:=true   # default
ped_skeleton_enabled:=false  # skip plugin injection
```

When enabled, `arena_bringup/launch/simulator/sim/gazebo/gazebo.launch.py` injects a
`<plugin filename="PedSkeletonPlugin" .../>` element into the world SDF and points
`GZ_SIM_SYSTEM_PLUGIN_PATH` at the built library.

### Actor asset

The pedestrian is `arena_simulation_setup/assets/Common/Pedestrian/arenian/arenian.sdf`:
an `<actor>` with a skinned `<skin>` mesh and `<animation name="walk">` /
`<animation name="idle">` clips. `idle` is the rest pose of the per-bone path
and, with `walk`, the clip the fallback passes to `AnimationName`. A bundle whose
rest pose is not its neutral stance (a seated wheelchair user) adds
`<animation name="neutral">` with that stance.

## ArticulatedDrive

Model plugin of every articulated object arena_runtime spawns in Gazebo
(`_articulated_sdf` in `gazebo_simulator.py` writes it into the model SDF). It
takes one `<joint name stiffness damping effort wraps initial/>` per movable
joint, sets each joint to `initial` at rest on its first update, and from then
on reads `gz.msgs.Double_V` commands on `/model/<model>/articulated/command`,
three values per joint in the configured order: reference, drive (0 or 1) and
place (1 sets the joint onto the reference at rest). While a joint's drive is on
it applies `stiffness * error - damping * velocity`, clamped to `effort`, the
error taken the short way round for a `wraps` joint. Off, the joint moves only
under its SDF `<dynamics>` damping and friction and its contacts. Joint
positions go out on `/model/<model>/articulated/state` as `gz.msgs.Double_V`
at 60 Hz of sim time and right after a placement.

## CarryWeld

World plugin that holds a carried model to a link of a robot on every physics
step.
Load it in the world: `<plugin filename="CarryWeld" name="arena_gz_plugins::CarryWeld"/>`.
The gz service `/world/<world>/carry_weld` takes a `gz.msgs.StringMsg_V` of four
strings (`weld` or `unweld`, child model, parent model, parent frame) and
answers a `gz.msgs.Pose`. `weld` resolves the parent frame to its link, a link
name directly or an SDF frame kept from a fixed joint the URDF to SDF conversion
lumped (tiago `arm_tool_link` resolves to `arm_7_link`), stores the child's pose
in that link and replies the child's pose. Each PreUpdate then sets the child's
world pose with `Model::SetWorldPoseCmd`, which also moves static models, and
zeroes its canonical link's velocity. Its collisions have bitmask 0 while held,
so it neither pushes the fingers nor the robot. `unweld`
drops the hold and replies the child's current world pose. The reply result is
false when a model or frame is missing or nothing was welded. A hold ends when
the child or the link is deleted, and the child gets its collision bitmasks back.

## RobotTeleport

World plugin that places a model at a pose with every joint at rest and its base
at rest or at a given velocity. It works while the world is paused.
Load it in the world: `<plugin filename="RobotTeleport" name="arena_gz_plugins::RobotTeleport"/>`.
The gz service `/world/<world>/robot_teleport` takes a `gz.msgs.Odometry` and
answers a `gz.msgs.Boolean`. The header data `name` names a model of the world and
`id`, when given, is its entity id and wins over the name. The pose is the model's
world pose, the twist the world velocity of its canonical link, zero when the
message has none. Joint positions stay as they are. The reply is false when the
model is missing or the pose or twist is not finite. The velocity acts for one
update, then physics and the controllers move the model on. A request whose
header stamp, a wall time, is over 4 s old when the world takes it is dropped,
and one the world has not taken within 4 s is withdrawn, both with a false reply,
so a teleport lands while its caller still waits or not at all.

## ObjectPoses

World plugin that publishes where physics has the loose objects of the world,
injected by `gazebo.launch.py` into every world with physics. On
`/gazebo/object_poses` (`tf2_msgs/TFMessage`, `world -> <model>`, stamped with
sim time) it sends every non-static top-level model without joints, so robots
and articulated objects are left out. A message holds the models that moved
more than 0.1 mm or turned, at most one every 30 ms of sim time, and all of them
every second and when a subscriber joins. Without a subscriber it reads nothing.

## RenderPoses

Shows another simulator's physics in a gazebo world without physics
(`sim:=gazebo` with another `sim.physics`). Each `tf2_msgs/TFMessage` on
`/gazebo/render/poses` moves the world clock to its stamp, sets the model and
link poses it names, then pauses the world until the next packet. One world
iteration renders the sensors of a single due time, so the last 160 us before a
stamp run as eight iterations.

With `ARENA_RENDER_DOMAINS` set (comma separated ROS domains) it subscribes
`/gazebo/render/poses` in each of them, so several runtimes share one Gazebo.
It keeps one queue per domain and steps to the earliest head stamp once every
domain holds a packet, placing every queued packet at or before that stamp
first, so the clock stays monotone and each runtime's frames carry its own
stamps. A domain whose last packet is behind the world clock (it joined late,
restarted or rejoined) is moved onto it: from then on its stamps count that far
later, it holds the others like any domain, and the plugin publishes the offset
on `/gazebo/render/offset` in its domain. The runtime bridges its frames through
`render_restamp`, which moves each frame back by that offset onto the runtime's
own clock. The envs of one runtime publish in the same domain, so a packet less
than 1 s behind the newest of its domain is another env's and moves nothing. A
domain that stays
silent for 30 s (since its last packet, or since the first packet of any domain
if it has not published yet) no longer holds the others back and rejoins with
its next packet. A paused runtime holds the others for up to these 30 s.
`PedSkeletonPlugin` subscribes `*/arena_peds` in the same domains.

## ClockPublisher

World plugin that publishes sim time on `/clock`, injected into every world by
`gazebo.launch.py` except the physics-off one, whose time the pose packets set.
Its `Reset` keeps the plugin, and a period set at run time, through a world
reset (gz reloads a system without one). A time goes out when it is the first past a multiple of
`<period>` (seconds, default 0.02, 0 = every physics step), when sim is paused at
it (a pause or the end of a step request) and when it is behind the last one (a
reset). A time never goes out twice in a row. The gz service
`/world/<world>/clock_period` takes a new period as a `gz.msgs.Double` and answers
a `gz.msgs.Boolean`.

```xml
<plugin filename="ClockPublisher" name="arena_gz_plugins::ClockPublisher">
  <period>0.02</period>
</plugin>
```

## ViewportCamera

Exposes the GUI **viewport user-camera** (the interactive 3D view) over ROS 2, so
external scripts can frame and record scenes without touching gz. It is a
`gz::sim::GuiSystem`: it runs in the GUI process, drives the user-camera on the
render thread, and samples reference-frame entity poses from the ECM every frame.

### ROS interface

All under the global `/arena/viewport` namespace (one viewport per runtime,
regardless of how many envs are attached):

| Endpoint | Type | Direction | Effect |
| --- | --- | --- | --- |
| `set_view` | `arena_runtime_msgs/srv/ViewportSetView` | call | one-shot: look from `eye` toward `target` (points in the current reference frame); `fov` (rad) `<= 0` keeps the current value, `clip_near` (m) 0 keeps the current value and `< 0` restores the camera's own. Snaps immediately, then releases the camera back to manual control. |
| `set_reference_frame` | `arena_runtime_msgs/srv/ViewportSetReferenceFrame` | call | sets the frame that `set_view` and `cmd_view` poses are expressed in. |
| `cmd_view` | `arena_runtime_msgs/msg/ViewportView` | subscribe | keyframe stream; plugin buffers and interpolates by time each render frame. QoS: best-effort, keep-last-64. |
| `set_projection` | `arena_runtime_msgs/srv/ViewportSetProjection` | call | `"perspective"` or `"orthographic"`. |
| `set_cutaway` | `viewport_control_msgs/srv/ViewportSetCutaway` | call | hide the first `depth` walls between the camera and the floor it looks at, 0 shows every wall. |
| `capture` | `arena_runtime_msgs/srv/ViewportCapture` | call | snap to an exact pose, render, and return the frame (`rgb8`). The deterministic-recording primitive: it composes the world pose (`reference * local`, the same composition as the live drive), renders that frame on the render thread, reads the pixels back, and returns them. Synced to the render thread via a condition variable, the call blocks (up to 15 s) until the render thread renders the pose and hands back the pixels. Request also carries `world_orientation` (true keeps the aim world-stable), `fov` (rad, `<= 0` keeps the current value), `clip_near` (m, as in `set_view`) and `min_sim_time`: a non-zero value defers the grab until the GUI's sim time reaches it (up to 15 s). Such a gated capture then pulls one full state from the server (`/world/<name>/state_async`) and hands it to the GUI before grabbing, because the scene broadcaster throttles pose updates on wall time and a stepped sim's single iteration is rarely published, which left the rendered scene several frames stale. |
| `camera_pose` | `geometry_msgs/msg/PoseStamped` | publish | live camera pose, ~10 Hz, in the `map` frame. |

**Pose composition.** Each render frame the camera world pose is `reference_frame * local_pose`. The reference frame is one of:
- World origin (default, identity).
- A constant pose (supplied via `set_reference_frame` with `has_pose: true` and `entity` empty).
- A tracked entity: every frame the plugin looks up the entity's live world pose, from the ECM by name, else from TF in `map` (`entity` non-empty).

The local pose comes from `set_view` (one-shot) or the `cmd_view` stream (continuous).

**`set_reference_frame` fields:**
- `string entity`: what to track, a TF frame id (e.g. `env_0/jackal/base_link`, the same string every backend accepts) or a gz entity name (e.g. the model `env_0/jackal`). Empty selects a constant or latched frame.
- `geometry_msgs/Pose pose`: constant reference pose, used when `entity` is empty and `has_pose` is true.
- `bool has_pose`: see above.
- `uint8 mode`: `FULL`=0 / `YAW_ONLY`=1 / `POSITION_ONLY`=2. Controls how much of a tracked entity's rotation the local offset inherits. Ignored when no entity is tracked.
- Latch semantics: `entity` empty and `has_pose` false freezes the reference at its current world pose. The camera stays put (local offset intact) without a jump. Supplying an explicit pose is the same operation with a pose you provide instead of a snapshot.

**`cmd_view` fields** (`ViewportView` message):
- `geometry_msgs/Pose pose`: camera pose in the current reference frame.
- `builtin_interfaces/Time target_time`: wall time the pose should be reached (keyframe timestamp).
- `bool world_orientation`: true keeps the camera aim world-stable, false rotates the aim with the reference frame.
- `float64 fov`: radians, `<= 0` keeps the current value.
- `float64 clip_near`: near clip distance in m, 0 keeps the current value, `< 0` restores the user camera's own.

**Wall cutaway.** While a depth is set, `Update` lists the wall models twice a second (`<env>/wall_<n>` and its `<env>/wall_<n>_obj_<i>`, and every door leaf and cabin panel, whose visual is named `in_wall`) with their box visuals, and each render frame, captures included, `viewport_cutaway::hidden_walls` picks the walls in front of the view. Their visuals are switched off in the GUI's render scene. The server renders robot cameras and gpu_lidar from its own scene in another process, so they and the physics keep every wall.

**Keyframe jitter buffer.** The helper stamps each keyframe `now + LEAD` (0.3 s) and publishes best-effort keep-last-64. Each render frame the plugin samples the buffer at clock-now by lerp/slerp between the two bracketing keyframes, clamped at the ends. Publish rate and transport gaps up to ~300 ms are invisible because keyframes lead the clock, and there is no per-frame smoothing. Trade-off: the live view trails real time by ~LEAD, fine for scripted playback. A live stream (or tracked entity) drives the camera every frame and holds it (last pose persists if the stream stops), issue `set_view` to release back to manual control. A pending `capture` request is fulfilled on the render thread (`MaybeCapture`) like the live drive: the render frame composes and renders the requested pose, grabs the pixels, and signals the waiting service call.

### Sim portability

Interpolation runs inside the render loop of each simulator's plugin (sampling the buffer at the exact render instant, next to the camera, no extra transport). The logic is sim-agnostic: the only irreducibly sim-specific surface is a thin **CameraBackend** (set/get camera world pose, set projection, set fov, resolve a named entity's world pose). Everything else (keyframe buffer + interpolation, reference-frame composition, drive model, grab-to-release, the ROS services/topics) belongs to a sim-agnostic **ViewportController**. A new sim = implement the ~5-method backend, not the controller. Current status: `ViewportCamera` holds this logic inline as the reference implementation with the interpolation core (`SampleBuffer` + `Keyframe`) already factored out; the full ViewportController/CameraBackend extraction is the next step. Honest caveat: gz plugins are C++ and Isaac is Python, so "shared" means two direct-mirror controllers (~80 lines each), not one binary.

`entity` is resolved as a scene entity name first (sim_path, e.g. `env_0/jackal`) and as a TF frame otherwise (e.g. `env_0/jackal/base_link`). Poses are in the world frame, which Arena pins to `map`.

The same surface is mirrored in-process by `ViewportITF` on `BaseSim`
(`viewport_set_view` / `viewport_set_reference_frame` / `viewport_stream_view` /
`viewport_set_projection` / `viewport_camera_pose`); the Gazebo adapter implements it
by calling the services and publishing to `cmd_view`.

### Examples

```bash
# point the camera at the origin from above (one-shot, snaps)
ros2 service call /arena/viewport/set_view arena_runtime_msgs/srv/ViewportSetView \
  "{eye: {x: 0, y: 0, z: 12}, target: {x: 0, y: 0, z: 0}, fov: 0.0}"

# attach the reference frame to env_0/jackal (camera now follows the robot)
ros2 service call /arena/viewport/set_reference_frame \
  arena_runtime_msgs/srv/ViewportSetReferenceFrame \
  "{entity: 'env_0/jackal', has_pose: false, mode: 0}"

# stream a smooth offset pose (publish continuously for orbits / flybys)
ros2 topic pub --once /arena/viewport/cmd_view arena_runtime_msgs/msg/ViewportView \
  "{pose: {position: {x: -4, y: 0, z: 3}, orientation: {w: 1}}, world_orientation: false, fov: 0.0}"
```

### Launch

`gazebo.launch.py` derives a gui.config at launch from gz's own default
(`~/.gz/sim/10/gui.config`): it appends this plugin, pins the render engine, sets the window title through its `<window_title>` (none with `anon:=true`), and passes
the result via `--gui-config`, with `GZ_GUI_PLUGIN_PATH` pointed at the built library.
`--gui-config` replaces the whole plugin list (gz does not merge), so starting from the
default is what keeps the rest of the GUI intact. gz only writes that default on its
first GUI run, so on a pristine container the first launch loads gz's built-in default
without this plugin and it loads from the next launch on. Only active when the GUI runs,
so `headless:=true` (server-only `-s`) skips it and the services are absent.

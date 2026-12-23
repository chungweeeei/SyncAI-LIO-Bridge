# syncai_lio_bridge (Rust)

The ROS 2 package `syncai_lio_bridge`, written with [`ros2_rust`](https://github.com/ros2-rust/ros2_rust)
(`rclrs` 0.8), plus a Docker environment for developing it on its own.

It is a Rust port of the C++ (rclcpp) `syncai_lio_bridge` SyncAI-Robot-Workspace carried before
this package took its place, and **its external interface is deliberately that node's**: the node
name `lio_bridge_node`, the executable `lio_bridge_node`, the launch file `lio_bridge.launch.py`,
parameter names, topics, frames, message types and QoS are all the same, so nothing else in the
stack changed. The C++ source is no longer in the Workspace's tree (its git history has it): this
README describes the node as it is, and [Differences from the C++
version](#differences-from-the-c-version) below lists every place the port knowingly deviates.

**This repo is itself a single colcon package** (`package.xml` / `Cargo.toml` live at the root).
Like SyncAI-Robot-State and SyncAI-Robot-Driver-Manager, whose layout and conventions it follows,
it is pulled into SyncAI-Robot-Workspace with vcstool as `src/syncai_lio_bridge`.

## The node

One node, `lio_bridge_node`, that turns the Point-LIO estimate into the planar TF
chain the nav stack expects. It is **the robot's only odometry source and its localization
provider** — it replaces wheel odometry *and* AMCL at the same time.

```
  localizer            pointlio                      URDF (robot_state_publisher)
      │                    │                                    │
   map ──► <id>/pointlio_odom ──► <id>/pointlio_body  <id>/base_link ──► <id>/lidar_top_imu
      (TF, the localizer's)    (TF + pointlio/lio_odom)   (static, via <id>/lidar_top: the
                                                           lidar_top and lidar_top_imu joints)
                                        │
                                        ▼
                               ┌─────────────────┐
                    livox/imu ─►   lio_bridge    │
                                └────────┬────────┘
                    ┌────────────────────┼────────────────────┐
                    ▼                    ▼                    ▼
          map ──► <id>/odom     <id>/odom ──► <id>/base_link   /<id>/odom
        (TF, AMCL replacement)        (TF, the odom chain)   (nav_msgs/Odometry)
```

There is no wheel odometry — the chassis publishes none — and nothing else in the stack
broadcasts `odom → base_link` or `map → odom`. The diagram's names are the G23's; on an M20 the
IMU is the vendor's `/IMU` and the link is `<id>/imu` (see "Parameters").

### Inputs

| Input | Kind | Source | Used for |
|---|---|---|---|
| `pointlio/lio_odom` | `nav_msgs/Odometry`, SensorData QoS | Point-LIO | Pose (`lio_odom → lio_body`) and body-frame linear velocity |
| `imu_topic` (G23 `livox/imu`, M20 `/IMU`) | `sensor_msgs/Imu`, SensorData QoS | The IMU Point-LIO's body frame is: the Livox MID360 driver's, or the M20 vendor stack's body IMU | Yaw rate |
| `base_frame → lidar_frame` | TF (static, via `/tf_static`) | `syncai_bringup`'s URDF | The lidar mount extrinsic |
| `map_frame → <lio_odom frame>` | TF (via `/tf`) | `syncai_localizer`, from its start (the identity until it has registered against a map) | The map correction |

Both sensor subscriptions use SensorData (best-effort) QoS, which is compatible with either a
reliable or a best-effort publisher. The TF subscriptions use tf2's own listener QoS (reliable,
depth 100, `/tf_static` transient-local).

The LIO odom frame is **not** a parameter: it is read from the incoming message's
`header.frame_id`. Point-LIO's `world_frame` is configured per setup (`<robot_id>/pointlio_odom`
on this stack, `lio_odom` upstream), so taking it from the header means a rename there needs no
change here.

### Outputs

| Output | Type | QoS |
|---|---|---|
| `<odom_frame> → <base_frame>` | TF broadcast on `/tf` | reliable, depth 100 |
| `<map_frame> → <odom_frame>` | TF broadcast on `/tf` | reliable, depth 100 |
| `odom` | `nav_msgs/Odometry` | reliable, depth 10 |
| `odom_low_rate` | `nav_msgs/Odometry`, the same messages thinned to 20 Hz | reliable, depth 10 |

`odom_low_rate` is for the consumers that only show the pose (the backend's console, which
deserialises every message in Python): every tick that falls due on a 50 ms period, so 40 / 60 ms
apart at the launch's 50 Hz and every tick at 20 Hz or below.

All of them are produced by a single timer at `publish_rate` (50 Hz from the launch, 20 Hz the node's
default), independent of the
~10 Hz rate at which LIO actually updates — each tick carries the latest LIO pose from its stamp
to `now` with the IMU (see "The pose is carried to now").

### The math

**odom → base_link.** Point-LIO's "body" frame is physically the lidar's built-in IMU, so the
static extrinsic to that IMU — the lidar mount plus the IMU's offset inside the lidar, both from
the URDF — maps it back to the robot base:

```
odom→base  =  (lio_odom→lio_body) · (base_link→lidar_top_imu)⁻¹
```

then projected to 2D. The static extrinsic is looked up once and cached; until it resolves, the
node logs a throttled "waiting for base_link -> lidar_top_imu" and publishes nothing.
`lidar_top_imu` is the G23's name for that IMU; which link it is comes from the robot model's
params file (`lidar_frame`, the M20's is `imu`), see "Parameters".

**map → odom.** The AMCL-style correction, computed exactly as AMCL does — the map-frame pose
minus the odom-frame pose:

```
map→base  =  (map→lio_odom) · (lio_odom→base)
map→odom  =  P2D(map→base) · P2D(odom→base)⁻¹
```

The first line composes the **unprojected** LIO transforms, so `map→base` is the full 3D pose; it
is projected only once, in the second line, where both operands of the subtraction are 2D. That
keeps the result planar and consistent with the `odom → base_link` that was just broadcast,
without throwing away the tilt before the map-frame composition. Both formulas live in
`src/lio_bridge_node/bridge.rs` and are unit-tested there, including the invariant that
`map→odom · odom→base` reproduces the planar `map→base`.

### Everything is projected to 2D

`Pose2D::project()` keeps `x`, `y` and `yaw = atan2(R[1][0], R[0][0])`, and zeroes `z`, roll and
pitch. This happens before every broadcast so the planar half of the nav stack never sees a
tilted frame — which matters here more than on a wheeled robot, because the quadruped's body
pitches and rolls with every gait cycle and the G23's lidar is mounted at a 0.25 rad tilt.

The stack navigates on 3D maps only, but what still needs the projection is the nav2 half of it,
not the obstacle data:

- **`odom`'s XY plane must be level.** The controller's local costmap is a 2D grid in `odom`, and
  its terrain layer reads heights as `odom` z. `map → odom` is the planar difference above, so
  `odom` never picks up a roll, pitch or z drift.
- **The controllers are planar.** MPPI and RPP 3D (nav2 ports) take the robot pose as
  (x, y, yaw), transform the plan into the robot frame, measure lookahead with `hypot(x, y)` and
  command `cmd_vel` vx / vy / wz. A `base_link` swaying with the gait would mix the path's height
  into its x on a stair and shake the carrot and MPPI's initial state every step.
- **The `odom` twist is a ground velocity**, with no vertical component mixed in.
- **The charge approach** (`track_pose`) takes every sighting of the charger's tag into `odom`,
  filters the target there and steers on it, so it relies on `odom` staying planar for the whole
  approach. (Docking, which this bullet was written for, left the workspace on 2026-11-12.)

The terrain layer itself would not care: it transforms `pointlio/body_cloud` from
`<id>/pointlio_body` through the 3D `map → <id>/pointlio_odom → <id>/pointlio_body` branch, never
through `base_link`. (The older reason given here — a costmap fed a tilted `base_link` smears
obstacles — was the 2D obstacle layer's, removed from the workspace on 2026-10-28.)

**Height does not come from this chain.** Every consumer that needs the ground under the robot
(the planner's start, both 3D controllers, the controller server's goal check, the task runner's
waypoint drop, the localizer's last pose, `syncai_robot_state`) reads `<id>/pointlio_body`'s z in
`map` minus `lidar_height` (the G23's 0.481 m, the M20's 0.60 m; one value per robot model, kept
equal across their params). That subtraction ignores pitch: the G23's lidar sits 0.195 m ahead of
`base_link`, so on a 30° stair its ground estimate is off by about 0.1 m — inside the stack's z
tolerances, but not zero.

### Angular velocity comes from the IMU

`odom.twist.twist.angular.z` is the gyro `z` of the IMU Point-LIO's body frame is (`imu_topic`:
the G23's lidar IMU on `livox/imu`, the M20's body IMU on `/IMU`). The robot is treated as planar,
so gyro z is the yaw rate. Linear x/y come from LIO's own body-frame twist. Until a first sample
arrives the value is 0 and the node says so in a throttled WARN.

This is a deliberate choice, not a fallback: `pointlio_node` does fill `twist.angular` from its
EKF output-model state, but with `gyr_cov_output: 1000.0` that estimate tracks the raw measurement
almost instantly and was measured 5.9x noisier than the gyro at standstill (robot01, 2026-09-21).
The twist is what consumers actually use: `syncai_controller`, `syncai_task_runner`'s odom
smoother and `syncai_robot_state`. None of them read the pose out of this topic.

### The pose is carried to now

A `pointlio/lio_odom` is old when it arrives: its stamp is the end of the scan, and Point-LIO
publishes it only after the scan merger's hold-back and the filter's work. On robot01's M20
(2026-11-30, 2 min of A ↔ B goals) it arrived 139 ms after its stamp (p90 235 ms), and this node
republished it for up to one more tick: the controllers saw the robot 0.18 s late, with a stamp
that said `now`. An in-place turn at 0.92 rad/s overran its goal heading by 0.26–0.30 rad.

So every tick extrapolates the pose from its stamp to `now` (`extrapolate.rs`): the rotation is
the integral of the gyro over that interval (all three axes, in the body frame, so a tilted IMU
turns about its own axis), and the translation is LIO's body-frame velocity, held in the body and
carried along that rotation (walking while turning traces an arc). Only the odom chain moves; the
`map → odom` correction comes out the same, because it is computed from the same pose. The odom
topic's twist is unchanged.

What a consumer reads is then as old as the time since the last tick: at 20 Hz the controller
saw the pose 36 ms late during a turn (median; 30 ms of it the tick's age), so the launch
publishes at 50 Hz (2026-11-30). The cost is 2.5x the messages, each a single transform or an
`Odometry`.

`max_extrapolation` caps the interval: a LIO that stops is carried that far past its last stamp
and then held, never run away with. `0` publishes the pose as it came. The gyro's bias, which
Point-LIO estimates and this node does not, is ~0.005 rad/s: under 1 mrad over a tick. The stamps
of `lio_odom` and the IMU must be on the clock `now` is on, which they are on both robots (the
IMU's arrive within 2 ms of their stamps); under `use_sim_time` that is `/clock`.

### Two-stage startup

The node deliberately does **not** wait for localization before publishing the odom chain,
mirroring AMCL, where `odom → base_link` exists before an initial pose is given:

1. As soon as `pointlio/lio_odom` and the lidar extrinsic are available, it broadcasts
   `odom → base_link` and publishes the `odom` topic. The robot can be driven; the costmaps'
   `odom`-frame local costmap works.
2. `map → odom` additionally requires `map → <lio_odom frame>` from `syncai_localizer`, which
   broadcasts it from its start: the identity while it has no map or has not registered against
   one yet, its registration after that. So on the robot the correction follows the odom chain
   within moments, and a throttled "waiting for TF (relocalized yet?)" means the localizer is not
   up (the wording is from when that transform appeared only after a relocalize). The first
   correction logs `localization bridged: map -> <id>/odom = (x, y, yaw …)` exactly once. **That
   line says the chain is connected, not that the robot is localized** — an identity correction
   logs it too. Whether the position can be trusted is `syncai_robot_state`'s `state`, judged
   from the localizer's `localization_status`; this node knows nothing about it.

`src/lio_bridge_node/tick.rs` decides which of these a tick is, and its unit tests hold the order.

### Parameters

The launch file passes everything that is the same on every robot inline; the two values that
describe the robot's IMU come from **`params/models/<robot_model>.yaml`** (2026-11-25), picked by
the system INI's `[system] robot_model` (`g23` when the key is absent), the layout
SyncAI-Robot-State and SyncAI-Robot-Driver-Manager have:

| File | `lidar_frame` | `imu_topic` |
|---|---|---|
| `params/models/g23.yaml` | `lidar_top_imu` (the MID360's own IMU, under `lidar_top` in `G23.urdf`) | `livox/imu` (relative, the Livox driver's) |
| `params/models/m20.yaml` | `imu` (the body IMU in `M20.urdf`) | `/IMU` (absolute: the vendor stack's, published with no namespace) |
| `params/models/m20/seyond.yaml` | `seyond1_imu` (seyond1's IMU, published by seyond_lidar_driver's launch) | `iv_imu1` (relative, the Seyond driver's) |

The last is a **lidar source**: with `[sensor.lidar] source: seyond` in the INI the launch lays
`params/models/<robot_model>/<source>.yaml` over the model's file, key by key, and refuses to start
without it -- the M20's two Seyond lidars with seyond1's IMU in place of the RoboSense and `/IMU`,
which makes that IMU Point-LIO's body frame. `mid360`, `mid360s` and `robosense` are the models' own lidars and add nothing.

Both were written into the launch file and `subscribers.rs` for the G23 until then. On an M20 —
whose URDF has no `lidar_top_imu`, and whose IMU is not on `livox/imu` — the node waited for its
extrinsic for good and published nothing. The launch **refuses to start** on a model with no
file, or a file that leaves either key out or empty (the code defaults are the G23's); the files
are keyed on a bare `/**`, since rclrs does not expand `/**/lio_bridge_node`. A new model's file
needs a colcon build of this package before the launch finds it.

All parameters are **load-time only** and declared read-only, so `ros2 param set` is rejected
rather than silently ignored.

| Parameter | Default (node) | Launch value | Notes |
|---|---|---|---|
| `map_frame` | `map` | `map` | Never namespaced |
| `base_frame` | `base_link` | `<robot_id>/base_link` | |
| `odom_frame` | `odom` | `<robot_id>/odom` | |
| `lidar_frame` | `lidar_top_imu` | `<robot_id>/<the model file's lidar_frame>` | The URDF link of the IMU Point-LIO's body frame is (G23 `lidar_top_imu`, `lidar_top` until 2026-10; M20 `imu`) |
| `imu_topic` | `livox/imu` | the model file's | `sensor_msgs/Imu` read for the yaw rate; a relative name resolves under `/<robot_id>` |
| `publish_rate` | `20.0` | `50.0` | Hz; a non-positive or non-finite value falls back to 1 Hz. 50 in the launch since 2026-11-30 (see "The pose is carried to now") |
| `transform_tolerance` | `0.1` | `0.1` | Seconds the TF stamp is future-dated; negative / NaN becomes 0 |
| `max_extrapolation` | `0.35` | `0.35` | Seconds past its stamp the LIO pose is carried with the IMU (see "The pose is carried to now"); clamped to 1.5, negative / NaN becomes 0 = off |
| `use_sim_time` | — | **`false`** | No `/clock` on the real robot; pass `use_sim_time:=true` only against a simulator |

`transform_tolerance` future-dates the broadcast stamp, the same trick AMCL uses: consumers can
interpolate up to that far ahead without hitting an extrapolation error, which also bridges the
gap between LIO's ~10 Hz updates and this node's republishing.

Frame names are given the `<robot_id>/` prefix explicitly by the launch file because ROS
namespaces topics but not TF frame ids; `map` stays plain.

### Diagnosing it

```bash
ros2 topic hz /<robot_id>/odom
ros2 run tf2_ros tf2_echo map <robot_id>/odom          # zero-ish until relocalize
ros2 run tf2_ros tf2_echo <robot_id>/odom <robot_id>/base_link
ros2 topic echo /<robot_id>/pointlio/lio_odom --once   # is LIO producing at all?
```

The node's own log is the fastest diagnosis — each failure mode has a distinct throttled message:

| Log line | Missing |
|---|---|
| `waiting for pointlio/lio_odom (LIO initializing?)` | Point-LIO is not publishing |
| `waiting for <id>/base_link -> <id>/<lidar_frame>` | `bringup` / `robot_state_publisher` is not running, or its URDF has no such link: a G23 URDF that predates `lidar_top_imu` (SyncAI-Robot-Workspace before PR #44), or a model file naming a link of another robot's URDF |
| `no sample on imu_topic '…' yet` (WARN) | Nothing is published on `imu_topic`: the odom chain is still published, with the odom topic's `angular.z` at 0. The IMU's driver is down, or the model file names another robot's topic |
| `waiting for TF (relocalized yet?)` | `syncai_localizer` is not running, or has not heard Point-LIO yet: it broadcasts `map → <lio_odom frame>` from then on, with or without a map |

## Why Docker

ROS 2 has no official macOS support, and building ROS 2 + `rclrs` natively on macOS tends to get
stuck on dependencies. So the whole environment is packaged into a Linux container: **edit code on
the host, build and run inside the container.** The image carries ROS 2 Humble, Rust 1.85,
`colcon-cargo` / `colcon-ros-cargo`, and `rclrs` built from source into the underlay
`/opt/ros2_rust_underlay`, which is sourced automatically on entering the container.

## Quick start (VS Code Dev Container)

The only development environment is the Dev Container (`.devcontainer/`); there is no Makefile or
docker-compose. Once the package is in SyncAI-Robot-Workspace it is built with the Workspace's own
image, so this setup is only for developing this repo on its own.

1. Install the VS Code [Dev Containers](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers) extension
2. Open this repo in VS Code and run **Dev Containers: Reopen in Container**
3. The first run builds the image (slow — message packages are compiled from source); later runs
   open instantly. After creation, `postCreateCommand` runs `colcon build` once
4. Run the node from a VS Code terminal (the namespace comes from `robot_id` in
   `~/robot_ws/config/system.ini`, falling back to `default_robot`):

```bash
ros2 launch syncai_lio_bridge lio_bridge.launch.py
```

Without VS Code, use the [devcontainer CLI](https://github.com/devcontainers/cli):
`devcontainer up --workspace-folder .`, then `docker exec -it syncai-lio-bridge bash -l`.

The container is named `syncai-lio-bridge` and its volumes are prefixed the same way, so it runs
side by side with the SyncAI-Robot-State and SyncAI-Robot-Driver-Manager containers. All default
to `ROS_DOMAIN_ID=2` on the host network, so the nodes see each other's topics.

### Common commands (inside the container)

```bash
cd /workspace && colcon build --symlink-install --packages-select syncai_lio_bridge
cd /workspace/src/syncai_lio_bridge
cargo fmt                                                  # format (CI uses --check)
cargo clippy --target-dir /workspace/build/.clippy --all-targets
cargo test --target-dir /workspace/build/.clippy
```

`cargo` needs one `colcon build` first: `/workspace/.cargo/config.toml` is generated by
colcon-ros-cargo. Warnings from `/opt/ros2_rust_underlay/...` are rclrs's own; ignore them.

### CI

`.github/workflows/ci.yml` runs on every push to `main` / `dev` and on every pull request. One job
runs `cargo fmt --check` on the bare runner; the other builds this repo's Dev Container image with
buildx (layers cached between runs, so only the first run compiles rclrs from source), then runs
`.github/scripts/ci.sh` inside it: `colcon build`, `cargo clippy -- -D warnings` and `cargo test`.
The script can be run by hand inside the Dev Container to reproduce CI exactly.

### Running it without the robot

Use a separate `ROS_DOMAIN_ID` so the fakes can never reach a real robot (a G23 runs on domain 1,
an M20 on its vendor's domain 0):

```bash
export ROS_DOMAIN_ID=77
ros2 run syncai_lio_bridge lio_bridge_node --ros-args -r __ns:=/default_robot \
    -p base_frame:=default_robot/base_link -p odom_frame:=default_robot/odom \
    -p lidar_frame:=default_robot/lidar_top_imu
```

Expect `waiting for pointlio/lio_odom (LIO initializing?)` every 5 s. Then, in other shells (same
`ROS_DOMAIN_ID`):

```bash
# The lidar IMU's mount: 0.2 m ahead, 0.5 m up, pitched 0.25 rad (static, so transient-local;
# one link standing in for the URDF's base_link -> lidar_top -> lidar_top_imu)
ros2 run tf2_ros static_transform_publisher --x 0.2 --z 0.5 --pitch 0.25 \
    --frame-id default_robot/base_link --child-frame-id default_robot/lidar_top_imu

# LIO says the lidar is 1 m along pointlio_odom's x, moving at 0.5 m/s
ros2 topic pub -r 10 /default_robot/pointlio/lio_odom nav_msgs/msg/Odometry \
  "{header: {frame_id: default_robot/pointlio_odom}, child_frame_id: default_robot/pointlio_body, \
    pose: {pose: {position: {x: 1.0}, orientation: {w: 1.0}}}, twist: {twist: {linear: {x: 0.5}}}}"

ros2 run tf2_ros tf2_echo default_robot/odom default_robot/base_link   # stage 1: the odom chain
ros2 topic echo /default_robot/odom --once

# The localizer's correction: map -> pointlio_odom at (10, 20), a quarter turn
ros2 run tf2_ros static_transform_publisher --x 10 --y 20 --yaw 1.5707963 \
    --frame-id map --child-frame-id default_robot/pointlio_odom

ros2 run tf2_ros tf2_echo map default_robot/odom                       # stage 2: localized
```

The node logs `localization bridged: map -> default_robot/odom = (10.000, 20.000, yaw 1.571)`
once, and `tf2_echo map default_robot/base_link` reads (10.000, 20.930, yaw 1.571): 1 m along
`pointlio_odom`'s x minus the 0.07 m the pitched mount puts the base behind the lidar, swung onto
map's y by the quarter turn. `tf2_echo default_robot/odom default_robot/base_link` reads
(0.930, 0, 0) with all three RPY angles zero — the mount's 0.5 m of height and 0.25 rad of pitch
have been projected away.

## Project layout

```
.                           # = the ROS 2 package syncai_lio_bridge (build_type: ament_cargo)
├── package.xml
├── Cargo.toml / Cargo.lock
├── rustfmt.toml / clippy.toml / .editorconfig
├── launch/lio_bridge.launch.py     # reads robot_id and robot_model from system.ini
├── params/models/<robot_model>.yaml  # g23, m20: lidar_frame and imu_topic (bare /** key)
├── src/
│   ├── main.rs
│   └── lio_bridge_node/
│       ├── mod.rs          # wiring: parameters → publishers → one worker → subscriptions + timer
│       ├── parameters.rs   # the seven load-time parameters, Hz -> period, seconds -> tolerance
│       ├── state.rs        # the worker payload: logs and publishes what a tick decided
│       ├── subscribers.rs  # the four subscriptions and their QoS
│       ├── convert.rs      # the message boundary, both ways: geometry_msgs <-> geometry, stamps
│       ├── tick.rs         # the samples, the TF tree and what a tick publishes    (pure, unit-tested)
│       ├── geometry.rs     # Quaternion / Transform / Pose2D: the tf2 arithmetic  (pure, unit-tested)
│       ├── tf.rs           # the TF buffer and lookup that replace tf2_ros         (pure, unit-tested)
│       ├── bridge.rs       # odom->base and map->odom, the two formulas above      (pure, unit-tested)
│       └── test_util.rs    # what the unit tests share (cfg(test))
│
│   # Only for developing this repo on its own; SyncAI-Robot-Workspace does not use these
└── .devcontainer/          # Dockerfile + devcontainer.json
```

`geometry.rs`, `tf.rs`, `bridge.rs` and `tick.rs` are pure code over plain Rust types — the ROS
messages are converted in `convert.rs`, on the way in and on the way out — so their tests need
neither a ROS environment nor the robot. `state.rs` is what is left: an exhaustive `match` on the
tick's result that logs and publishes.

## Differences from the C++ version

* **TF is handled by this package, not by tf2 / tf2_ros.** rclrs has no binding for either, so:
  * The listener is an own subscription to `/tf` and `/tf_static` feeding the buffer in
    `src/lio_bridge_node/tf.rs`. It keeps only the newest transform per child frame, with no time
    history, no interpolation and no cache expiry. The C++ looks up at `tf2::TimePointZero`, which
    resolves to the newest sample anyway, so nothing is lost on the lookups this node performs.
    Consequence, shared with the C++ version: if the localizer dies after relocalizing, its last
    `map → pointlio_odom` keeps being bridged in both versions.
  * The broadcaster is an own publisher on `/tf` with `tf2_ros::TransformBroadcaster`'s QoS
    (reliable, depth 100), sending one `TransformStamped` per message exactly as the C++ does.
  * The transform arithmetic (`tf2::Transform`, `tf2::Quaternion`, `tf2::Matrix3x3`) is
    reimplemented in `src/lio_bridge_node/geometry.rs`. The yaw is `atan2(R[1][0], R[0][0])`,
    the same formula the C++ `project_2d()` reads off the matrix — not `tf2::getYaw`.
* **`odom_low_rate` is new.** The C++ version published `odom` only. The added topic is the same
  message, thinned to 20 Hz, for syncai_backend (as syncai_driver_manager's
  `motor_states_low_rate`); `odom` itself is unchanged.
* **A malformed `pointlio/lio_odom` pose is dropped, not cached.** A pose with a NaN or a non-unit
  quaternion keeps the previous pose and logs a throttled warning. The C++ would compose it and
  broadcast a NaN transform, which every tf2 consumer then rejects with a less useful message. The
  real Point-LIO never produces one; this guards against a third-party publisher on the topic.
* **Parameters are declared read-only**, so `ros2 param set` is rejected. The C++ reads each
  parameter once in its constructor and has no `add_on_set_parameters_callback`, so a set there
  appears to succeed and changes nothing. Same effective behaviour, made visible.
* **`publish_rate` and `transform_tolerance` are validated.** The C++ divides `1 / publish_rate`
  straight into a wall timer, so 0 or a negative rate is undefined there; here a non-positive or
  non-finite rate falls back to 1 Hz and the period is clamped to 1 ms..1 h. `rclcpp::Duration`
  accepts a negative `transform_tolerance` and back-dates the stamp; a Rust `Duration` cannot, so
  a negative, NaN or infinite tolerance is logged and treated as 0.
* **One worker instead of the default executor.** The four subscriptions and the timer run on a
  single rclrs `Worker`, whose callbacks never overlap — the same guarantee the C++ gets from its
  single-threaded executor, and the reason there is no mutex anywhere in this port.
* **There is no SIGINT handler.** rclrs does not handle signals, so Ctrl-C / `ros2 launch`
  shutdown terminates the process with the default action and `Drop` does not run. A process
  backgrounded with `&` from a non-interactive shell script ignores SIGINT; stop it with SIGTERM
  in scripts.
* **`lidar_frame` is `<robot_id>/lidar_top_imu`, not `<robot_id>/lidar_top`** (2026-10), in the
  launch file and the code default. The C++ version, and this port until then, mapped the
  Point-LIO body through `lidar_top` as if the body frame were the lidar; it is the lidar's
  built-in IMU, `t_il` (~5 cm on the MID360) away, which put `base_link` ~2.3 cm sideways in the
  plane. SyncAI-Robot-Workspace's URDF has carried both links since its PR #44 — `lidar_top`
  for the lidar, the frame its cloud is stamped with, and `lidar_top_imu` under it at `-t_il` —
  and this is the one place the launch file differs from the C++ one.
* **`lidar_frame` and the IMU topic are per robot model** (2026-11-25): `params/models/<robot_model>.yaml`,
  read by the launch (see "Parameters"). The C++ version has one robot's values in its launch and
  the IMU topic in its source; the `imu_topic` parameter, the launch's model lookup and the WARN
  while no IMU sample has arrived are this port's.
* **The LIO pose is carried from its stamp to `now` with the IMU** (2026-11-30,
  `max_extrapolation`). The C++ version republishes the newest LIO pose as it came, ~0.13 s old
  under a stamp of `now`; see "The pose is carried to now". `max_extrapolation: 0` is the C++
  behaviour. With it the launch's `publish_rate` went from the C++ 20 Hz to 50 Hz.
* **Log lines carry a `[LioBridge]` / `[Parameters]` prefix**, following the convention of the
  other Rust nodes. The message text after the prefix is the C++ text, so the diagnosis table
  above still greps.

## Gotchas (inherited from the C++ version)

- **`use_sim_time` defaults to `false`, and that default is load-bearing.** On the real robot
  there is no `/clock`; with `use_sim_time: true` `now()` returns zero and every TF stamp and odom
  header is garbage. The byobu session launches this node with no arguments, so do not flip the
  launch default without also editing `config/sessions/start_nav.yaml` in the Workspace.
- **`lidar_frame` must name a real frame.** On the G23 it comes from the URDF's `lidar_top_joint`
  and `lidar_top_imu_joint`, published by `bringup` — so this node needs a Workspace whose URDF has
  the `lidar_top_imu` link (PR #44 onwards); on the M20 it is `M20.urdf`'s `imu`. Without it the node publishes *nothing at all* — not even the odom chain — because
  the extrinsic lookup gates the whole timer body.
- **The odom pose is a planar projection**, so `position.z` is always 0 and the orientation only
  has a yaw component. Do not use this topic as a 3D pose source; `pointlio/lio_odom` is the full
  6-DOF estimate.
- **Odometry covariance is never populated** — the pose and twist covariance arrays stay all-zero.
- **The twist is copied from the LIO body frame into a message whose `child_frame_id` is
  `base_link`,** without rotating by the lidar mount extrinsic. With the 0.25 rad mount pitch this
  is roughly a 3% underestimate of forward speed — fine for the consumers listed above, but not
  exact.
- **LIO drift shows up as a moving `map → odom`.** That is the correction doing its job; a
  *jumping* correction instead points at the localizer, not at this node.

## rclrs notes

* **The executor comes before the node.** `Context::default_from_env()?.create_basic_executor()`,
  then `executor.create_node(..)`, then `executor.spin(..)`.
* **A Worker is rclrs's callback group.** `node.create_worker(payload)` gives callbacks of the
  shape `FnMut(&mut Payload, Msg)`; callbacks under one worker run one at a time.
* **Timers default to steady time**, which is the C++ `create_wall_timer`: the publish cadence
  does not follow `/clock` under `use_sim_time`, while the stamps written into the messages come
  from the node clock and do.
* **Message types come from `ros-env`** (`use ros_env::nav_msgs::msg::Odometry;`). Message packages
  go in `<depend>` in `package.xml`, **not** in `Cargo.toml`; without the `<depend>`, colcon does
  not put the package on `AMENT_PREFIX_PATH` and `ros_env::<pkg>` does not exist.
* **`ros-env` versions**: this package uses `ros-env` 0.2 while rclrs uses 0.3 internally, and their
  message types are incompatible. Do not use rclrs helpers that return message types (e.g.
  `Time::to_ros_msg`); the stamp is built by hand from `Time::nsec` in `convert.rs`.
* **`tf2_msgs` is the one message package not rebuilt by the underlay.** The official
  `ros-humble-tf2-msgs` deb already ships generated Rust bindings at `share/tf2_msgs/rust`, which
  is what this package links against. If a future base image stops shipping them, add geometry2's
  `tf2_msgs` to the underlay's `.repos`.
* **The underlay is built with `CARGO_RESOLVER_INCOMPATIBLE_RUST_VERSIONS=fallback`**, because the
  image pins Rust 1.85 (rclrs's own `rust-version`) while rclrs's unlocked dependencies drift past
  it. See the Dockerfile.

## References

* [ros2_rust](https://github.com/ros2-rust/ros2_rust)
* [rclrs examples](https://github.com/ros2-rust/examples/tree/main/rclrs)
* [rclrs on docs.rs](https://docs.rs/rclrs)

# syncai_lio_bridge (Rust)

The robot's only odometry source, a ROS 2 node written with
[`ros2_rust`](https://github.com/ros2-rust/ros2_rust) (`rclrs` 0.8). It is a port of the C++
`syncai_lio_bridge` SyncAI-Robot-Workspace carried before it and **keeps that node's external
interface**: node, executable and launch file names, parameters, topics, frames, message types and
QoS. The C++ source is only in the Workspace's git history; [Differences from the C++
version](#differences-from-the-c-version) lists every place the port knowingly deviates.

**This repo is a single colcon package** (`package.xml` / `Cargo.toml` at the root), pulled into
SyncAI-Robot-Workspace with vcstool as `src/syncai_lio_bridge`. Working on the code: `CLAUDE.md`.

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
broadcasts `odom → base_link` or `map → odom`. The diagram's names are the G23's; the IMU's topic
and link differ per robot model and lidar source (see "Parameters").

### Inputs

| Input | Kind | Source | Used for |
|---|---|---|---|
| `pointlio/lio_odom` | `nav_msgs/Odometry`, SensorData QoS | Point-LIO | Pose (`lio_odom → lio_body`) and body-frame linear velocity |
| `imu_topic` (G23 `livox/imu`, M20 `/IMU`) | `sensor_msgs/Imu`, SensorData QoS | The IMU Point-LIO's body frame is | Yaw rate, and the rotation that carries the pose to now |
| `base_frame → lidar_frame` | TF (static, via `/tf_static`) | `syncai_bringup`'s URDF; under it, for the M20's `seyond` source, the Seyond driver's launch | The mount extrinsic of that IMU |
| `map_frame → <lio_odom frame>` | TF (via `/tf`) | `syncai_localizer`, from its start (the identity until it has registered against a map) | The map correction |

Both sensor subscriptions use SensorData (best-effort) QoS, which is compatible with either a
reliable or a best-effort publisher. The TF subscriptions use tf2's own listener QoS (reliable,
depth 100, `/tf_static` transient-local).

The LIO odom frame is **not** a parameter: it is read from each message's `header.frame_id`, so a
renamed Point-LIO `world_frame` needs no change here.

### Outputs

| Output | Type | QoS |
|---|---|---|
| `<odom_frame> → <base_frame>` | TF broadcast on `/tf` | reliable, depth 100 |
| `<map_frame> → <odom_frame>` | TF broadcast on `/tf` | reliable, depth 100 |
| `odom` | `nav_msgs/Odometry` | reliable, depth 10 |
| `odom_low_rate` | `nav_msgs/Odometry`, the same messages thinned to 20 Hz | reliable, depth 10 |

`odom_low_rate` is for consumers that only show the pose (the backend's console, which deserialises
every message in Python). A tick goes out when it falls due on a 50 ms period: 40 / 60 ms apart at
the launch's 50 Hz, every tick at 20 Hz or below.

One timer at `publish_rate` produces all of them, independent of the ~10 Hz at which LIO updates.

### The math

**odom → base_link.** Point-LIO's "body" frame is physically an IMU (on the G23, the one
inside the lidar), so the static extrinsic to that IMU maps it back to the robot base:

```
odom→base  =  (lio_odom→lio_body) · (base_link→lidar_top_imu)⁻¹
```

then projected to 2D. The static extrinsic is looked up once and cached; until it resolves, the
node logs a throttled "waiting for base_link -> lidar_top_imu" and publishes nothing.
(`lidar_top_imu` is the G23's; the link is the `lidar_frame` parameter.)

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
  approach.

The terrain layer itself would not care: it transforms `pointlio/body_cloud` from
`<id>/pointlio_body` through the 3D `map → <id>/pointlio_odom → <id>/pointlio_body` branch, never
through `base_link`.

**Height does not come from this chain.** Every consumer that needs the ground under the robot
(the planner's start, both 3D controllers, the controller server's goal check, the task runner's
waypoint drop, the localizer's last pose, `syncai_robot_state`) reads `<id>/pointlio_body`'s z in
`map` minus `lidar_height` (the G23's 0.481 m, the M20's 0.60 m, 0.68 m with its `seyond` source;
kept equal across their params). That subtraction ignores pitch: the G23's lidar sits 0.195 m ahead of
`base_link`, so on a 30° stair its ground estimate is off by about 0.1 m — inside the stack's z
tolerances, but not zero.

### Angular velocity comes from the IMU

`odom.twist.twist.angular.z` is the gyro `z` of the IMU on `imu_topic`: the robot is treated as
planar, so gyro z is the yaw rate. Linear x/y come from LIO's own body-frame twist. Until a first
sample arrives the value is 0 and the node says so in a throttled WARN.

This is a deliberate choice, not a fallback: `pointlio_node` does fill `twist.angular` from its
EKF output-model state, but with `gyr_cov_output: 1000.0` that estimate tracks the raw measurement
almost instantly and was measured 5.9x noisier than the gyro at standstill (robot01, 2026-09-21).
The twist is what `odom`'s consumers use (`syncai_controller`, `syncai_task_runner`'s odom smoother
and `syncai_robot_state`); none of them reads its pose.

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

All parameters are **load-time only** and declared read-only, so `ros2 param set` is rejected
rather than silently ignored. The launch file passes inline what is the same on every robot, and
takes the two values that describe the IMU from params files:

| File | `lidar_frame` | `imu_topic` |
|---|---|---|
| `params/models/g23.yaml` | `lidar_top_imu` (the MID360's own IMU, under `lidar_top` in `G23.urdf`) | `livox/imu` (relative, the Livox driver's) |
| `params/models/m20.yaml` | `imu` (the body IMU in `M20.urdf`) | `/IMU` (absolute: the vendor stack's, published with no namespace) |
| `params/models/m20/seyond.yaml` | `seyond1_imu` (seyond1's IMU, published by seyond_lidar_driver's launch) | `iv_imu1` (relative, the Seyond driver's) |

- **Robot model**: `params/models/<robot_model>.yaml`, by the system INI's `[system] robot_model`
  (`g23` when the key is absent).
- **Lidar source**: `[sensor.lidar] source` lays `params/models/<robot_model>/<source>.yaml` over
  the model's file, key by key. `mid360`, `mid360s`, `robosense` and an empty value are the models'
  own lidars and add nothing.
- The launch **refuses to start** when a file is missing or either key ends up empty: the code
  defaults are the G23's, and another robot on them waits for its extrinsic for good.
- The files are keyed on a bare `/**`, since rclrs does not expand `/**/lio_bridge_node`. A new file
  needs a colcon build of this package before the launch finds it.

| Parameter | Default (node) | Launch value | Notes |
|---|---|---|---|
| `map_frame` | `map` | `map` | Never namespaced |
| `base_frame` | `base_link` | `<robot_id>/base_link` | |
| `odom_frame` | `odom` | `<robot_id>/odom` | |
| `lidar_frame` | `lidar_top_imu` | `<robot_id>/<the params files' lidar_frame>` | The link of the IMU Point-LIO's body frame is |
| `imu_topic` | `livox/imu` | the params files' | That IMU's `sensor_msgs/Imu`; a relative name resolves under `/<robot_id>` |
| `publish_rate` | `20.0` | `50.0` | Hz; a non-positive or non-finite value falls back to 1 Hz. Why 50: "The pose is carried to now" |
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
ros2 run tf2_ros tf2_echo map <robot_id>/odom          # zero-ish until localized
ros2 run tf2_ros tf2_echo <robot_id>/odom <robot_id>/base_link
ros2 topic echo /<robot_id>/pointlio/lio_odom --once   # is LIO producing at all?
```

The node's own log is the fastest diagnosis — each failure mode has a distinct throttled message:

| Log line | Missing |
|---|---|
| `waiting for pointlio/lio_odom (LIO initializing?)` | Point-LIO is not publishing |
| `waiting for <id>/base_link -> <id>/<lidar_frame>` | `bringup` / `robot_state_publisher` is not running, or TF has no such link: a params file naming another robot's link, or (`seyond`) the Seyond driver is not running |
| `no sample on imu_topic '…' yet` (WARN) | Nothing is published on `imu_topic`: the odom chain is still published, with the odom topic's `angular.z` at 0. The IMU's driver is down, or the params file names another robot's topic |
| `Ignoring a pointlio/lio_odom pose …` / `Ignoring TF '…' -> '…'` (WARN) | A publisher sends a NaN or a non-unit quaternion; the previous value is held |
| `waiting for TF (relocalized yet?)` | `syncai_localizer` is not running, or has not heard Point-LIO yet: it broadcasts `map → <lio_odom frame>` from then on, with or without a map |

## Development

ROS 2 and `rclrs` do not build on macOS, so edit on the host and build in the Dev Container
(`.devcontainer/`: Humble, Rust 1.85, `rclrs` from source in `/opt/ros2_rust_underlay`). It is only
for working on this repo on its own; SyncAI-Robot-Workspace builds the package with its own image.

1. In VS Code with the [Dev Containers](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers)
   extension: **Dev Containers: Reopen in Container**. Or `devcontainer up --workspace-folder .`,
   then `docker exec -it syncai-lio-bridge bash -l`. The first run compiles the message packages
   and is slow; `postCreateCommand` runs `colcon build` once.
2. `ros2 launch syncai_lio_bridge lio_bridge.launch.py` runs the node, in the namespace `robot_id`
   in `~/robot_ws/config/system.ini` names (`default_robot` without the file). **Read "Running it
   without the robot" first**: the container shares the host network and defaults to
   `ROS_DOMAIN_ID=2`, like the SyncAI-Robot-State and SyncAI-Robot-Driver-Manager ones.

Build, lint and test commands are in `CLAUDE.md`. CI (`.github/workflows/ci.yml`, pushes to `main` /
`dev` and every pull request) runs `cargo fmt --check` and `.github/scripts/ci.sh`; the script can be
run by hand in the container.

### Running it without the robot

Use a separate `ROS_DOMAIN_ID` so the fakes can never reach a real robot (a G23 runs on domain 1,
an M20 on its vendor's domain 0):

```bash
export ROS_DOMAIN_ID=77
ros2 run syncai_lio_bridge lio_bridge_node --ros-args -r __ns:=/default_robot \
    -p base_frame:=default_robot/base_link -p odom_frame:=default_robot/odom \
    -p lidar_frame:=default_robot/lidar_top_imu -p max_extrapolation:=0.0
```

`max_extrapolation:=0.0` because the fake odometry below has no stamp: the node would carry it the full
0.35 s ahead at 0.5 m/s, and every x below would read 0.175 m more.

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
├── package.xml, Cargo.toml, Cargo.lock
├── launch/lio_bridge.launch.py     # reads robot_id, robot_model and the lidar source from system.ini
├── params/models/                  # <robot_model>.yaml, <robot_model>/<source>.yaml
├── src/lio_bridge_node/            # one line per module in CLAUDE.md, "Architecture"
├── .github/                        # CI
└── .devcontainer/                  # only for developing this repo on its own
```

## Differences from the C++ version

* **TF is handled by this package**, since rclrs has no tf2 / tf2_ros binding:
  * The listener is an own subscription to `/tf` and `/tf_static` feeding the buffer in `tf.rs`. It
    keeps only the newest transform per child frame: no history, no interpolation, no expiry. The
    C++ looks up at `tf2::TimePointZero`, the newest sample anyway. In both versions, a localizer
    that dies leaves its last `map → pointlio_odom` being bridged.
  * The broadcaster is an own publisher on `/tf` with `tf2_ros::TransformBroadcaster`'s QoS, one
    `TransformStamped` per message as in the C++.
  * The arithmetic is reimplemented in `geometry.rs`. The yaw is `atan2(R[1][0], R[0][0])`, the
    formula of the C++ `project_2d()` — not `tf2::getYaw`.
* **The LIO pose is carried from its stamp to `now` with the IMU** (`max_extrapolation`). The C++
  republishes the newest pose as it came, ~0.13 s old under a stamp of `now`;
  `max_extrapolation: 0` does the same. The launch's `publish_rate` is 50 Hz, the C++'s 20.
* **`odom_low_rate` is new.** `odom` itself is unchanged.
* **`lidar_frame` is the lidar's IMU, not the lidar** (`lidar_top_imu`, the C++'s was `lidar_top`).
  Point-LIO's body frame is the IMU, ~5 cm away on the MID360, which had put `base_link` ~2.3 cm
  sideways in the plane.
* **`lidar_frame` and the IMU topic come from params files** per robot model and lidar source. The
  C++ has the G23's in its launch and source. The `imu_topic` parameter and the WARN while no IMU
  sample has arrived are this port's.
* **A malformed `pointlio/lio_odom` is dropped, not cached.** A NaN in the pose or velocity, or a
  non-unit quaternion, keeps the previous sample and logs a throttled warning; the C++ would
  broadcast a NaN transform.
* **Parameters are read-only**, so `ros2 param set` is rejected. In the C++ a set appears to succeed
  and changes nothing.
* **`publish_rate` and `transform_tolerance` are validated.** A non-positive or non-finite rate
  falls back to 1 Hz (undefined in the C++) and the period is clamped to 1 ms..1 h. A negative
  tolerance back-dates the stamp in the C++; here a negative, NaN or infinite one is logged and
  treated as 0.
* **One worker instead of the default executor**: callbacks never overlap, the guarantee the C++
  gets from its single-threaded executor.
* **There is no SIGINT handler.** Ctrl-C / `ros2 launch` shutdown ends the process without running
  `Drop`. A process backgrounded with `&` from a non-interactive script ignores SIGINT; use SIGTERM.
* **Log lines carry a `[LioBridge]` / `[Parameters]` prefix** before the C++ text.

## Gotchas

- **`use_sim_time` defaults to `false`, and that default is load-bearing.** On the real robot
  there is no `/clock`; with `use_sim_time: true` `now()` returns zero and every TF stamp and odom
  header is garbage. The byobu session launches this node with no arguments, so do not flip the
  launch default without also editing `config/sessions/start_nav.yaml` in the Workspace.
- **`lidar_frame` must name a frame that is in TF.** Without it the node publishes *nothing at all* —
  not even the odom chain — because every output is computed through that extrinsic.
- **The odom pose is a planar projection**, so `position.z` is always 0 and the orientation only
  has a yaw component. Do not use this topic as a 3D pose source; `pointlio/lio_odom` is the full
  6-DOF estimate.
- **Odometry covariance is never populated** — the pose and twist covariance arrays stay all-zero.
- **The linear twist is copied from the LIO body frame into a message whose `child_frame_id` is
  `base_link`,** without rotating by the mount extrinsic. On the G23, whose mount is pitched
  0.25 rad, that is roughly a 3% underestimate of forward speed. **With the M20's `seyond` source it
  is the wrong sign**: `seyond1_imu` faces backwards (yaw ≈ π on `base_link`), so driving forward
  reads as a negative `linear.x`, and `linear.y` is negated too. The pose and TF are right, and so
  is `angular.z`. Known defect, not fixed yet.
- **LIO drift shows up as a moving `map → odom`.** That is the correction doing its job; a
  *jumping* correction instead points at the localizer, not at this node.

## References

* [ros2_rust](https://github.com/ros2-rust/ros2_rust)
* [rclrs examples](https://github.com/ros2-rust/examples/tree/main/rclrs)
* [rclrs on docs.rs](https://docs.rs/rclrs)

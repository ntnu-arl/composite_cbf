# ANYmal D bring-up: remaining setup, testing and tuning

What still has to be done on the UniPilot hardware to run the composite CBF safety filter on ANYmal D.
The selector and the CBF run on the UniPilot in ROS 2. Their inputs come from ROS 1 (UniPilot drivers and estimator,
ANYmal's path follower, all on ANYmal's ROS 1 master) through `ros1_bridge`. ANYmal only receives the final velocity command.

```
ROS 1                                          ros1_bridge   ROS 2 (UniPilot)
/lidar_points (Hesai JT128, hesai_lidar) ---------->-------> cbf_pc_selector --> /cbf_pc_selector/output_pc --+
/msf_core/odometry_50hz (child_frame_id imu) ------>------------------------------------------------------------+--> composite_cbf
art_planner path follower (ANYmal)
    --> /path_planning_and_following/twist_ref ---->-------------------------------------------------------------+
/path_planning_and_following/twist <---------------<--------------------------------------------------------- composite_cbf
    --> /user_interaction_mode_relay (ANYmal mux, path following mode) --> /motion_reference/command_twist --> locomotion
```
All commands are `geometry_msgs/TwistStamped` in ANYmal's `base` (body frame: vx, vy, wz). The UniPilot is rotated 180°
about z w.r.t. ANYmal. That rotation is in the mount TF, so odometry and obstacles are transformed into `base` and the
commands never need flipping.

The code is written and tested offline: in the 2D sim, and in a ROS 2 Humble integration test with synthetic clouds and fake TF.
It has **not** run on real data yet. The gains below are untuned starting values.

**Status (2026-12-11): UniPilot mounted on ANYmal (lying down, not connected to ANYmal).**
- The UniPilot-side topics, frames, TF, bridge entries, Compose services and build are set up. They were checked end
  to end with synthetic data (section 2a), and on 2026-12-11 with the live UniPilot sensors (section 2b).
- The **mount transform** `base` → `unipilot_body` is an **estimate** (about ±3 cm): x = 0.1425, y = 0, z = 0.316 m,
  yaw 180°. See section 2b.

- **Command path wired (2026-12-11).**
  - art_planner's path follower publishes on `/path_planning_and_following/twist_ref` (changed on ANYmal).
  - The CBF subscribes there and publishes on `/path_planning_and_following/twist`, ANYmal's mux input for path following.
  - Tested on a local ROS 1 master with a fake art_planner; not yet on ANYmal.

Still open:
- sync ANYmal's clock with the UniPilot: measured 86,695 s (about 24 h) behind on 2026-12-11; the operator is fixing it;
- verify the mount once ANYmal is connected (section 2b);
- the **self-masking**: narrow selector height band `min_height` 0.20 / `max_height` 0.50 around the lidar, no `self_box`.
  Checked lying down; it still needs a check with ANYmal standing and walking (sections 3, 4);
- the art_planner command frame (must be `base`; the CBF warns once if a stamped command has another `frame_id`).

## 0. Branches and code

| Repo | Branch | Relevant files |
| --- | --- | --- |
| `ntnu-arl/composite_cbf` | `dev/anymal` | `config/anymal.yaml`, `launch/anymal.launch.py`, `README.md` ("Input modes"), `sim/` |
| `ntnu-arl/cbf_pc_selector` | `dev/anymal` | `config/anymal.yaml`, `launch/anymal.launch.py`, `README.md` ("Ground robots") |

- Do not push to `main` of either repo. Commit hardware changes (topic names, tuned values) on `dev/anymal`.
- The drone configs (`magpie*.yaml`, `sim.yaml`, ...) must keep working: the core is shared (`input_mode: acceleration` vs `velocity`).

## 1. Build on the UniPilot

- [x] Pull both repos on `dev/anymal` into the ROS 2 workspace and build:
      `colcon build --packages-select composite_cbf cbf_pc_selector --cmake-args -DCMAKE_BUILD_TYPE=Release`
  - In the unified autonomy stack: `workspaces/ws_cbf/src/{composite_cbf,cbf_pc_selector}`, built in the
    `unified_autonomy_anymal_test:ros2_cbf` image with `make build-cbf`. This also builds `robot_bringup`, which is mounted into
    the workspace.
  - Note: `make build-*` runs `up --remove-orphans` in the stack's Compose project. It removes the containers of
    `make launch-anymal` in that project. Build while the stack is down, or use
    `docker compose -f docker-compose.build.yml --profile build run --rm build_cbf`.
- [x] Dependencies: all present in the `ros2_cbf` image (Humble, Eigen 3.4.0). `cbf_pc_selector/package.xml` now also
      declares `tf2_sensor_msgs` and `eigen`, so `rosdep` sees them.
  - `composite_cbf`: `tf2_geometry_msgs`, `nav_msgs`, `mavros_msgs`. `mavros_msgs` is needed even though ANYmal does not use it.
  - `cbf_pc_selector`: `tf2_sensor_msgs`.
  - Both: Eigen3.
  - If anything is missing: `rosdep install --from-paths src --ignore-src -y`.
- [x] Both CMake files link `Eigen3::Eigen`, so Eigen 3.4 and Eigen 5 both work. The build is warning-free: Release,
      `-Wall -Wextra -Wpedantic`, no stderr output (2026-12-10).

## 2. Fill in the unknowns (config must match the real system)

Find each value on the running system (`ros2 topic list/info/hz`, `ros2 run tf2_tools view_frames`, `ros2 topic echo --once`).
"Set" means taken from the stack's configuration (2026-12-10). It still has to be confirmed on the running system.

| Item | Value / where it goes | Status | How to check |
| --- | --- | --- | --- |
| Hesai point cloud topic | `/lidar_points` (ROS 1 JT128 driver, `robot_bringup/config/ros1/jt128.yaml`), bridged to ROS 2. Selector `config/anymal.yaml` → `sensors.0.topic`. 230,400 points (6 MB) per scan. | **measured** 9.97 Hz ROS 1, 9.8–9.95 Hz ROS 2 | `ros2 topic hz /lidar_points` |
| Hesai TF frame | `hesai_lidar` (`jt128.yaml` `ros_frame_id`, same physical frame as MIMOSA's `mimosa_lidar`). Selector → `sensors.0.frame` | **measured** | `header.frame_id` of the cloud |
| ANYmal base frame name | `base` in selector `frame_body` and CBF `frame_body` + `output_frame_viz`. `cbf_anymal.launch.py` refuses to start if they differ. | assumed | ANYmal TF tree. **Both must be the same frame.** |
| TF base ↔ Hesai frame | `base` → `unipilot_body` (**estimated** mount, section 2b) → `hesai_lidar` (MIMOSA lidar extrinsic), published by `cbf_anymal.launch.py`. Result: Hesai at (0.209, 0.019, 0.350) m in `base`. Read **once** at selector startup. | **estimated**, verify | `ros2 run tf2_ros tf2_echo base hesai_lidar` |
| UniPilot odometry topic | `/msf_core/odometry_50hz` (MSF, `topic_tools drop` of the 200 Hz `/msf_core/odometry`, already bridged). Launch arg `odom_topic` | **measured** 50.0 Hz on ROS 2 | `nav_msgs/Odometry`, 50 Hz |
| Odometry `child_frame_id` | `imu` (hard-coded in ethzasl_msf). Body-frame twist with bias-corrected gyro. `unipilot_body` → `imu` = MSF `core/vn100_px4_tf` (t = 0, −0.019, −0.030, no rotation), published by `cbf_anymal.launch.py` | **measured** | CBF log: `odometry twist: transforming 'imu' -> 'base' (t = 0.142 0.019 0.286)` |
| Path follower output topic and type | `/path_planning_and_following/twist_ref`, `TwistStamped`: art_planner changed on ANYmal, bridged ROS 1 → 2. CBF launch arg `cmd_in_stamped_topic` (now its default). | **set** (art_planner side by operator) | `rostopic info /path_planning_and_following/twist_ref` on ANYmal's master |
| ANYmal command input topic and type | `/path_planning_and_following/twist`, `TwistStamped` (`frame_id: base`): input of ANYmal's mux `/user_interaction_mode_relay`, passed on in path following mode. Bridged ROS 2 → 1. CBF launch arg `cmd_out_stamped_topic`, set by the Compose service. | **set** | `rostopic info /path_planning_and_following/twist`: publishers `/ros_bridge` **and** ANYmal's stock `/path_planning_and_following` |
| Command frame of the path follower | must be `base`: body-frame vx, vy, wz. The CBF warns once (`stamped command is in '<frame>' ...`) if a stamped command has another `frame_id`. | **open** | Check the art_planner path follower / the CBF log. If it commands in another frame, it must be transformed first. |

Notes:
- **TF layout.** `unipilot_body` is the same physical frame as `mimosa_body` (the VN100 frame, MIMOSA `imu.T_B_S` = identity,
  MSF `p_ic`/`q_ic` = identity). It is a separate frame on purpose. `mimosa_body` already has a parent (`mimosa_world`) and
  ANYmal's `base` has its own (`odom`), so a direct `base` ↔ `mimosa_body` edge would give one frame two parents.
  ```
  base --(ESTIMATED mount)--> unipilot_body --(mimosa.yaml lidar.T_B_S)--> hesai_lidar
                                           \--(msf_mimosa.yaml core/vn100_px4_tf)--> imu
  ```
  The two extrinsics are read from the stack's config files at launch, so a recalibration there is picked up on restart.
  The mount comes from the launch args `mount_xyz:="x y z"` and `mount_quat_xyzw:="qx qy qz qw"` (position/orientation
  of `unipilot_body` in `base`). Their defaults (`ESTIMATED_MOUNT` in `robot_bringup/launch/ros2/cbf_anymal.launch.py`)
  are what the Compose services use, so change them there when the mount is measured.
  `unipilot_body` +x is the **camera** side (D455 calibration) and the Hesai dome looks along −x. With the dome facing
  ANYmal's front, as mounted, the mount yaw is 180° (quaternion `0 0 1 0`).
- **Frame name `imu`.** MSF names its odometry frame `imu`. The TF from `cbf_anymal.launch.py` also reaches ANYmal's ROS 1
  master through the bridge. ANYmal's own TF tree must have no frame called `imu`, `unipilot_body` or `hesai_lidar`,
  otherwise that frame gets two parents.
  Checked 2026-12-11 on ANYmal D032: 77 frames, includes `base`, IMU frame is `imu_link`, no clash.
- **ANYmal D032 command chain** (read-only query of the LPC master, 2026-12-11; all `geometry_msgs/TwistStamped`):
  ```
  /joy_manager/twist -> /collision_filter -> /collision_filter/twist --+
  /path_planning_and_following/twist (stock ANYbotics planner/follower) -+-> /user_interaction_mode_relay (mux)
        -> /motion_reference/command_twist -> /motion_control_manager (locomotion)
  ```
  - Hosts: `anymal-d032-lpc` 192.168.0.105 (ROS master `:11311`), `anymal-d032-npc` 192.168.0.106. The UniPilot is
    192.168.0.86 on `enP8p1s0`.
  - art_planner was **not** running during that query: no such node on the master.
  - **Decided:** the CBF output enters at the mux's path-following input, `/path_planning_and_following/twist`.
    art_planner's path follower was moved to `/path_planning_and_following/twist_ref`. ANYmal's `collision_filter`
    sits on the joystick branch only, so it is not in the autonomous loop.
  - The mux passes the path-following input only in ANYmal's path following / autonomous mode. Joystick mode is
    unaffected, so the CBF publishing all the time is not a conflict there. This is inferred from the topic graph;
    confirm it on the robot before the first closed-loop run.
  - ANYmal's stock `/path_planning_and_following` node is also registered as a publisher on
    `/path_planning_and_following/twist` (silent when checked). **Do not use ANYmal's own path following / go-to-goal
    while the CBF runs**: both would publish to the mux input.
- The UniPilot is rigidly mounted on ANYmal, so the TF from `base` to the UniPilot frames should be a **static** transform.
  - If it does not exist yet, measure it from the CAD or the mount and publish it as a static TF.
  - The selector caches the lidar transform once.
  - The CBF looks up the odometry `child_frame_id` → `base` transform once and caches it.
  - After changing the mount, restart **both** services: `ros2_launch_cbf_pc_select` (it publishes the TF) and
    `ros2_launch_composite_cbf`.
- The path follower must **not** publish to the ANYmal command topic itself. Remap its output to an intermediate topic that the CBF consumes. Otherwise both publish to ANYmal and the filter is bypassed.
- The CBF publishes at `ctrl_freq` (50 Hz) **all the time**. It publishes exactly zero (linear and yaw) when no
  command arrived within `cmd_to`, or none since startup. Another source on the same ANYmal topic will therefore fight
  with it. Here the mux separates it from the joystick (see above).
- If the command crosses a bridge (e.g. into ANYmal's own stack), its latency is part of the plant. Include it in the `tau` identification (step 5).
  Here the nominal and safe commands both cross `ros1_bridge`.

## 2a. Deployment in the unified autonomy stack (done, UniPilot side)

| What | Where |
| --- | --- |
| Launch (TF + selector + CBF, consistency checks) | `workspaces/robot_bringup/launch/ros2/cbf_anymal.launch.py` |
| Bridge entries | `workspaces/robot_bringup/config/ros1/bridge_params/bridge_robot.yaml`: `/lidar_points`, `/path_planning_and_following/twist_ref`, `/path_planning_and_following/twist`, `/cbf_pc_selector/output_pc`, `/composite_cbf/{input,output}_viz`, `/composite_cbf/debug` |
| Compose services (profile `launch`) | `docker-compose.robot.yml`: `ros2_launch_cbf_pc_select` (TF + selector), `ros2_launch_composite_cbf` (CBF). Both start with `make launch-anymal` (checked with `config --services`). `restart: "no"` like the whole stack: a crashed filter stays down and its output stops. |
| Build service | `docker-compose.build.yml`: `build_cbf` (`make build-cbf`) |
| Recording | `robot_bringup/launch/ros1/bag_rec.launch` also records `twist_ref` (nominal), `/path_planning_and_following/twist` (safe), `/motion_reference/command_twist` (what locomotion gets), the CBF viz topics, `/composite_cbf/debug`, the selector cloud, `/msf_core/odometry_50hz` and `/tf_static`. The raw Hesai data is recorded as `/lidar_packets`. |

**Filter internals: `/composite_cbf/debug`** (`sensor_msgs/JointState` used as a named float array, 50 Hz, bridged
and recorded; in PlotJuggler: `/composite_cbf/debug/<name>/position`). NaN = not computed in that cycle.

| Fields | Meaning |
| --- | --- |
| `status` | status bits of the cycle: 1 obstacle timeout, 2 command timeout, 4 NaN output, 8 odometry timeout, 16 obstacle stream lost |
| `branch` | 0 pass-through (no obstacles), 1 filtered, 2 stop: obstacle stream lost, 3 stop: odometry stale with obstacles |
| `cmd_fresh` | 1: nominal command younger than `cmd_to`; 0: output forced to zero |
| `age_cmd`, `age_odom`, `age_obs` | [s] since the last message of each input was received |
| `n_obs`, `d_min`, `clearance` | obstacle points, distance control point → nearest one, `d_min − epsilon` |
| `h`, `lf_h`, `lg_h_norm`, `eta` | composite barrier (< 0: inside the constraint), its Lie derivatives, QP multiplier (> 0: filter modifies the command) |
| `cmd_*`, `vel_*`, `out_*` | nominal command as received, measured velocity in `base` (odometry after TF), published command (vx, vy, wz) |
| `vel_cp_*`, `vel_des_cp_*`, `acc_nom_*`, `acc_safe_*`, `out_raw_*` | control point velocity / desired velocity, nominal / safe virtual acceleration, output before the low-pass |
| `tau`, `rho`, `epsilon`, `gain`, `alpha`, `max_vel_xy` | active parameters, so every bag shows which values ran |

Checked (2026-12-11, isolated ROS 1 master + domain, synthetic wall and odometry): 50.0 Hz on ROS 1, 38 fields;
`branch` 1 → 3 → 2 and `cmd_fresh` 1 → 0 as the inputs were stopped, output zero in all stops.

`cbf_anymal.launch.py` uses the packages' `config/anymal.yaml` (override with `selector_config:=` / `cbf_config:=`).
It refuses to start if the frame names disagree: selector `frame_body` vs CBF `frame_body` / `output_frame_viz`, or
selector `sensors.0.frame` vs the Hesai driver's `ros_frame_id`. It warns if `planar_center` ≠ `control_point`, if
`lidar_offset` ≠ 0, or while the mount is the default estimate.

The Compose service `ros2_launch_composite_cbf` **connects** the filter to ANYmal: it launches with
`cmd_out_stamped_topic:=/path_planning_and_following/twist`. For **shadow mode** (nothing reaches ANYmal; the safe command
is only visible on `/composite_cbf/output_viz`), start the stack with
`CBF_CMD_OUT=/composite_cbf/safe_cmd_twist_stamped make launch-anymal`. In shadow mode art_planner's commands reach
nobody, because it now publishes to `twist_ref`. ros1_bridge `parameter_bridge` bridges every entry in both directions;
`direction:` in the YAML is only a comment.

Start / stop / restart (from the stack root, after `source functions.sh && set_ros_master <anymal host>`):

```
make launch-anymal                                   # whole stack including both CBF services
docker compose --project-name unified_autonomy_stack_anymal_test -f docker-compose.robot.yml \
    --profile launch stop ros2_launch_cbf_pc_select     # e.g. selector fail-safe test (section 6)
docker compose --project-name unified_autonomy_stack_anymal_test -f docker-compose.robot.yml \
    --profile launch start ros2_launch_cbf_pc_select
docker compose --project-name unified_autonomy_stack_anymal_test -f docker-compose.robot.yml \
    --profile launch logs -f ros2_launch_composite_cbf
docker compose --project-name unified_autonomy_stack_anymal_test -f docker-compose.robot.yml \
    --profile launch down                               # stop everything (`make stop` uses docker-compose.yml)
```

Only ROS 2 services are listed here, so these commands need no master override. Restarting the selector re-reads the
mount TF. After a restart, check for duplicate publishers: `ros2 topic info -v /path_planning_and_following/twist`
should list one `composite_cbf` publisher, plus the bridge's own (bidirectional) endpoint.

**Checked (2026-12-10, synthetic data, isolated ROS 1 master and ROS 2 domain).** A fake ROS 1 robot published a Hesai
cloud in `hesai_lidar`, MSF-style odometry (`child_frame_id: imu`, vx = 0.5 m/s) and a path-follower Twist
(0.8, 0.3, 0.2). It went through the real `bridge_robot.yaml` / bridge image and `cbf_anymal.launch.py`:
- TF published on the ROS 2 side reached ROS 1: `base` → `hesai_lidar`, `unipilot_body`, `imu`.
- Selector: startup log as in section 4. Output in `base`, z = 0. Empty cloud (width 0) published in open space.
  A wall 1.0 m ahead gave 14 points at x = 1.0.
- CBF: `odometry twist: transforming 'imu' -> 'base' (t = 0.000 -0.019 -0.030)`.
  - Open space: safe = nominal (0.8, 0.3, 0.2).
  - Wall at 1.0 m: vx 0.8 → −0.1, vy 0.3 kept, wz kept.
  - Odometry lost with the wall in view: (0, 0, 0).
  - Path follower stopped: wz → 0, vx −0.1. This was the filtered zero command; since 2026-12-11 the output is exactly
    (0, 0, 0), see below.

**Checked (2026-12-11, live UniPilot sensors, ANYmal lying and off, local ROS 1 master, not ANYmal's).** A fake art_planner
published `/path_planning_and_following/twist_ref` (`base`, 0.4, 0.2, 0.3 at 20 Hz). Results:
- `/path_planning_and_following/twist` on ROS 1: 50 Hz, `frame_id: base`. The CBF received every command.
- Command active: wz 0.3 passed through. The linear part was pushed away from the floor and leg points inside `epsilon`
  (lying posture, section 2b): vx −0.60, vy +0.53.
- **Command stopped: first** vx −0.60, vy +0.60, wz 0. The filter turned the zero command into an escape motion,
  backward into the lidar's blind side. **Fixed** in `composite_cbf` (velocity mode only): with no fresh command
  (older than `cmd_to`, or none since startup) the node now publishes exactly (0, 0, 0). Re-tested: (0, 0, 0).
- Command stamped in `odom`: the CBF logged `stamped command is in 'odom' but is used as a 'base' (body frame) command`.
- Not checked: real sensor data, bridge load of the full JT128 cloud (measure CPU of `ros2_launch_ros1_bridge` and
  `ros2 topic hz /lidar_points` on the UniPilot), and anything on ANYmal.

## 2b. Live UniPilot checks on ANYmal (2026-12-11, ANYmal lying down, not connected)

UniPilot-only bring-up with a local roscore (no `set_ros_master`), sensors and estimator only. No recorder (`RECORD=true`
in `.env` would start writing bags), no GBPlanner, VLM or cameras:

```
docker compose -f docker-compose.robot.yml --profile launch up -d \
    ros1_launch_roscore ros1_launch_vectornav ros1_launch_hesailidar ros1_launch_bridge_params ros2_launch_ros1_bridge \
    ros1_launch_mimosa ros1_launch_ethzasl_msf ros2_launch_cbf_pc_select ros2_launch_composite_cbf
```

Measured:
- Rates:
  - Hesai `/lidar_points`: 9.97 Hz, `hesai_lidar`, 230,400 points / 6 MB per scan, about 58 MB/s through the bridge.
  - VN100: 200 Hz.
  - `/msf_core/odometry_50hz`: 50.0 Hz, `child_frame_id: imu`, about 0 m/s at rest.
  - Safe command: 50 Hz.
- **Selector QoS fix.** With best-effort QoS the selector received only 7.0 of 9.95 scans/s: lost fragments drop whole
  6 MB messages. A RELIABLE subscriber got all of them. There is a new per-sensor option `reliable: true`
  (`cbf_pc_selector`, default `false`, so the drone configs are unchanged), set in `config/anymal.yaml`.
  The selector now publishes at 9.97 Hz (max gap 0.11 s). `nb_pts` is set to the real 230,400.
- CPU on the 8-core Orin (load average 1.8):

  | Process | CPU (one core = 100%) |
  | --- | --- |
  | Hesai driver | 35% |
  | ros1_bridge | 27% |
  | MIMOSA | 24% |
  | selector | 18% |
  | CBF | 5% |
  | MSF | 5% |

  MSF holds a constant 1.78 GiB (not growing). GBPlanner and VLM were not running, so their load is not included.
- Startup: the selector and CBF wait a few seconds for the static TF (`waiting for transform` warnings), then lock on.

**Mount estimate** (`base` → `unipilot_body` = x 0.1425, y 0, z 0.316 m, quaternion `0 0 1 0`). No existing ANYmal ↔
UniPilot transform was found on the UniPilot or in the stack / robot_bringup repos.
- x, y: the UniPilot is straight above ANYmal's payload mount (four screws). In the ANYmal D description
  (`anymal_d_simple_description`) that is `inspection_payload_mount` at (0.14253, 0, 0.092) in `base`. The VN100 origin is
  assumed above the plate centre, so ±3 cm.
- yaw 180°: the dome faces ANYmal's front (confirmed by the operator).
- z: a lidar floor fit (164k inliers, 9 mm RMS) puts `unipilot_body` 0.428 m above the floor and level within 0.7°.
  ANYmal was lying on its belly, so `base` was 0.112 m above the floor (URDF trunk collision box bottom). That gives
  0.428 − 0.112 = 0.316 m.
- Cross-check with the lidar, robot front in `base`:
  - trunk top along the centre line at z = 0.144–0.157 (URDF `body_top` 0.144);
  - the front end reaches the floor at x = 0.45–0.50 (URDF collision box end 0.447, `face_front` 0.409).

Verify once ANYmal is connected, with ANYmal's TF available:
- [ ] Height: stand ANYmal. Get the base height above the floor from ANYmal's TF: `base` z minus the mean
      `*_FOOT` z, plus about 0.03 m foot radius. The lidar floor fit (or the selector in RViz: floor exactly at
      z = −base height in `base`) must agree within ~2 cm.
- [ ] Yaw and lever arm: walk forward. MSF vx in `base` (CBF `odometry twist` transform) must match ANYmal's own base
      velocity and sign. Then turn in place: the base linear velocity computed from MSF must stay ≈ 0. A residual
      v ≈ ω × Δr means an x/y offset error Δr.
- [ ] If CAD of the UniPilot adapter is available, compare the VN100 position above the payload plate (z = 0.092 + plate
      + adapter + VN100 height ≈ 0.316?).

**Self-masking by a narrow height band (2026-12-11).** With the first band [−0.35, 0.60] and `self_box`, the selector
output while lying was a ring of floor and folded-leg points 0.37–0.58 m from the control point. With an active command
the CBF pushed the robot away from them (vx −0.60, vy +0.53 for a 0.4/0.2 command, section 2a). The band is now
[0.20, 0.50] in `base`, around the lidar at z 0.35, and `self_box` is removed:
- Lying down, every robot and floor point in 10 scans was at z ≤ 0.15 in `base` (trunk top: URDF 0.144, measured 0.157).
  Nothing of the robot or the UniPilot was between z 0.15 and the ceiling (2.8 m).
- The selector output then had no robot points: nearest point x 0.67 m ahead, laterally |y| ≥ 1.2 m. The remaining
  points (x 0.7–0.9 m, y −0.9…+1.2 m) are a continuous edge, consistent with something standing in front of the robot.
  9.97 Hz.
- The trunk is fixed in `base`, so pitching does not move it into the band. Legs stay below the trunk in normal
  walking; check high steps and standing up (section 4).
- Ground: pitched ground only enters the band ~0.75 m above the feet (needs > 10° pitch within `max_range` 4 m, vs.
  ~3° for the old band).
- **Blind spot:** obstacles entirely below `base` + 0.20 (≈ 0.75 m above ground when standing at ≈ 0.55 m) or entirely
  above `base` + 0.50 are not seen: low boxes, curbs, chair seats, low tables. Only obstacles crossing the band count.

Repulsion by points inside `epsilon` with an active command is still by design. **Do not send path following commands
while ANYmal lies down or stands up**; the filter only gives a zero output when the command stops.

## 3. Cross-check that both configs agree

- [x] `frame_body`: identical in both configs (`base`). `cbf_anymal.launch.py` now refuses to start otherwise.
- [x] `planar_center` (selector) == `control_point_x/y` (CBF), currently `[0.23, 0.0]`. The selector keeps the nearest point per sector **as seen from the control point**. Launch warns on a mismatch.
- [x] `lidar_offset_x/y/z: 0.0` in the CBF. The selector already outputs points in `base`, so a non-zero offset would apply the mount twice. The CBF warns once if the cloud frame is not `frame_body` while the offset is non-zero.
- [x] Geometry of the safety circle vs. the real mount (2026-12-11). Control point (0.23, 0) and `epsilon` 0.45 cover
      the front half: 0.23 m ahead of the trunk front, 0.10 m beyond the front footprint corners (0.465, ±0.265 incl.
      legs), 0.19 m beside the legs. The Hesai is 0.02 m from the control point, so the selector's view matches the
      circle's centre. Not covered: beside the rear half (x < 0.2, outside the lidar's view) and backwards.
- [x] Selector `min_range` 0.1 (was 0.3). Within 0.3 m of the sensor only the trunk top (below the band) and the
      driver's no-return points at the sensor origin (~12k per scan, need `min_range` > 0) were found. With 0.3, an
      obstacle 0.15 m inside `epsilon` would have vanished from the cloud.
- [x] Cloud latency: `/lidar_points` is 119 ms old on arrival in ROS 2 (median, p95 136, max 150 ms; Hesai
      `use_timestamp_type: 1`, receive time). The selector re-stamps its output with `now()`, so the CBF does not see
      this age, and obstacles are not motion-compensated: at 1 m/s they are ~0.12–0.15 m closer than the filter thinks.
- [x] Sim (`sim/sim_config.yaml`) set to the real mount (0.209, 0.019), 189° FoV, 0.2° resolution, 50 Hz odometry,
      150 ms latency and the selector's `percentile` 5 / `min_per_bin` 3 / `min_range` 0.1. `sim/bench.py --seeds 3`:
  - `gain: 3.0`: nominal model all pass. Pessimistic model (`robot.dead_time=0.15 tau_vx=0.45 tau_vy=0.5
    track_err_std=0.08`) + 150 ms latency: all pass, but `thin_pole_offset` cleared the footprint by only 7 mm.
  - **`gain: 2.0` (now set):** pessimistic + 150 ms: all pass, min clearance ≥ 0.18 m. Nominal: walls stop
    ~0.64 m before the footprint (gain 3: 0.43 m), 1.2 m door passes, 0.8 m door blocks.
  - With the old 1° sim resolution, `min_per_bin` 3 hid the thin pole (1–3 rays per bin). The JT128 gives ~20 points on
    a 6 cm pole at 3 m in the band, so this was a sim artifact. Check thin poles on the robot (section 4).
- [ ] `tau` 0.3, `rho` 0.5 and the sim's robot model are still guesses: identify them (section 5) before raising `gain`.
- [ ] `max_vel_xy` clamps each axis separately: diagonal commands can reach 1.41 × `max_vel_xy`.
- [ ] Selector `max_range` (4.0 m) is larger than the distance at which the CBF starts acting at `max_vel_xy`.
  - With `epsilon` 0.45 at 1 m/s this is about 1.5-2 m. Check in the sim with `--set` values.
  - Points beyond 4 m add nothing but cost.
- [x] CBF `obs_to` (1.0 s) is several lidar periods (JT128 ~10 Hz). Ideally `obs_stream_stop: true` stays on: the selector publishes every scan, also when empty (checked).
- [ ] CBF `cmd_to` (0.5 s) is longer than the path follower's publish period.
- [x] CBF `odom_to` (0.2 s) is several odometry periods (10 at 50 Hz). Confirm with `ros2 topic hz /msf_core/odometry_50hz` across the bridge.
- [ ] CBF `max_vel_xy` (1.0 m/s) ≤ what ANYmal accepts / the planner commands.
- [x] No `self_box`: the height band does the self-masking (section 2b). Obstacles right in front of the trunk
      (x 0.45–0.6 m, hidden by the old box) are visible again.
  - Geometry (ANYmal D description + estimated mount): the Hesai sits at x 0.21, z 0.35 in `base` and sees only the
    half-space ahead of it (x ≳ 0.2). Trunk collision box: x ±0.447, |y| ≤ 0.17, top z 0.144. Front hips (HAA) at
    (0.304, ±0.109, 0).
- [ ] Selector height band `min_height: 0.20`, `max_height: 0.50` (relative to `base`): checked lying down. Standing
      and walking, confirm no leg/foot points (also on steps and while standing up) and no ground points on slopes.
      Decide whether the blind spot below `base` + 0.20 is acceptable for the test area (section 2b).

## 4. Selector bring-up (robot standing, then walking, no CBF in the loop)

Launch: Compose service `ros2_launch_cbf_pc_select` (section 2a). It starts the static TF and the selector, i.e.
`ros2 launch robot_bringup cbf_anymal.launch.py run_cbf:=false [mount_xyz:=... mount_quat_xyzw:=...]`.
The package launch `ros2 launch cbf_pc_selector anymal.launch.py` does not publish the TF.

ROS 1 RViz (`make viz`): `/lidar_points` and `/cbf_pc_selector/output_pc` are both available on ROS 1, and so is the
`base` → `hesai_lidar` TF.

- [ ] Startup log shows `planar, 36 azimuth bins around (0.23, 0.00) in base, height band [...]`, `got sensor-body transform`, `callback registered`.
- [ ] `ros2 topic hz /cbf_pc_selector/output_pc` ≈ lidar rate. It publishes also in open space, with width 0.
- [ ] RViz, fixed frame `base`, with the raw Hesai cloud and `output_pc` side by side:
  - [ ] all output points have z = 0;
  - [ ] **no points from the ground**, standing and walking (including pitching during trot and on gentle slopes);
  - [ ] **no points from ANYmal's own legs/feet**, while standing, walking and turning in place;
  - [ ] walls, poles, people, boxes ≥ ~0.2 m high show up at the right position;
  - [ ] thin obstacles (a pole of a few cm) still produce a point at 2-3 m. If not, lower `min_per_bin` or `percentile`;
  - [ ] no spurious points from dust/rain/noise in open space. If there are, raise `min_per_bin` or `percentile`.
- [ ] Record a rosbag (raw Hesai cloud, odometry, TF, path follower cmd) of a walk past walls/poles/doors. It serves for offline checks and `tau` identification.

## 5. Identify the velocity tracking (`tau`) over the full chain

`tau` models ANYmal's velocity tracking (`v̇ = (u − v)/τ`). It is the most important model parameter.

No planner is needed. Tools in `tools/` (tested on a synthetic bag with known dynamics, 2026-12-11: dead time
0.10 s and lags 0.28 / 0.36 / 0.20 s recovered as 0.09–0.10 s and 0.29 / 0.37 / 0.21 s):
- `tools/step_cmd.py` (ROS 1): repeatable velocity steps per axis on `/path_planning_and_following/twist`, the input
  the CBF output uses. Sequences start from standstill, reverse, brake from 0.5 m/s, step down while walking, and
  return close to the start (x: excursion ≈ ±1.3 m with the default 2.5 s per level; it prints the space needed).
  Zero on exit and on Ctrl-C.
- `tools/identify_tau.py`: fits dead time + first-order lag (+ acceleration limit) per axis from a bag. The input is
  `/motion_reference/command_twist` (after ANYmal's mux, so joystick data works as well). The output is the MSF
  odometry transformed to `base` exactly like the CBF does. It uses bag receive times, so the estimator and
  transport delays the CBF sees are included. It prints `tau` for the CBF, a `rho` estimate and `sim_config.yaml`
  values.

Procedure (robot standing in open space, ≥ 2 m free around it, operator stop ready; nothing filters these commands):

- [ ] Stack up on ANYmal's master in **shadow mode**, recorder on (`RECORD=true`, bags in `data/`):
      `CBF_CMD_OUT=/composite_cbf/safe_cmd_twist_stamped make launch-anymal`. No art_planner, no ANYmal path following.
- [ ] Switch ANYmal to path following mode and run each axis (from the stack root, after `source functions.sh` and
      `set_ros_master <anymal master>`):
      ```
      docker run --rm -it --network host -e ROS_MASTER_URI -e ROS_IP -e HOME=/tmp -u 1000:1000 \
        -v $PWD/workspaces/ws_cbf/src/composite_cbf/tools:/tools:ro unified_autonomy_anymal_test:ros1_base \
        bash -c 'source /opt/ros/noetic/setup.bash && python3 /tools/step_cmd.py --axis x'   # then y, yaw
      ```
      If the master's hostname is not in `/etc/hosts`, add `--add-host <name>:<ip>` (Compose does this via
      `extra_hosts`). Check that `ROS_IP` is the UniPilot's address on the ANYmal network (192.168.0.86).
      Repeat x and y 2–3 times. Alternatively drive steps with the joystick (quick flicks, hold ≥ 2 s): the fit uses
      what reaches locomotion either way, but joystick commands may be smoothed and give less sharp steps.
- [ ] Fit (all split bag files of the run; `--start/--end` [s] cut out other parts):
      ```
      docker run --rm -u 1000:1000 -v $PWD/data:/data -v $PWD/workspaces/ws_cbf/src/composite_cbf/tools:/tools:ro \
        unified_autonomy_anymal_test:ros1_base bash -c 'source /opt/ros/noetic/setup.bash && \
        python3 /tools/identify_tau.py /data/<run>_*.bag --save /data/tau_signals.npz'
      python3 workspaces/ws_cbf/src/composite_cbf/tools/identify_tau.py data/tau_signals.npz --plot data/tau_fit.png
      ```
      Check the plot: the model must follow the odometry at the steps. Signs: +x forward, +y left, in `base`.
- [ ] Set `tau` in `config/anymal.yaml` to the printed value: dead time + lag of the slower of vx/vy. The CBF model has
      no dead time, so the pure first-order fit (also printed) underestimates the delay at a step. If braking is
      clearly slower than accelerating (printed separately; these sub-fits are noisier), use the braking value.
  - `rho` covers the remaining mismatch: the script prints |measured − model acceleration| (median / p90 / p95).
    Keep `rho` 0.5 if it is near the p90; the step peaks come from the dead time.
- [ ] Put the identified values into `sim/sim_config.yaml` (`robot.dead_time`, `tau_vx`, `tau_vy`, `max_acc`, `track_err_std`) and re-run the sim benchmark:
  `python sim/bench.py --seeds 5`. See `sim/README.md` for the conda env.
  - All scenarios except `backward_into_wall` must pass. That one is a known blind spot.
  - With a pessimistic model (`--sim robot.dead_time=0.15 --sim robot.tau_vx=0.45 --sim robot.tau_vy=0.5 --sim robot.track_err_std=0.08`), `gain: 3.0` failed `thin_pole_offset` (front corner contact) and `gain: 2.0` passed. With the real mount (section 3), 3.0 passed with 7 mm clearance; 2.0 is set. Re-check with the identified model and raise `gain` only if the margins allow.

## 6. CBF in shadow mode (filter computes, ANYmal not driven by it)

Start the stack with the safe command moved off ANYmal's mux input:

```
CBF_CMD_OUT=/composite_cbf/safe_cmd_twist_stamped make launch-anymal
# i.e. ros2 launch robot_bringup cbf_anymal.launch.py run_tf:=false run_selector:=false \
#        cmd_out_stamped_topic:=/composite_cbf/safe_cmd_twist_stamped
```

art_planner publishes to `/path_planning_and_following/twist_ref`, which only the CBF reads. In shadow mode nothing
then drives ANYmal from the planner; drive it with the joystick, and run art_planner (or a test publisher on
`twist_ref`) to feed the CBF. The safe command is on `/composite_cbf/output_viz` (bridged) for comparison with
`input_viz`. The CBF service needs the `imu` TF from `ros2_launch_cbf_pc_select`, so start that service as well.

- [ ] Startup log shows `velocity mode: tau=..., rho=..., epsilon=...`, with no TF warnings (`waiting for transform ...`).
- [ ] Open space: safe cmd == nominal cmd (pass-through, up to the low-pass filters and `max_vel_xy` clamp). Compare `/composite_cbf/input_viz` and `output_viz` in PlotJuggler.
- [ ] Walk the robot (teleop or path follower driving directly) toward a wall:
  - the safe command decreases smoothly as the wall gets closer, and reaches ~0 at the expected distance (control point to wall ≈ `epsilon`);
  - it only cuts the component toward the wall: lateral motion along the wall is kept.
- [ ] Odometry sign check: drive forward and confirm the CBF sees +vx in `base`. A wrong odometry TF is the most likely silent failure.
  - Symptom: the filter brakes when moving away from obstacles, or does nothing when approaching.
- [ ] Fail-safes (expect zero linear **and** yaw command, with an error in the log):
  - [ ] kill the selector → `no obstacle message within obs_to` (requires `obs_stream_stop: true`);
  - [ ] kill / remap away the odometry with obstacles in view → `odometry timeout with obstacles present`;
  - [ ] stop the path follower → `input cmd timeout`, exactly (0, 0, 0) within `cmd_to` (checked locally
        2026-12-11, section 2a).

## 7. Closed loop on hardware (CBF drives ANYmal)

Safety: e-stop in hand, start slow, soft obstacles (foam, cardboard boxes, a person holding a board) before hard ones.

- [ ] Set `max_vel_xy: 0.3` for the first runs, then increase.
- [ ] Start without `CBF_CMD_OUT`, so the safe command goes to `/path_planning_and_following/twist` (ANYmal mux
      input). Check `rostopic info /path_planning_and_following/twist` on ANYmal's master: `/ros_bridge` publishes, and
      ANYmal's stock path following is not in use (it shares this topic). art_planner publishes only to `twist_ref`.
- [ ] Before switching ANYmal to path following mode: with art_planner idle, `/motion_reference/command_twist` reads
      zero; and the joystick / ANYmal operator stop still takes over.
- [ ] Test cases, in this order. Repeat each at increasing speed (0.3 → 0.6 → 1.0 m/s):
  - [ ] head-on toward a wall: stops before contact, no oscillation;
  - [ ] oblique approach / graze along a wall: slides along, no stop-and-go;
  - [ ] thin pole straight ahead and slightly offset (front corner!);
  - [ ] turn in place next to a wall (yaw is not filtered; the ω×c term protects the front);
  - [ ] turning into an obstacle while walking forward;
  - [ ] doorway ~1.2 m: must pass. Doorway ~0.8 m: must stop;
  - [ ] person stepping in front of the robot (dynamic);
  - [ ] full autonomy: art_planner + path follower through a cluttered area. The filter should rarely intervene.
- [ ] Record bags of every run (`RECORD=true`: cmd in, safe cmd out, `/composite_cbf/debug`, odometry, selector cloud).
- Tuning loop: edit `config/anymal.yaml` (symlinked into the install, no rebuild), then
  `docker restart unified_autonomy_stack_anymal_test-ros2_launch_composite_cbf-1` (~3 s; the robot gets zero
  meanwhile, so do it standing still). The new values appear in `/composite_cbf/debug` (`tau`, `rho`, ...).
- What to look at per run: `clearance` (minimum distance kept), `eta` > 0 (when the filter acted), `out_*` vs.
  `cmd_*` (how much it changed the command), `vel_*` vs. `out_*` (tracking, i.e. `tau`), `age_*` (input dropouts).

## 8. Tuning guide (current values in `config/anymal.yaml`)

| Symptom | Likely fix |
| --- | --- |
| Stops too far from obstacles / too conservative | lower `epsilon`, raise `gain` or `alpha`, lower `rho` |
| Gets too close / touches front corners | raise `epsilon`, lower `gain`, raise `rho`, check `tau` (too small = model too optimistic) |
| Oscillation / stop-and-go near obstacles | raise `tau` toward the identified value, lower `alpha`, lower `lp_gain_out` (more smoothing), raise selector `percentile` / `min_per_bin` (noisy points) |
| Command chatter in clutter | selector: fewer, cleaner points (`bins_w`, `percentile`, `min_per_bin`). The log-sum-exp is biased by point count, so never feed the raw scan. |
| Sluggish response to the planner in open space | raise `lp_gain_in` / `lp_gain_out` toward 1 (1 = no filtering) |
| Brakes when turning near obstacles | check `control_point_x` and the odometry `wz`; reduce `control_point_x` if the circle reaches too far forward |

- Current values: epsilon 0.45, gain 2.0, power 0.75, sigma 0.1, kappa 100, gamma 40, alpha 4.0, rho 0.5, tau 0.3, lp_gain_in/out 0.5, max_acc_xy 2.0, max_vel_xy 1.0.
- Change one parameter at a time. Check each change in the sim (`python sim/bench.py --set key=value --seeds 5`) before the robot.

## 9. Known limitations (by design, not bugs)

- **Backward / blind side:** the dome lidar faces forward, so there are no points behind the robot and backward motion is not protected. The sim `backward_into_wall` collides on purpose. Restrict the planner/follower to forward + lateral motion, or add a rear sensor as a second selector sensor.
- **Yaw rate is not filtered.** It is passed through, apart from the stop fail-safes. The ω×c term accounts for the front control point moving when turning.
- **Slope transitions:** the selector's height band is fixed to the body. When pitching at the start of a slope, rising ground ahead can pass the band and appear as a wall. Mitigate with `min_height` / `max_range`. A gravity-aligned frame would be the proper fix if needed.
- **Static TFs:** the selector reads the lidar → base transform once at startup.
- **Lag model:** the filter assumes first-order velocity tracking. Gait ripple, slip and dead time are covered only by `rho` and conservative `tau`.

## 10. Done when

- [ ] All checks of sections 3, 4, 6 and 7 are ticked.
- [ ] Final `config/anymal.yaml` of both repos (real topics/frames, tuned values) are committed on `dev/anymal`, with a short note of what was changed and why.
- [ ] Bags of the acceptance runs are stored, and the identified `tau` / dead time is written into `sim/sim_config.yaml`.

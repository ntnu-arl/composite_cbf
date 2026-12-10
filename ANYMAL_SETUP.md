# ANYmal D bring-up: remaining setup, testing and tuning

What still has to be done on the UniPilot hardware to run the composite CBF safety filter on ANYmal D.
Everything below runs on the UniPilot in ROS 2. ANYmal only receives the final velocity command.

```
Hesai dome lidar --> cbf_pc_selector --> /cbf_pc_selector/output_pc --+
UniPilot odometry ----------------------------------------------------+--> composite_cbf --> ANYmal velocity command
art_planner --> path_follower_forward --> nominal Twist --------------+
```

The code is written and tested offline: in the 2D sim, and in a ROS 2 Humble integration test with synthetic clouds and fake TF.
It has **not** run on real data yet. All topic names, frame names and gains below are placeholders or untuned starting values.

## 0. Branches and code

| Repo | Branch | Relevant files |
| --- | --- | --- |
| `ntnu-arl/composite_cbf` | `dev/anymal` | `config/anymal.yaml`, `launch/anymal.launch.py`, `README.md` ("Input modes"), `sim/` |
| `ntnu-arl/cbf_pc_selector` | `dev/anymal` | `config/anymal.yaml`, `launch/anymal.launch.py`, `README.md` ("Ground robots") |

- Do not push to `main` of either repo. Commit hardware changes (topic names, tuned values) on `dev/anymal`.
- The drone configs (`magpie*.yaml`, `sim.yaml`, ...) must keep working: the core is shared (`input_mode: acceleration` vs `velocity`).

## 1. Build on the UniPilot

- [ ] Pull both repos on `dev/anymal` into the ROS 2 workspace and build:
      `colcon build --packages-select composite_cbf cbf_pc_selector --cmake-args -DCMAKE_BUILD_TYPE=Release`
- [ ] Dependencies:
  - `composite_cbf`: `tf2_geometry_msgs`, `nav_msgs`, `mavros_msgs`. `mavros_msgs` is needed even though ANYmal does not use it.
  - `cbf_pc_selector`: `tf2_sensor_msgs`.
  - Both: Eigen3.
  - If anything is missing: `rosdep install --from-paths src --ignore-src -y`.
- [ ] Both CMake files link `Eigen3::Eigen`, so Eigen 3.4 and Eigen 5 both work. Check that the build is warning-free.

## 2. Fill in the unknowns (config must match the real system)

Find each value on the running system (`ros2 topic list/info/hz`, `ros2 run tf2_tools view_frames`, `ros2 topic echo --once`).

| Item | Where it goes | How to check |
| --- | --- | --- |
| Hesai point cloud topic | selector `config/anymal.yaml` → `sensors.0.topic` (TODO) | `ros2 topic hz`, ~10-20 Hz |
| Hesai TF frame | selector → `sensors.0.frame` (TODO) | `header.frame_id` of the cloud |
| ANYmal base frame name | selector `frame_body` and CBF `frame_body` + `output_frame_viz` (both `base` now) | TF tree. **Both must be the same frame.** |
| TF base ↔ Hesai frame | must exist **before** the selector starts. It is read **once** at startup. | `ros2 run tf2_ros tf2_echo base <hesai_frame>` |
| UniPilot odometry topic | CBF launch arg `odom_topic` | `nav_msgs/Odometry`, ≥ 50 Hz recommended |
| Odometry `child_frame_id` | must be in the TF tree connected to `base` | The CBF transforms the twist from `child_frame_id` into `base` via TF. A wrong or missing TF means wrong velocities. |
| Path follower output topic and type | CBF launch arg `cmd_in_topic` (Twist) or `cmd_in_stamped_topic` (TwistStamped) | `ros2 topic info` |
| ANYmal command input topic and type | CBF launch arg `cmd_out_topic` / `cmd_out_stamped_topic` | What ANYmal's locomotion controller listens to (and through which bridge) |
| Command frame of the path follower | must be `base`: body-frame vx, vy, wz | Check `path_follower_forward`. If it commands in another frame, it must be transformed first. |

Notes:
- The UniPilot is rigidly mounted on ANYmal, so the TF from `base` to the UniPilot frames should be a **static** transform.
  - If it does not exist yet, measure it from the CAD or the mount and publish it as a static TF.
  - The selector caches the lidar transform once.
  - The CBF re-looks-up the odometry `child_frame_id` → `base` transform, but it also assumes it is static.
- The path follower must **not** publish to the ANYmal command topic itself. Remap its output to an intermediate topic that the CBF consumes. Otherwise both publish to ANYmal and the filter is bypassed.
- The CBF publishes at `ctrl_freq` (50 Hz) **all the time**, and publishes zero when no command arrives within `cmd_to`. Another source on the same ANYmal topic (joystick, other teleop) will therefore fight with it. Use ANYmal's command mux/priority, or only connect `cmd_out_topic` while the autonomy stack is driving.
- If the command crosses a bridge (e.g. into ANYmal's own stack), its latency is part of the plant. Include it in the `tau` identification (step 5).

## 3. Cross-check that both configs agree

- [ ] `frame_body`: identical in both configs.
- [ ] `planar_center` (selector) == `control_point_x/y` (CBF), currently `[0.23, 0.0]`. The selector keeps the nearest point per sector **as seen from the control point**.
- [ ] `lidar_offset_x/y/z: 0.0` in the CBF. The selector already outputs points in `base`, so a non-zero offset would apply the mount twice. The CBF warns once if the cloud frame is not `frame_body` while the offset is non-zero.
- [ ] Selector `max_range` (4.0 m) is larger than the distance at which the CBF starts acting at `max_vel_xy`.
  - With `epsilon` 0.45 at 1 m/s this is about 1.5-2 m. Check in the sim with `--set` values.
  - Points beyond 4 m add nothing but cost.
- [ ] CBF `obs_to` (1.0 s) is several lidar periods. Ideally `obs_stream_stop: true` stays on: the selector publishes every scan, also when empty.
- [ ] CBF `cmd_to` (0.5 s) is longer than the path follower's publish period.
- [ ] CBF `odom_to` (0.2 s) is several odometry periods.
- [ ] CBF `max_vel_xy` (1.0 m/s) ≤ what ANYmal accepts / the planner commands.
- [ ] Selector `self_box` `[-0.6, 0.6, -0.35, 0.35]` covers the legs, including the swinging feet, and anything of the UniPilot or payload the lidar sees.
  - It must be no larger than necessary: obstacles inside the box are invisible.
  - The CBF safety circle (control point + `epsilon` → front edge at x ≈ 0.68 m) must reach beyond the box front (0.6 m).
- [ ] Selector height band `min_height: -0.35`, `max_height: 0.6` (relative to `base`):
  - Measure the base height above ground when standing/walking (assumed ≈ 0.5-0.6 m) and set `min_height` ≈ −(base height) + 0.15-0.2 m.
  - Set `max_height` to the top of the robot + UniPilot + margin, relative to `base`.

## 4. Selector bring-up (robot standing, then walking, no CBF in the loop)

Launch: `ros2 launch cbf_pc_selector anymal.launch.py` (or `config:=<file>`).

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

- [ ] Send velocity steps (e.g. 0 → 0.5 m/s forward, then lateral) **through the same command path the CBF will use** (bridge, mux, ...). Record cmd and UniPilot odometry transformed into `base`.
- [ ] Fit dead time + first-order lag per axis.
  - The CBF uses a single `tau`. Take the slower of vx/vy and include the dead time (τ ≈ τ_lag + dead time is a reasonable start).
  - The robust term `rho` covers the remaining mismatch.
- [ ] Put the identified values into `sim/sim_config.yaml` (`robot.dead_time`, `tau_vx`, `tau_vy`, `max_acc`, `track_err_std`) and re-run the sim benchmark:
  `python sim/bench.py --seeds 5`. See `sim/README.md` for the conda env.
  - All scenarios except `backward_into_wall` must pass. That one is a known blind spot.
  - With a pessimistic model (`--sim robot.dead_time=0.15 --sim robot.tau_vx=0.45 --sim robot.tau_vy=0.5 --sim robot.track_err_std=0.08`), `gain: 3.0` failed `thin_pole_offset` (front corner contact) and `gain: 2.0` passed. Re-check this with the identified model.

## 6. CBF in shadow mode (filter computes, ANYmal still driven directly)

Launch without `cmd_out_topic`, so it only publishes on `/composite_cbf/safe_cmd_twist(_stamped)`:

```
ros2 launch composite_cbf anymal.launch.py odom_topic:=<odom> cmd_in_topic:=<path follower out>
```

- [ ] Startup log shows `velocity mode: tau=..., rho=..., epsilon=...`, with no TF warnings (`waiting for transform ...`).
- [ ] Open space: `safe_cmd_twist` == nominal cmd (pass-through, up to the low-pass filters and `max_vel_xy` clamp). Compare `/composite_cbf/input_viz` and `output_viz` in PlotJuggler.
- [ ] Walk the robot (teleop or path follower driving directly) toward a wall:
  - the safe command decreases smoothly as the wall gets closer, and reaches ~0 at the expected distance (control point to wall ≈ `epsilon`);
  - it only cuts the component toward the wall: lateral motion along the wall is kept.
- [ ] Odometry sign check: drive forward and confirm the CBF sees +vx in `base`. A wrong odometry TF is the most likely silent failure.
  - Symptom: the filter brakes when moving away from obstacles, or does nothing when approaching.
- [ ] Fail-safes (expect zero linear **and** yaw command, with an error in the log):
  - [ ] kill the selector → `no obstacle message within obs_to` (requires `obs_stream_stop: true`);
  - [ ] kill / remap away the odometry with obstacles in view → `odometry timeout with obstacles present`;
  - [ ] stop the path follower → `input cmd timeout`, zero.

## 7. Closed loop on hardware (CBF drives ANYmal)

Safety: e-stop in hand, start slow, soft obstacles (foam, cardboard boxes, a person holding a board) before hard ones.

- [ ] Set `max_vel_xy: 0.3` for the first runs, then increase.
- [ ] Launch with `cmd_out_topic:=<anymal cmd>` (or `cmd_out_stamped_topic`), make sure the path follower no longer publishes there.
- [ ] Test cases, in this order. Repeat each at increasing speed (0.3 → 0.6 → 1.0 m/s):
  - [ ] head-on toward a wall: stops before contact, no oscillation;
  - [ ] oblique approach / graze along a wall: slides along, no stop-and-go;
  - [ ] thin pole straight ahead and slightly offset (front corner!);
  - [ ] turn in place next to a wall (yaw is not filtered; the ω×c term protects the front);
  - [ ] turning into an obstacle while walking forward;
  - [ ] doorway ~1.2 m: must pass. Doorway ~0.8 m: must stop;
  - [ ] person stepping in front of the robot (dynamic);
  - [ ] full autonomy: art_planner + path follower through a cluttered area. The filter should rarely intervene.
- [ ] Record bags of every run (cmd in, safe cmd out, odometry, selector cloud).

## 8. Tuning guide (current values in `config/anymal.yaml`)

| Symptom | Likely fix |
| --- | --- |
| Stops too far from obstacles / too conservative | lower `epsilon`, raise `gain` or `alpha`, lower `rho` |
| Gets too close / touches front corners | raise `epsilon`, lower `gain`, raise `rho`, check `tau` (too small = model too optimistic) |
| Oscillation / stop-and-go near obstacles | raise `tau` toward the identified value, lower `alpha`, lower `lp_gain_out` (more smoothing), raise selector `percentile` / `min_per_bin` (noisy points) |
| Command chatter in clutter | selector: fewer, cleaner points (`bins_w`, `percentile`, `min_per_bin`). The log-sum-exp is biased by point count, so never feed the raw scan. |
| Sluggish response to the planner in open space | raise `lp_gain_in` / `lp_gain_out` toward 1 (1 = no filtering) |
| Brakes when turning near obstacles | check `control_point_x` and the odometry `wz`; reduce `control_point_x` if the circle reaches too far forward |

- Current values: epsilon 0.45, gain 3.0, power 0.75, sigma 0.1, kappa 100, gamma 40, alpha 4.0, rho 0.5, tau 0.3, lp_gain_in/out 0.5, max_acc_xy 2.0, max_vel_xy 1.0.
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

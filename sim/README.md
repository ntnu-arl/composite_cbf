# Local 2D simulation (ANYmal, velocity-commanded)

Desktop simulation for testing the filter core and tuning its parameters without ROS.
It compiles the **unmodified** `../src/CbfSafetyFilter.cpp` into a shared library and drives it from Python,
and it loads the **same** `../config/anymal.yaml` as the ROS node, so tuned values carry over directly.

Not part of the ROS package (colcon ignores it: it has no `package.xml`).

## Setup

A conda environment provides Python, numpy, pyyaml, pygame, CMake and Eigen. The C++ compiler is the system one
(Xcode command line tools on macOS: `xcode-select --install`).

```bash
# from the package root
conda env create -f sim/environment.yml      # once
conda activate composite_cbf_sim
cmake -S sim -B sim/build -DCMAKE_BUILD_TYPE=Release && cmake --build sim/build
```

Rebuild (`cmake --build sim/build`) after changing the C++ core. Without the conda env, any C++17 compiler,
CMake ≥ 3.18 and Python 3 with `numpy`, `pyyaml` and `pygame` work; Eigen's headers are then downloaded at
configure time if Eigen is not installed.

Changes to `config/anymal.yaml` and `sim/sim_config.yaml` need no rebuild: press `R` in the GUI.

## Interactive

```bash
python sim/sim.py                       # maps: playground (default), corridor, forest, wall
python sim/sim.py --map corridor --set rho=0.5 --sim robot.dead_time=0.12
```

| Keys | |
| --- | --- |
| `W`/`S`, `↑`/`↓` | forward / backward |
| `A`/`D` | strafe left / right |
| `Q`/`E`, `←`/`→` | yaw left / right |
| `+`/`-` | command speed scale |
| `F` | filter on / off (bypass, to compare) |
| `R` | reload `config/anymal.yaml` and `sim/sim_config.yaml` without resetting |
| `Backspace` | reset |
| `1`–`4` | switch map |
| `C` | camera: follow robot / fit map |
| `P`, `Space` | pause |
| `,` / `.` | slower / faster time |
| left click / shift+click / right click | add pillar / add thin pole / remove pillar |

Display: blue arrow = operator command, orange = filtered command, white = true velocity (1 m/s = 1 m),
yellow circle = `epsilon` around the control point, cyan ring = lidar, dim cyan = raw scan,
bright cyan = points passed to the filter.

Typical tuning loop: edit `config/anymal.yaml`, press `R`, drive the same situation again.

## Headless benchmark

Scripted scenarios (walls at several incidence angles, thin pole, concave corner, passable / blocking doors,
strafing and turning into walls, turning in place next to a wall, turning into a pillar, reversing into a wall
outside the FoV) with pass/fail checks.

```bash
python sim/bench.py                                   # nominal model
python sim/bench.py --seeds 5                         # worst case over 5 noise seeds
python sim/bench.py --set rho=0.5 --set alpha=3       # try filter parameters
python sim/bench.py --sim robot.dead_time=0.15 --sim robot.tau_vx=0.45   # model mismatch
python sim/bench.py --no-filter                       # baseline without filter
```

Exits non-zero if a scenario fails.

## What is modelled

`sim/sim_config.yaml`:

- **Robot** (`anymal_model.py`): body-frame twist command, then dead time, the locomotion controller's
  command limits, a per-axis first-order lag with acceleration saturation, gait-induced velocity ripple
  (trot) and a slowly varying tracking error (Ornstein-Uhlenbeck). The footprint is a 0.93 × 0.53 m rectangle.
  **These numbers are estimates.** Fit `dead_time`, `tau_*` and `max_acc` from cmd-vs-odometry step
  responses in your own bags before relying on the tuning.
- **Odometry**: true body velocity + noise at 100 Hz.
- **Lidar**: forward-facing hemispherical lidar projected to 2D (180° fan, 1°, 10 Hz, 50 ms latency, range noise),
  mounted at `lidar.mount_x/y` in the base frame.
- **Point selector**: one point per 10° azimuth bin around the lidar within 4 m (range `percentile`, 0 = closest),
  transformed to the base frame, as `cbf_pc_selector` does upstream of the
  filter on the robot. This matters: the composite CBF's log-sum-exp is biased by about `-(gamma/kappa)*log(N)`
  for `N` similar points. Feeding a raw scan (~150 wall points) makes the filter much too conservative
  (in the corridor the robot crawls at ~0.25 of the commanded speed) and makes the lateral command chatter.
- **Contact**: footprint vs. obstacles; on contact the motion is blocked and counted.

Not modelled: terrain or 3D structure, and accumulation of obstacles that left the FoV. With a front-mounted 180° lidar
and the safety circle on the front half, reversing or strafing the rear half into unseen obstacles is not protected
(see `backward_into_wall` in the benchmark).

## Files

| File | |
| --- | --- |
| `cbf_capi.cpp`, `CMakeLists.txt` | C API around `CbfSafetyFilter`, shared library build |
| `cbf.py` | ctypes wrapper, filter yaml loading |
| `anymal_model.py` | horizontal velocity-tracking model |
| `world.py` | maps, raycasting, footprint clearance |
| `simcore.py` | event scheduling (cmd / filter / odom / lidar rates), contact handling |
| `sim.py` | interactive pygame front end |
| `bench.py` | headless scenarios |
| `sim_config.yaml` | robot / sensor / selector model parameters |

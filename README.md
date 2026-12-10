# Composite CBF for Collision Avoidance

This repository contains the ROS implementation of the **Composite CBF Safety Filter for Collision Avoidance for Multirotors**.  
It computes the optimally minimal modifications to an acceleration setpoint that prevent collisions based on velocity estimates and depth measurements.

See our [paper video on YouTube!](https://www.youtube.com/watch?v=8nnfFECLjxw)

The filter operates using real-time onboard range measurements and velocity estimation.
Specifically, the filter operates on a downsampled point cloud from the onboard sensor mounted on the robot, including, e.g., Intel RealSense D455 and alike, small-scale Time-of-Flight sensors, or LiDARs.
We release a point cloud selector node for generic depth / range sensors on [this dedicated repo](https://github.com/ntnu-arl/cbf_pc_selector).

The node implements the unconstrained-FoV case.
It relies on computing an analytical solution to the underlying CBF-QP, which is computationally efficient.

We also release an [embedded implementation for PX4](https://github.com/ntnu-arl/PX4-CBF).

## Input modes: multirotors and ANYmal

Hardware bring-up checklist for ANYmal D on the UniPilot: [ANYMAL_SETUP.md](ANYMAL_SETUP.md).

The same core serves acceleration-commanded and velocity-commanded robots, selected with `input_mode`:

* `acceleration` (default): the original formulation for multirotors. Input and output are body accelerations.
* `velocity`: velocity-commanded legged robots (ANYmal D on UniPilot). Input and output are body velocities.

In velocity mode, the robot's velocity tracking is modelled as a first-order lag, and the acceleration is used as a virtual input to the unchanged second-order robust composite CBF.
The safety circle is centred on a control point `c` fixed in the base frame (e.g. on the front half of the body, which the forward-facing lidar sees), and the filter acts on the velocity of that point:

```
q_i = p_i - c                      v_c = v + w x c          (w: yaw rate from odometry / command)
a_nom  = (v_des + w_des x c - v_c) / tau
a_safe = a_nom + eta * Lg_h        (robust CBF-QP, analytical solution)
u      = v_c + tau * a_safe - w_des x c
```

When the filter is inactive, `u = v_des` exactly; the yaw rate is passed through unfiltered.
Mismatch between the lag model and the real tracking dynamics (dead time, per-axis lag, gait, turning) is covered by the robust term `rho`.
With `planar: true`, obstacles, velocities and commands are projected on the xy plane, so the obstacle cloud must not contain ground points.

ANYmal setup (`config/anymal.yaml`, `launch/anymal.launch.py`): everything runs on UniPilot, ANYmal only receives the safe twist.

```
art_planner -> path_follower_forward --cmd--> composite_cbf --safe cmd--> ANYmal
Hesai -> [height crop] -> cbf_pc_selector --cloud in base--> composite_cbf <-- UniPilot odometry
```

* The odometry twist is transformed from its `child_frame_id` into `frame_body` (ANYmal `base`) using TF, including the lever arm.
* `cbf_pc_selector` already outputs the cloud in the body frame, so `lidar_offset_{x,y,z}` stays 0. It is only needed for a cloud in the sensor frame.
* `obs_stream_stop: true` commands zero velocity if no obstacle message arrived within `obs_to`; the selector must then publish every cycle, also when empty.
* The launch file only remaps the topics given as arguments; without `cmd_out_topic` it runs in shadow mode.

```
ros2 launch composite_cbf anymal.launch.py odom_topic:=<odometry> cmd_in_topic:=<path follower twist> cmd_out_topic:=<anymal twist>
```

A ROS-free 2D simulation for testing and tuning the velocity mode on a desktop is in [sim/](sim/README.md).

## Installation

### Requirements

* ROS 2 (Tested on Humble)
* mavros-msgs
* Eigen3

### Installation

* Clone the repo in the `src` folder of your workspace and install it using Colcon.
* Install the [point cloud selector node](https://github.com/ntnu-arl/cbf_pc_selector).

## Config

The yaml config files are loaded as ROS2 parameters in the node.

The CBF tuning is presented in [our paper, Section V.E](https://arxiv.org/html/2504.15850v1#S5).

We report here the table detailing the config files:

| Parameter     | Range     | Effect when increasing        |
| ------------- | --------- | ----------------------------- |
| `epsilon`     | >0        | Larger avoidance radius       |
| `kappa`       | [10, 100] | Less smooth approximation     |
| `gamma`       | [10, 100] | Reacts to farther obstacles   |
| `alpha`       | [1, 3]    | Increased filter sensitivity  |
| `pole_0`      | [-3, -1]  | Damped response               |
| `lp_gain_out` | [0, 1]    | Lesser acc. smoothing         |
| `max_acc_xy`  | >0        | Larger maximum output xy acc. |
| `max_acc_z`   | >0        | Larger maximum output z acc.  |
| `obs_to`      | >0        | Longer timeout for old input  |
| `input_mode`  | `acceleration` / `velocity` | Command type of the robot |
| `planar`      | bool      | Project everything on xy      |
| `lidar_offset_{x,y,z}` | m | Origin of the cloud frame in the body frame |
| `tau` *       | >0        | Slower assumed vel. tracking  |
| `max_vel_xy`, `max_vel_z` * | >=0 | Larger max output velocity |
| `control_point_{x,y}` * | m | Centre of the safety circle in the body frame |
| `odom_to` *   | >0        | Longer timeout for old odometry |
| `obs_stream_stop` * | bool | Stop if the obstacle stream is lost |
| `frame_body`  | frame     | Odometry twist is transformed into it (empty: as is) |

\* velocity mode only
| `cmd_to`      | >0        | Longer timeout for old ref.   |


## Cite

If you use this work in your research, please cite the following publication:

```bibtex
@INPROCEEDINGS{harms2025safe,
  AUTHOR={Marvin Harms and Martin Jacquet and Kostas Alexis},
  TITLE={Safe Quadrotor Navigation using Composite Control Barrier Functions},
  BOOKTITLE={2025 IEEE International Conference on Robotics and Automation (ICRA)},
  YEAR={2025},
  URL={https://arxiv.org/abs/2502.04101},
}
```

Or, if you use our embedded implementation, please cite:

```bibtex
@INPROCEEDINGS{misyats2025embedded,
  AUTHOR={Misyats, Nazar and Harms, Marvin and Nissov, Morten and Jacquet, Martin and Alexis, Kostas},
  TITLE={Embedded Safe Reactive Navigation for Multirotors Systems using Control Barrier Functions},
  BOOKTITLE={2025 International Conference on Unmanned Aircraft Systems (ICUAS)},
  pages={697--704},
  YEAR={2025},
  URL={https://arxiv.org/abs/2504.15850},
}
```

## Acknowledgements

This work was supported by the European Commission Horizon Europe grants DIGIFOREST (EC 101070405) and SPEAR (EC 101119774).

## Contact

* [Martin Jacquet](mailto:marvin.jacquet@ntnu.no)
* [Marvin Harms](mailto:marvin.c.harms@ntnu.no)
* [Kostas Alexis](mailto:konstantinos.alexis@ntnu.no)

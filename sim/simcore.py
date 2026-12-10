"""Simulation core shared by the interactive GUI (sim.py) and the headless benchmark (bench.py).

Event rates mirror the robot setup: operator commands at sim.cmd_rate, filter at ctrl_freq (from the filter
yaml), odometry at odom.rate, lidar scans at lidar.rate (delivered after lidar.latency, stamped at scan time).
"""

import collections
import copy
import math
import pathlib

import numpy as np
import yaml

from anymal_model import AnymalModel
from cbf import DEFAULT_FILTER_CFG, STOP_FLAGS, CbfFilter, load_filter_config
from world import MAPS

SIM_DIR = pathlib.Path(__file__).resolve().parent
DEFAULT_SIM_CFG = SIM_DIR / "sim_config.yaml"


def parse_overrides(items):
    """['a=1', 'robot.tau_vx=0.3'] -> {'a': 1.0, 'robot.tau_vx': 0.3}"""
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k.strip()] = yaml.safe_load(v)
    return out


class Sim:
    def __init__(self, map_name="playground", filter_cfg=DEFAULT_FILTER_CFG, sim_cfg=DEFAULT_SIM_CFG,
                 filter_overrides=None, sim_overrides=None, world=None):
        self.filter_cfg_path = filter_cfg
        self.sim_cfg_path = sim_cfg
        self.filter_overrides = filter_overrides or {}
        self.sim_overrides = sim_overrides or {}
        self.filter_enabled = True
        self._load_configs()
        if self.fcfg.get("input_mode") != "velocity":
            print(f"[sim] warning: the simulated robot is velocity-commanded but input_mode is "
                  f"'{self.fcfg.get('input_mode')}'")
        self.world = world if world is not None else MAPS[map_name]()
        self.reset()

    # ---------------------------------------------------------------- config
    def _load_configs(self):
        fcfg = load_filter_config(self.filter_cfg_path)
        fcfg.update(self.filter_overrides)
        with open(self.sim_cfg_path) as f:
            scfg = yaml.safe_load(f)
        for k, v in self.sim_overrides.items():
            section, key = k.split(".", 1)
            if section not in scfg or key not in scfg[section]:
                raise KeyError(f"unknown sim parameter '{k}'")
            scfg[section][key] = v
        self.fcfg, self.scfg = fcfg, scfg

    def reload(self):
        """Re-read both yaml files and apply them without resetting the robot."""
        self._load_configs()
        self.cbf.set_params(self.fcfg)
        self.robot.cfg = self.scfg["robot"]

    def set_map(self, name):
        self.world = MAPS[name]()
        self.reset()

    # ---------------------------------------------------------------- state
    def reset(self, pose=None):
        s = self.scfg
        self.rng = np.random.default_rng(s["sim"]["seed"])
        self.robot = AnymalModel(s["robot"], self.rng)
        self.robot.reset(*(pose if pose is not None else self.world.start))
        self.cbf = CbfFilter(self.fcfg)

        self.t = 0.0
        self.op_cmd = np.zeros(3)          # operator command (vx, vy, wz), body frame
        self.safe_cmd = np.zeros(3)        # command sent to the robot
        self.v_meas = np.zeros(2)
        self.status = 0
        self.status_latched = 0
        self.wz_des = 0.0
        self.wz_meas = 0.0

        self._next = {"odom": 0.0, "lidar": 0.0, "cmd": 0.0, "ctrl": 0.0}
        self._scan_queue = collections.deque()
        self.scan_world = np.zeros((0, 2))  # last delivered raw scan, world frame (for drawing)
        self.sel_world = np.zeros((0, 2))   # points actually passed to the filter, world frame

        self.collisions = 0
        self.in_contact = False
        self.clear, self.center_dist = self.world.clearance(
            self.robot.pos, self.robot.yaw, s["robot"]["length"], s["robot"]["width"], self.control_point())
        self.min_clear = self.clear
        self.min_center = self.center_dist
        self.history = collections.deque(maxlen=int(12 * self.fcfg.get("ctrl_freq", 50.0)))
        self.trail = collections.deque(maxlen=3000)

    def set_operator_cmd(self, vx, vy, wz):
        self.op_cmd = np.array([vx, vy, wz], dtype=float)

    # ---------------------------------------------------------------- geometry
    def lidar_mount(self):
        """Physical lidar position in the base frame."""
        L = self.scfg["lidar"]
        return np.array([float(L["mount_x"]), float(L["mount_y"])])

    def control_point(self):
        return np.array([float(self.fcfg.get("control_point_x", 0.0)), float(self.fcfg.get("control_point_y", 0.0))])

    # ---------------------------------------------------------------- sensors
    def _scan(self):
        """Returns (selected points in the base frame, raw points world, selected points world).
        Like cbf_pc_selector, selection happens in the lidar frame and the output is transformed to the base."""
        L = self.scfg["lidar"]
        r = self.robot
        c, s = math.cos(r.yaw), math.sin(r.yaw)
        mount = self.lidar_mount()
        to_world = np.array([[c, s], [-s, c]])
        origin = r.pos + mount @ to_world
        half = math.radians(L["fov_deg"]) / 2.0
        n = int(round(L["fov_deg"] / L["resolution_deg"])) + 1
        rel = np.linspace(-half, half, n)
        rng = self.world.raycast(origin, r.yaw + rel, L["max_range"])
        hit = np.isfinite(rng) & (rng >= L["min_range"])
        rng = rng[hit] + L["noise_std"] * self.rng.standard_normal(hit.sum())
        rel = rel[hit]
        # points in the lidar frame (axes aligned with the base)
        pts_lidar = np.stack([rng * np.cos(rel), rng * np.sin(rel)], axis=1)
        sel_lidar = self._select(pts_lidar)
        sel_base = sel_lidar + mount
        return sel_base, origin + pts_lidar @ to_world, origin + sel_lidar @ to_world

    def _select(self, pts):
        """Point selector, as cbf_pc_selector does on the sensor cloud upstream of the filter: per azimuth bin
        around the sensor, keep the point at the given range percentile (0 = closest), if the bin holds more
        than min_per_bin points. Without it, the log-sum-exp in the composite CBF is biased by
        -(gamma/kappa)*log(N) for N similar points, i.e. it depends on the point count."""
        S = self.scfg["selector"]
        if not S["enabled"] or not len(pts):
            return pts
        d = np.linalg.norm(pts, axis=1)
        keep = d <= S["max_range"]
        pts, d = pts[keep], d[keep]
        if not len(pts):
            return pts
        bins = np.floor((np.degrees(np.arctan2(pts[:, 1], pts[:, 0])) + 180.0) / S["bin_deg"]).astype(int)
        order = np.lexsort((d, bins))                   # by bin, then distance
        b_sorted = bins[order]
        starts = np.flatnonzero(np.r_[True, b_sorted[1:] != b_sorted[:-1]])
        counts = np.diff(np.r_[starts, len(b_sorted)])
        valid = counts > S["min_per_bin"]
        idx = starts[valid] + np.floor(counts[valid] * S["percentile"] / 100.0).astype(int).clip(max=counts[valid] - 1)
        return pts[order][idx]

    # ---------------------------------------------------------------- stepping
    def step(self, duration):
        s = self.scfg
        dt = 1.0 / s["sim"]["physics_rate"]
        n = max(1, int(round(duration / dt)))
        rl, rw = s["robot"]["length"], s["robot"]["width"]
        cp = self.control_point()
        ctrl_period = 1.0 / max(1.0, float(self.fcfg.get("ctrl_freq", 50.0)))

        for _ in range(n):
            t = self.t
            nx = self._next

            if t >= nx["odom"]:
                noise = s["odom"]["noise_std"] * self.rng.standard_normal(3)
                self.v_meas = self.robot.v_true[:2] + noise[:2]
                self.wz_meas = self.robot.v_true[2] + noise[2]
                self.cbf.set_vel(self.v_meas, self.wz_meas, t)
                nx["odom"] += 1.0 / s["odom"]["rate"]

            if t >= nx["lidar"]:
                self._scan_queue.append((t + s["lidar"]["latency"], t, *self._scan()))
                nx["lidar"] += 1.0 / s["lidar"]["rate"]
            while self._scan_queue and self._scan_queue[0][0] <= t:
                _, stamp, sel_base, raw_world, sel_world = self._scan_queue.popleft()
                self.cbf.set_obstacles(sel_base, stamp)
                self.scan_world, self.sel_world = raw_world, sel_world

            if t >= nx["cmd"]:
                self.wz_des = self.op_cmd[2]
                self.cbf.set_cmd(self.op_cmd[:2], self.wz_des, t)
                nx["cmd"] += 1.0 / s["sim"]["cmd_rate"]

            if t >= nx["ctrl"]:
                u, status = self.cbf.apply(t)
                self.status = status
                self.status_latched |= status
                wz = 0.0 if status & STOP_FLAGS else self.wz_des
                if self.filter_enabled:
                    self.safe_cmd = np.array([u[0], u[1], wz])
                else:
                    self.safe_cmd = self.op_cmd.copy()
                self.robot.command(t, self.safe_cmd)
                self.history.append((t, *self.op_cmd[:2], *self.safe_cmd[:2], *self.robot.v_true[:2], self.clear))
                nx["ctrl"] += ctrl_period

            prev_pos, prev_yaw = self.robot.pos.copy(), self.robot.yaw
            self.robot.step(t, dt)
            self.t = t + dt

            clear, center = self.world.clearance(self.robot.pos, self.robot.yaw, rl, rw, cp)
            if clear <= 0.0:
                # contact: block the motion
                self.robot.pos, self.robot.yaw = prev_pos, prev_yaw
                self.robot.stop_motion()
                if not self.in_contact:
                    self.collisions += 1
                self.in_contact = True
                clear, center = self.world.clearance(self.robot.pos, self.robot.yaw, rl, rw, cp)
                clear = min(clear, 0.0)
            elif clear > 0.01:
                self.in_contact = False
            self.clear, self.center_dist = clear, center
            self.min_clear = min(self.min_clear, clear)
            self.min_center = min(self.min_center, center)

            if not self.trail or np.linalg.norm(self.trail[-1] - self.robot.pos) > 0.05:
                self.trail.append(self.robot.pos.copy())

    def snapshot_cfg(self):
        return copy.deepcopy(self.fcfg), copy.deepcopy(self.scfg)

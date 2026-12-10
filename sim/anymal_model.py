"""Planar (horizontal) model of ANYmal's closed-loop velocity tracking.

Command path:  body-frame twist cmd -> dead time -> clamp to controller limits
               -> per-axis first-order lag with acceleration saturation  (tracked velocity)
               -> + gait ripple + slowly varying tracking error           (true body velocity)
               -> integrated in the world frame.
"""

import collections
import math

import numpy as np


class AnymalModel:
    def __init__(self, cfg, rng):
        self.cfg = cfg
        self.rng = rng
        self.reset(0.0, 0.0, 0.0)

    def reset(self, x, y, yaw):
        self.pos = np.array([x, y], dtype=float)
        self.yaw = float(yaw)
        self.v_track = np.zeros(3)      # tracked (vx, vy, wz), body frame
        self.v_true = np.zeros(3)       # incl. ripple and tracking error
        self.track_err = np.zeros(3)
        self.phase = 0.0
        self.activity = 0.0             # 0 = standing, 1 = stepping
        self._cmd_queue = collections.deque()
        self._cmd_applied = np.zeros(3)

    def command(self, t, cmd):
        """Send a body-frame twist command (vx, vy, wz) at time t."""
        self._cmd_queue.append((t, np.asarray(cmd, dtype=float).copy()))

    def stop_motion(self):
        """Hard stop (used on collision contact)."""
        self.v_track[:] = 0.0
        self.v_true[:] = 0.0
        self.track_err[:] = 0.0

    def _delayed_cmd(self, t):
        dead_time = self.cfg["dead_time"]
        while self._cmd_queue and self._cmd_queue[0][0] <= t - dead_time:
            self._cmd_applied = self._cmd_queue.popleft()[1]
        return self._cmd_applied

    def step(self, t, dt):
        c = self.cfg
        cmd = self._delayed_cmd(t).copy()
        cmd[0] = np.clip(cmd[0], -c["max_vx"], c["max_vx"])
        cmd[1] = np.clip(cmd[1], -c["max_vy"], c["max_vy"])
        cmd[2] = np.clip(cmd[2], -c["max_wz"], c["max_wz"])

        # first-order lag per axis + acceleration saturation
        tau = np.array([c["tau_vx"], c["tau_vy"], c["tau_wz"]])
        acc = (cmd - self.v_track) / tau
        a_lin = np.linalg.norm(acc[:2])
        if a_lin > c["max_acc"]:
            acc[:2] *= c["max_acc"] / a_lin
        acc[2] = np.clip(acc[2], -c["max_acc_yaw"], c["max_acc_yaw"])
        self.v_track += acc * dt

        # gait activity (stepping when commanded or moving), smoothed
        moving = np.linalg.norm(cmd[:2]) > 0.05 or abs(cmd[2]) > 0.05 or np.linalg.norm(self.v_track[:2]) > 0.05
        self.activity += (float(moving) - self.activity) * min(1.0, dt / 0.3)
        self.phase = (self.phase + 2.0 * math.pi * c["gait_freq"] * dt) % (2.0 * math.pi)

        speed = np.linalg.norm(self.v_track[:2])
        ripple = self.activity * np.array([
            (c["ripple_vx"] + c["ripple_vx_per_mps"] * speed) * math.sin(2.0 * self.phase),
            c["ripple_vy"] * math.sin(self.phase),
            c["ripple_wz"] * math.sin(self.phase + 0.5),
        ])

        # Ornstein-Uhlenbeck tracking error
        tc = c["track_err_tc"]
        sigma = c["track_err_std"] * np.array([1.0, 1.0, 0.5])
        self.track_err += -self.track_err * dt / tc + sigma * math.sqrt(2.0 * dt / tc) * self.rng.standard_normal(3)

        self.v_true = self.v_track + ripple + self.activity * self.track_err

        # integrate pose
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        self.pos += dt * np.array([cy * self.v_true[0] - sy * self.v_true[1],
                                   sy * self.v_true[0] + cy * self.v_true[1]])
        self.yaw = (self.yaw + dt * self.v_true[2] + math.pi) % (2.0 * math.pi) - math.pi

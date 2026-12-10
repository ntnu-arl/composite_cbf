#!/usr/bin/env python3
"""Interactive 2D simulation: drive ANYmal with the keyboard through the composite CBF safety filter.

  python sim/sim.py [--map playground|corridor|forest|wall] [--set rho=0.5] [--sim robot.dead_time=0.1]

Keys
  W/S or Up/Down   forward / backward        A/D         strafe left / right
  Q/E or Left/Right yaw left / right         + / -       command speed scale
  F  filter on/off   R  reload yaml configs   Backspace  reset   1-4  maps
  C  camera follow/fit   P/Space  pause   , / .  slower / faster time   Esc  quit
Mouse
  left click: add pillar (shift: thin pole)   right click: remove pillar
"""

import argparse
import math
import sys

import numpy as np
import pygame

from cbf import status_str
from simcore import Sim, parse_overrides
from world import MAP_KEYS

W, H = 1400, 860
PANEL_W = 440
VIEW_W = W - PANEL_W

BG = (22, 24, 28)
GRID = (36, 39, 45)
OBST = (120, 126, 138)
WALL = (170, 176, 188)
SCAN = (60, 210, 230)
SCAN_RAW = (50, 110, 125)
ROBOT = (90, 200, 120)
ROBOT_HIT = (235, 70, 70)
EPS = (230, 200, 80)
C_CMD = (90, 140, 255)
C_SAFE = (255, 150, 60)
C_TRUE = (235, 235, 235)
TEXT = (215, 218, 224)
DIM = (130, 134, 142)
RED = (240, 90, 90)
GREEN = (110, 210, 130)


class View:
    def __init__(self):
        self.follow = True
        self.scale = 70.0
        self.center = np.zeros(2)

    def fit(self, world):
        x0, y0, x1, y1 = world.bounds()
        self.center = np.array([(x0 + x1) / 2, (y0 + y1) / 2])
        self.scale = 0.92 * min(VIEW_W / max(x1 - x0, 1.0), H / max(y1 - y0, 1.0))

    def update(self, sim):
        if self.follow:
            self.scale = 70.0
            self.center = sim.robot.pos.copy()
        else:
            self.fit(sim.world)

    def w2s(self, p):
        p = np.asarray(p, dtype=float)
        x = VIEW_W / 2 + (p[..., 0] - self.center[0]) * self.scale
        y = H / 2 - (p[..., 1] - self.center[1]) * self.scale
        return np.stack([x, y], axis=-1)

    def s2w(self, sx, sy):
        return np.array([(sx - VIEW_W / 2) / self.scale + self.center[0],
                         -(sy - H / 2) / self.scale + self.center[1]])


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def draw_arrow(surf, view, origin, vec_world, color, width=3):
    if np.linalg.norm(vec_world) < 1e-3:
        return
    a, b = view.w2s(origin), view.w2s(origin + vec_world)
    pygame.draw.line(surf, color, a, b, width)
    d = b - a
    n = np.linalg.norm(d)
    if n > 6:
        d /= n
        perp = np.array([-d[1], d[0]])
        pygame.draw.polygon(surf, color, [b, b - 10 * d + 5 * perp, b - 10 * d - 5 * perp])


def draw_world(surf, sim, view, overlay):
    surf.fill(BG, pygame.Rect(0, 0, VIEW_W, H))

    # 1 m grid
    x0, y0 = view.s2w(0, H)
    x1, y1 = view.s2w(VIEW_W, 0)
    for gx in range(int(math.floor(x0)), int(math.ceil(x1)) + 1):
        sx = view.w2s([gx, 0])[0]
        pygame.draw.line(surf, GRID, (sx, 0), (sx, H))
    for gy in range(int(math.floor(y0)), int(math.ceil(y1)) + 1):
        sy = view.w2s([0, gy])[1]
        pygame.draw.line(surf, GRID, (0, sy), (VIEW_W, sy))

    # trail
    if len(sim.trail) > 1:
        pygame.draw.lines(surf, (70, 90, 80), False, view.w2s(np.array(sim.trail)), 2)

    # obstacles
    for poly in sim.world.polygons:
        pygame.draw.polygon(surf, OBST, view.w2s(poly))
    for x1_, y1_, x2_, y2_ in sim.world.walls:
        pygame.draw.line(surf, WALL, view.w2s([x1_, y1_]), view.w2s([x2_, y2_]), 4)
    for cx, cy, r in sim.world.circles:
        pygame.draw.circle(surf, OBST, view.w2s([cx, cy]), max(2, r * view.scale))

    r = sim.robot
    L = sim.scfg["lidar"]
    R = rot(r.yaw)

    # lidar FoV wedge (translucent)
    overlay.fill((0, 0, 0, 0))
    half = math.radians(L["fov_deg"]) / 2
    mount = r.pos + R @ sim.lidar_mount()
    rng = min(L["max_range"], 4.0)
    arc = [mount] + [mount + rng * np.array([math.cos(r.yaw + a), math.sin(r.yaw + a)])
                     for a in np.linspace(-half, half, 40)]
    pygame.draw.polygon(overlay, (60, 210, 230, 22), view.w2s(np.array(arc)))
    surf.blit(overlay, (0, 0))

    # raw scan points (dim) and the points passed to the filter (bright)
    for p in view.w2s(sim.scan_world):
        pygame.draw.circle(surf, SCAN_RAW, p, 1)
    for p in view.w2s(sim.sel_world):
        pygame.draw.circle(surf, SCAN, p, 4)

    # epsilon circle around the control point, lidar position
    eps = float(sim.fcfg.get("epsilon", 0.0))
    cp_world = r.pos + R @ sim.control_point()
    pygame.draw.circle(surf, EPS, view.w2s(cp_world), max(1, eps * view.scale), 1)
    pygame.draw.circle(surf, EPS, view.w2s(cp_world), 3)

    pygame.draw.circle(surf, SCAN, view.w2s(mount), 5, 2)

    # footprint
    hl, hw = sim.scfg["robot"]["length"] / 2, sim.scfg["robot"]["width"] / 2
    corners = np.array([[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]]) @ R.T + r.pos
    col = ROBOT_HIT if sim.in_contact else ROBOT
    pygame.draw.polygon(surf, col, view.w2s(corners), 3)
    pygame.draw.line(surf, col, view.w2s(r.pos), view.w2s(r.pos + R @ np.array([hl, 0])), 3)

    # velocity arrows (world frame, 1 m/s = 1 m)
    draw_arrow(surf, view, r.pos, R @ sim.op_cmd[:2], C_CMD, 4)
    draw_arrow(surf, view, r.pos, R @ sim.safe_cmd[:2], C_SAFE, 3)
    draw_arrow(surf, view, r.pos, R @ r.v_true[:2], C_TRUE, 2)


def draw_chart(surf, rect, font, title, series, t_now, span, y_range, zero_line=True):
    x, y, w, h = rect
    pygame.draw.rect(surf, (30, 33, 38), rect)
    pygame.draw.rect(surf, GRID, rect, 1)
    lo, hi = y_range

    def to_px(t, v):
        return (x + w * (1 - (t_now - t) / span), y + h * (1 - (np.clip(v, lo, hi) - lo) / (hi - lo)))

    if zero_line and lo < 0 < hi:
        zy = to_px(t_now, 0.0)[1]
        pygame.draw.line(surf, GRID, (x, zy), (x + w, zy))
    for ts, vs, color in series:
        if len(ts) > 1:
            pts = [to_px(t, v) for t, v in zip(ts, vs) if t_now - t <= span]
            if len(pts) > 1:
                pygame.draw.lines(surf, color, False, pts, 2)
    surf.blit(font.render(title, True, DIM), (x + 6, y + 4))
    surf.blit(font.render(f"{hi:+.1f}", True, DIM), (x + w - 40, y + 4))
    surf.blit(font.render(f"{lo:+.1f}", True, DIM), (x + w - 40, y + h - 18))


def draw_panel(surf, sim, fonts, ui):
    font, big = fonts
    x0 = VIEW_W
    surf.fill((28, 30, 35), pygame.Rect(x0, 0, PANEL_W, H))
    y = 14

    def line(txt, color=TEXT, f=None, dy=20):
        nonlocal y
        surf.blit((f or font).render(txt, True, color), (x0 + 16, y))
        y += dy

    line("Composite CBF - ANYmal 2D sim", TEXT, big, 30)
    line(f"map: {sim.world.name}    t = {sim.t:6.1f} s    x{ui['time_scale']:.2f}"
         + ("   PAUSED" if ui["paused"] else ""), DIM)
    line(f"filter: {'ON' if sim.filter_enabled else 'OFF (bypass)'}", GREEN if sim.filter_enabled else RED, big, 28)

    eps = float(sim.fcfg.get("epsilon", 0.0))
    line(f"speed scale     {ui['speed']:.1f}   (max cmd {ui['speed'] * ui['vx_max']:.1f} m/s)", DIM)
    line(f"cmd   vx {sim.op_cmd[0]:+.2f}  vy {sim.op_cmd[1]:+.2f}  wz {sim.op_cmd[2]:+.2f}", C_CMD)
    line(f"safe  vx {sim.safe_cmd[0]:+.2f}  vy {sim.safe_cmd[1]:+.2f}  wz {sim.safe_cmd[2]:+.2f}", C_SAFE)
    line(f"true  vx {sim.robot.v_true[0]:+.2f}  vy {sim.robot.v_true[1]:+.2f}  wz {sim.robot.v_true[2]:+.2f}", C_TRUE)
    y += 6
    line(f"footprint clearance  {sim.clear:5.2f} m   (min {sim.min_clear:.2f})",
         RED if sim.clear <= 0.05 else TEXT)
    line(f"ctrl pt-obstacle     {sim.center_dist:5.2f} m   (min {sim.min_center:.2f}, eps {eps:.2f})",
         RED if sim.center_dist < eps else TEXT)
    line(f"contacts             {sim.collisions}", RED if sim.collisions else TEXT)
    line(f"status               {status_str(sim.status)}", RED if sim.status else DIM)
    line(f"filter: tau {sim.fcfg.get('tau')}  rho {sim.fcfg.get('rho')}  alpha {sim.fcfg.get('alpha')}  "
         f"eps {eps}", DIM)
    if ui["msg"]:
        line(ui["msg"], EPS)
    y += 8

    hist = np.array(sim.history) if sim.history else np.zeros((0, 8))
    ts = hist[:, 0] if len(hist) else []
    cw, ch = PANEL_W - 32, 105
    for title, idx, rng in (("vx [m/s]  cmd / safe / true", (1, 3, 5), (-1.1, 1.1)),
                            ("vy [m/s]  cmd / safe / true", (2, 4, 6), (-0.8, 0.8))):
        series = [(ts, hist[:, i] if len(hist) else [], c) for i, c in zip(idx, (C_CMD, C_SAFE, C_TRUE))]
        draw_chart(surf, (x0 + 16, y, cw, ch), font, title, series, sim.t, 10.0, rng)
        y += ch + 10
    draw_chart(surf, (x0 + 16, y, cw, ch), font, "footprint clearance [m]",
               [(ts, hist[:, 7] if len(hist) else [], GREEN)], sim.t, 10.0, (-0.1, 2.0))
    y += ch + 14

    for txt in ("W/S Up/Dn fwd   A/D strafe   Q/E Lt/Rt yaw   +/- speed",
                "F filter   R reload yaml   Bksp reset   1-4 maps",
                "C camera   P pause   ,/. time scale   Esc quit",
                "click: add pillar (shift: pole)   right click: remove"):
        line(txt, DIM, dy=18)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", default="playground", choices=MAP_KEYS)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VAL", help="override a filter parameter")
    ap.add_argument("--sim", action="append", default=[], metavar="SECTION.KEY=VAL", help="override a sim parameter")
    ap.add_argument("--screenshot", default=None, help=argparse.SUPPRESS)  # render one frame, save, exit
    ap.add_argument("--demo", default="", help=argparse.SUPPRESS)  # "vx,vy,wz,seconds;..." driven before rendering
    args = ap.parse_args()

    sim = Sim(args.map, filter_overrides=parse_overrides(args.set), sim_overrides=parse_overrides(args.sim))
    for seg in filter(None, args.demo.split(";")):
        vx, vy, wz, secs = map(float, seg.split(","))
        t_end = sim.t + secs
        while sim.t < t_end:
            sim.set_operator_cmd(vx, vy, wz)
            sim.step(0.02)

    pygame.init()
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("Composite CBF - ANYmal 2D sim")
    overlay = pygame.Surface((VIEW_W, H), pygame.SRCALPHA)
    fonts = (pygame.font.SysFont("menlo,dejavusansmono,monospace", 13),
             pygame.font.SysFont("menlo,dejavusansmono,monospace", 17, bold=True))
    clock = pygame.time.Clock()
    view = View()
    ui = {"speed": 1.0, "vx_max": 1.0, "vy_max": 0.6, "wz_max": 0.8, "paused": False, "time_scale": 1.0,
          "msg": "", "msg_t": 0.0}

    def flash(msg):
        ui["msg"], ui["msg_t"] = msg, 3.0

    frames = 0
    while True:
        dt_real = clock.tick(60) / 1000.0
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                pygame.quit()
                return
            if ev.type == pygame.KEYDOWN:
                k = ev.key
                if k == pygame.K_ESCAPE:
                    pygame.quit()
                    return
                elif k == pygame.K_f:
                    sim.filter_enabled = not sim.filter_enabled
                elif k == pygame.K_r:
                    try:
                        sim.reload()
                        flash("configs reloaded")
                    except Exception as e:  # keep running on a bad yaml edit
                        flash(f"reload failed: {e}")
                elif k == pygame.K_BACKSPACE:
                    sim.reset()
                elif pygame.K_1 <= k <= pygame.K_4 and k - pygame.K_1 < len(MAP_KEYS):
                    sim.set_map(MAP_KEYS[k - pygame.K_1])
                elif k == pygame.K_c:
                    view.follow = not view.follow
                elif k in (pygame.K_p, pygame.K_SPACE):
                    ui["paused"] = not ui["paused"]
                elif k in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                    ui["speed"] = min(1.0, round(ui["speed"] + 0.1, 1))
                elif k in (pygame.K_MINUS, pygame.K_KP_MINUS):
                    ui["speed"] = max(0.1, round(ui["speed"] - 0.1, 1))
                elif k == pygame.K_COMMA:
                    ui["time_scale"] = max(0.125, ui["time_scale"] / 2)
                elif k == pygame.K_PERIOD:
                    ui["time_scale"] = min(4.0, ui["time_scale"] * 2)
            if ev.type == pygame.MOUSEBUTTONDOWN and ev.pos[0] < VIEW_W:
                p = view.s2w(*ev.pos)
                if ev.button == 1:
                    r = 0.05 if pygame.key.get_mods() & pygame.KMOD_SHIFT else 0.15
                    sim.world.add_circle(p[0], p[1], r)
                elif ev.button == 3:
                    sim.world.remove_circle_near(p[0], p[1])

        keys = pygame.key.get_pressed()
        fwd = (keys[pygame.K_w] or keys[pygame.K_UP]) - (keys[pygame.K_s] or keys[pygame.K_DOWN])
        lat = keys[pygame.K_a] - keys[pygame.K_d]
        yaw = (keys[pygame.K_q] or keys[pygame.K_LEFT]) - (keys[pygame.K_e] or keys[pygame.K_RIGHT])
        sp = ui["speed"]
        sim.set_operator_cmd(sp * ui["vx_max"] * fwd, sp * ui["vy_max"] * lat, ui["wz_max"] * yaw)

        if not ui["paused"]:
            sim.step(min(dt_real, 0.05) * ui["time_scale"])
        ui["msg_t"] -= dt_real
        if ui["msg_t"] <= 0:
            ui["msg"] = ""

        view.update(sim)
        draw_world(screen, sim, view, overlay)
        draw_panel(screen, sim, fonts, ui)
        pygame.display.flip()

        frames += 1
        if args.screenshot and frames >= 1:
            pygame.image.save(screen, args.screenshot)
            pygame.quit()
            return


if __name__ == "__main__":
    sys.exit(main())

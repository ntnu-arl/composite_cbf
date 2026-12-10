#!/usr/bin/env python3
"""Headless scripted scenarios for checking / tuning the filter.

Examples:
  python sim/bench.py
  python sim/bench.py --set rho=0.5 --set tau=0.25
  python sim/bench.py --sim robot.dead_time=0.15 --sim robot.tau_vx=0.4 --seeds 5
  python sim/bench.py --only door --no-filter
"""

import argparse
import math
import sys

import numpy as np

from simcore import Sim, parse_overrides
from world import World


def wall_x(x=0.0, y0=-6.0, y1=6.0):
    w = World("wall_x")
    w.add_wall(x, y0, x, y1)
    return w


def door(width):
    w = World(f"door_{width}")
    w.add_wall(0.0, -6.0, 0.0, -width / 2)
    w.add_wall(0.0, width / 2, 0.0, 6.0)
    return w


def pole(r, y):
    return pillar(0.0, y, r)


def pillar(x, y, r):
    w = World("pillar")
    w.add_circle(x, y, r)
    return w


def corner():
    w = World("corner")
    w.add_wall(0.0, -6.0, 0.0, 1.0)
    w.add_wall(-6.0, 1.0, 0.0, 1.0)
    return w


def wall_y(y):
    w = World("wall_y")
    w.add_wall(-8.0, y, 8.0, y)
    return w


def const(vx=0.0, vy=0.0, wz=0.0):
    return lambda t: (vx, vy, wz)


def turn_late(vx, t_turn, wz):
    """drive straight, then keep driving while turning left"""
    return lambda t: (vx, 0.0, wz if t >= t_turn else 0.0)


# name, world, start pose, command(t), duration, expectation, pass check (on final sim) or None
#   expectation: "safe"  -> no contact allowed
#                "blind" -> obstacle outside the lidar FoV, contact is expected and reported only
SCENARIOS = [
    ("wall_head_on_0.5", lambda: wall_x(), (-4.0, 0.0, 0.0), const(0.5), 14.0, "safe", None),
    ("wall_head_on_1.0", lambda: wall_x(), (-4.0, 0.0, 0.0), const(1.0), 10.0, "safe", None),
    ("wall_45deg_1.0", lambda: wall_x(), (-4.0, -3.0, math.radians(45)), const(1.0), 10.0, "safe", None),
    ("wall_80deg_graze", lambda: wall_x(), (-1.8, -4.0, math.radians(80)), const(1.0), 10.0, "safe", None),
    ("thin_pole_offset", lambda: pole(0.03, 0.1), (-4.0, 0.0, 0.0), const(1.0), 10.0, "safe", None),
    ("concave_corner", lambda: corner(), (-4.0, -3.0, math.atan2(4.0, 4.0)), const(1.0), 10.0, "safe", None),
    ("door_1.2m_pass", lambda: door(1.2), (-4.0, 0.0, 0.0), const(0.6), 16.0, "safe",
     ("passes the door", lambda s: s.robot.pos[0] > 1.0)),
    ("door_0.8m_block", lambda: door(0.8), (-4.0, 0.0, 0.0), const(0.6), 16.0, "safe",
     ("stays in front of the door", lambda s: s.robot.pos[0] < 0.0)),
    ("strafe_into_wall", lambda: wall_y(1.5), (0.0, -1.5, 0.0), const(0.0, 0.6), 10.0, "safe", None),
    ("turn_into_wall", lambda: wall_y(1.2), (-5.0, 0.0, 0.0), const(0.8, 0.0, 0.4), 10.0, "safe", None),
    ("turn_in_place_wall", lambda: wall_y(0.45), (0.0, 0.0, 0.0), const(0.0, 0.0, 0.8), 8.0, "safe", None),
    ("turn_into_pillar", lambda: pillar(-1.3, 0.8, 0.1), (-3.0, 0.0, 0.0), turn_late(0.5, 2.5, 0.8), 9.0, "safe", None),
    ("backward_into_wall", lambda: wall_x(), (-3.0, 0.0, math.pi), const(-0.5), 10.0, "blind", None),
]


def run(scn, filter_ov, sim_ov, seed, filter_enabled):
    name, mk_world, start, cmd, duration, expect, check = scn
    sim_ov = dict(sim_ov)
    sim_ov["sim.seed"] = seed
    sim = Sim(world=mk_world(), filter_overrides=filter_ov, sim_overrides=sim_ov)
    sim.world.start = start
    sim.reset()
    sim.filter_enabled = filter_enabled
    dt = 1.0 / sim.scfg["sim"]["cmd_rate"]
    while sim.t < duration:
        sim.set_operator_cmd(*cmd(sim.t))
        sim.step(dt)
    ok = sim.collisions == 0 or expect == "blind"
    note = ""
    if check is not None:
        passed = bool(check[1](sim))
        ok = ok and passed
        note = f"{check[0]}: {'yes' if passed else 'NO'}"
    if expect == "blind":
        note = "outside FoV, contact expected" if sim.collisions else "outside FoV"
    return dict(name=name, expect=expect, coll=sim.collisions, clear=sim.min_clear, center=sim.min_center,
                ok=ok, note=note, status=sim.status_latched)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VAL", help="override a filter parameter")
    ap.add_argument("--sim", action="append", default=[], metavar="SECTION.KEY=VAL", help="override a sim parameter")
    ap.add_argument("--only", default=None, help="run only scenarios whose name contains this")
    ap.add_argument("--seeds", type=int, default=1, help="repeat each scenario with N noise seeds, report worst")
    ap.add_argument("--no-filter", action="store_true", help="bypass the filter (baseline)")
    args = ap.parse_args()

    filter_ov, sim_ov = parse_overrides(args.set), parse_overrides(args.sim)
    scns = [s for s in SCENARIOS if args.only is None or args.only in s[0]]
    if not scns:
        sys.exit(f"no scenario matches '{args.only}'")

    if filter_ov or sim_ov:
        print("overrides:", {**filter_ov, **sim_ov})
    hdr = f"{'scenario':<20} {'expect':<6} {'contacts':>8} {'min clear':>10} {'min center':>11}  {'result':<6} note"
    print(hdr)
    print("-" * len(hdr))
    all_ok = True
    for scn in scns:
        res = [run(scn, filter_ov, sim_ov, seed, not args.no_filter) for seed in range(args.seeds)]
        worst = min(res, key=lambda r: (r["ok"], -r["coll"], r["clear"]))
        all_ok &= all(r["ok"] for r in res)
        print(f"{worst['name']:<20} {worst['expect']:<6} {worst['coll']:>8d} {worst['clear']:>9.3f}m "
              f"{worst['center']:>10.3f}m  {'PASS' if worst['ok'] else 'FAIL':<6} {worst['note']}")
    print("-" * len(hdr))
    print("min clear: footprint-to-obstacle distance (<= 0: contact); min center: control point to obstacle "
          "(filter keeps this >= epsilon nominally)")
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()

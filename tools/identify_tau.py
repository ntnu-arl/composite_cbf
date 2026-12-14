#!/usr/bin/env python3
"""Identify ANYmal's velocity tracking (dead time + first-order lag) for composite_cbf's `tau`.

Fits, per axis (vx, vy, wz), the model

    v_dot(t) = clip((u(t - d) - v(t)) / tau_lag, -a_max, a_max)

to the command that reaches locomotion (default /motion_reference/command_twist, after ANYmal's mux, so it
works for joystick and scripted steps alike) and the velocity the CBF sees: the UniPilot MSF odometry,
transformed to `base` exactly like CompositeCbfNode does (v_b = R v_c - w_b x t, TF from the bag).

All signals use the bag's receive time, so the clocks of ANYmal and the UniPilot need not agree, and the
estimator and transport delays the CBF experiences end up in the fitted dead time.

Usage
  # in a ROS 1 container (rosbag + numpy), several split bag files allowed:
  python3 identify_tau.py /data/quail_2026-12-12-*.bag [--start 30 --end 200] [--save /data/tau.npz]
  # anywhere with numpy (and matplotlib for --plot), from the extracted signals:
  python3 identify_tau.py /data/tau.npz --plot /data/tau_fit.png

The CBF model has no dead time. Its `tau` should cover lag + dead time of the slowest translational axis;
the script prints that value, the best pure first-order fit, and values for sim/sim_config.yaml.
"""
import argparse
import math
import sys

import numpy as np

DT = 0.01  # [s] resampling grid


# ----------------------------------------------------------------------------------------------- bag reading
def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def lookup(edges, target, source):
    """T_target_source (R, t) by walking up the parents of `source` until `target`."""
    R, t, frame, seen = np.eye(3), np.zeros(3), source, set()
    while frame != target:
        if frame not in edges or frame in seen:
            return None
        seen.add(frame)
        parent, Rp, tp = edges[frame]  # T_parent_frame
        R, t = Rp @ R, Rp @ t + tp
        frame = parent
    return R, t


def read_bags(paths, a):
    import rosbag  # ROS 1

    edges, cmd, odom, child = {}, [], [], None
    topics = [a.cmd_topic, a.odom_topic, "/tf_static", "/tf"]
    for p in paths:
        with rosbag.Bag(p) as bag:
            for topic, msg, t in bag.read_messages(topics=topics):
                tr = t.to_sec()
                if topic in ("/tf_static", "/tf"):
                    for tf in msg.transforms:
                        q, x = tf.transform.rotation, tf.transform.translation
                        edges[tf.child_frame_id.lstrip("/")] = (
                            tf.header.frame_id.lstrip("/"), quat_to_R(q.x, q.y, q.z, q.w), np.array([x.x, x.y, x.z]))
                elif topic == a.cmd_topic:
                    tw = msg.twist if hasattr(msg, "twist") else msg
                    cmd.append((tr, tw.linear.x, tw.linear.y, tw.angular.z))
                else:
                    child = msg.child_frame_id.lstrip("/")
                    v, w = msg.twist.twist.linear, msg.twist.twist.angular
                    odom.append((tr, v.x, v.y, v.z, w.x, w.y, w.z))
    if not cmd or not odom:
        sys.exit(f"no messages: {len(cmd)} on {a.cmd_topic}, {len(odom)} on {a.odom_topic}")
    cmd, odom = np.array(cmd), np.array(odom)

    if child and child != a.base_frame:
        T = lookup(edges, a.base_frame, child)
        if T is None:
            sys.exit(f"no TF {a.base_frame} <- {child} in the bag (/tf_static from cbf_anymal.launch.py bridged?)")
        R, t = T
        print(f"odometry twist: '{child}' -> '{a.base_frame}', t = {np.round(t, 3)}, "
              f"yaw = {math.degrees(math.atan2(R[1, 0], R[0, 0])):.1f} deg")
        v, w = odom[:, 1:4] @ R.T, odom[:, 4:7] @ R.T
        v = v - np.cross(w, t)  # CompositeCbfNode::odometryCb
        odom = np.c_[odom[:, 0], v[:, 0], v[:, 1], w[:, 2]]
    else:
        odom = odom[:, [0, 1, 2, 6]]
    return cmd, odom


# ------------------------------------------------------------------------------------------------- resampling
def resample(cmd, odom, a):
    t0 = max(cmd[0, 0], odom[0, 0])
    t1 = min(cmd[-1, 0], odom[-1, 0])
    if a.start is not None:
        t0 = max(t0, cmd[0, 0] + a.start)
    if a.end is not None:
        t1 = min(t1, cmd[0, 0] + a.end)
    tg = np.arange(t0, t1, DT)
    if len(tg) < 100:
        sys.exit("less than 1 s of overlapping command and odometry")
    # command: zero-order hold of the last message; odometry: linear interpolation
    ic = np.searchsorted(cmd[:, 0], tg, side="right") - 1
    u = cmd[ic, 1:4]
    v = np.stack([np.interp(tg, odom[:, 0], odom[:, k]) for k in (1, 2, 3)], 1)
    # valid where the last command is fresh and odometry has no gap
    cmd_age = tg - cmd[ic, 0]
    io = np.searchsorted(odom[:, 0], tg)
    io = np.clip(io, 1, len(odom) - 1)
    odom_gap = odom[io, 0] - odom[io - 1, 0]
    valid = (cmd_age < a.cmd_gap) & (odom_gap < a.odom_gap)
    return tg - tg[0], u, v, valid, tg[0]


def segments(valid, min_len):
    """[start, end) index ranges of consecutive valid samples, at least min_len long."""
    edges = np.flatnonzero(np.diff(np.r_[0, valid.astype(int), 0]))
    return [(s, e) for s, e in zip(edges[::2], edges[1::2]) if e - s >= min_len]


# ----------------------------------------------------------------------------------------------------- fitting
def delayed(u, s, e, delays):
    """u(t - d) on segment [s, e) for every delay: [n_delay, e - s], held at the segment start."""
    idx = np.arange(s, e)[None, :] - delays[:, None]
    return u[np.maximum(idx, s)]


def simulate(u, v, segs, delays, taus, amax, masks):
    """Simulate every (delay, tau, a_max) on all segments, accumulate the squared error under each mask.
    Returns [n_mask, n_delay, n_tau, n_amax] sums."""
    inv_tau = (1.0 / taus)[None, :, None]
    am = amax[None, None, :]
    sse = np.zeros((len(masks), len(delays), len(taus), len(amax)))
    for s, e in segs:
        ud = delayed(u, s, e, delays)[:, None, None, :]
        x = np.full((len(delays), len(taus), len(amax)), v[s])
        for k in range(s, e):
            for m, mask in enumerate(masks):
                if mask[k]:
                    sse[m] += (x - v[k]) ** 2
            x = x + DT * np.clip((ud[..., k - s] - x) * inv_tau, -am, am)
    return sse


def simulate_one(u, v, segs, d, tau, amax):
    out = np.full(len(u), np.nan)
    for s, e in segs:
        ud = delayed(u, s, e, np.array([d]))[0]
        x = v[s]
        for k in range(s, e):
            out[k] = x
            x = x + DT * min(max((ud[k - s] - x) / tau, -amax), amax)
    return out


def fit_axis(name, u, v, segs, a, scale):
    delays = np.arange(0, int(round(a.max_delay / DT)) + 1)
    taus = np.geomspace(0.04, 1.5, 60)
    amax = np.array([np.inf, 6.0, 4.0, 3.0, 2.5, 2.0, 1.5, 1.2, 1.0, 0.8, 0.6]) * scale
    in_seg = np.zeros(len(u), bool)
    for s, e in segs:
        in_seg[s + int(0.3 / DT):e] = True  # skip the initial transient of each segment
    # informative samples: something moves or is commanded (long standstills only dilute the cost),
    # dilated by 1 s so that the start and the end of every motion are included
    act = in_seg & ((np.abs(u) > 0.03 * scale) | (np.abs(v) > 0.05 * scale))
    act = (np.convolve(act.astype(float), np.ones(int(1.0 / DT) * 2 + 1), "same") > 0) & in_seg
    brake = act & (np.abs(v) > 0.08 * scale) & ((u * v < 0) | (np.abs(u) < np.abs(v) - 0.05 * scale))
    accel = act & (np.abs(u) > np.abs(v) + 0.05 * scale) & (u * v >= 0)
    res = {"name": name, "n": act.sum() * DT, "act": act}
    if act.sum() * DT < 3.0:
        res["skip"] = f"only {act.sum() * DT:.1f} s of motion"
        return res
    sse = simulate(u, v, segs, delays, taus, amax, [act, brake, accel])
    rms = np.sqrt(sse[0] / act.sum())
    i, j, k = np.unravel_index(np.argmin(rms), rms.shape)
    res.update(d=delays[i] * DT, tau=taus[j], amax=amax[k], rms=rms[i, j, k],
               r2=1.0 - rms[i, j, k] ** 2 / np.var(v[act]))
    res["vhat"] = simulate_one(u, v, segs, delays[i], taus[j], amax[k])
    # pure first-order, no dead time, no saturation: the CBF's own model
    j0 = np.argmin(rms[0, :, 0])
    res.update(tau0=taus[j0], rms0=rms[0, j0, 0])
    # braking vs. accelerating samples
    for m, (key, mask) in enumerate((("brake", brake), ("accel", accel)), start=1):
        if mask.sum() * DT < 1.0:
            continue
        i2, j2, k2 = np.unravel_index(np.argmin(sse[m]), sse[m].shape)
        res[key] = (delays[i2] * DT, taus[j2], amax[k2], mask.sum() * DT)
    return res


def accel_error(u, v, act, tau, max_acc):
    """|measured acceleration - CBF model acceleration| for the robust term rho."""
    k = int(0.1 / DT) | 1  # 0.1 s moving average before differentiating
    vs = np.convolve(v, np.ones(k) / k, "same")
    acc = np.gradient(vs, DT)
    model = np.clip((u - v) / tau, -max_acc, max_acc)
    return np.abs(acc - model)[act]


# --------------------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+", help="ROS 1 bag file(s), or one .npz from --save")
    ap.add_argument("--cmd-topic", default="/motion_reference/command_twist",
                    help="command reaching locomotion (TwistStamped or Twist)")
    ap.add_argument("--odom-topic", default="/msf_core/odometry_50hz", help="nav_msgs/Odometry, body-frame twist")
    ap.add_argument("--base-frame", default="base")
    ap.add_argument("--start", type=float, default=None, help="[s] after the first command")
    ap.add_argument("--end", type=float, default=None, help="[s] after the first command")
    ap.add_argument("--cmd-gap", type=float, default=0.25, help="[s] older commands end a segment")
    ap.add_argument("--odom-gap", type=float, default=0.1, help="[s] odometry gaps end a segment")
    ap.add_argument("--max-delay", type=float, default=0.4, help="[s] largest dead time searched")
    ap.add_argument("--max-acc-xy", type=float, default=2.0, help="CBF max_acc_xy, for the rho estimate")
    ap.add_argument("--save", help="write the resampled signals to this .npz")
    ap.add_argument("--plot", help="write a plot to this .png (needs matplotlib)")
    a = ap.parse_args()

    if len(a.inputs) == 1 and a.inputs[0].endswith(".npz"):
        z = np.load(a.inputs[0])
        t, u, v, valid, t0 = z["t"], z["u"], z["v"], z["valid"], float(z["t0"])
    else:
        cmd, odom = read_bags(a.inputs, a)
        print(f"{len(cmd)} commands on {a.cmd_topic}, {len(odom)} odometry messages on {a.odom_topic}")
        t, u, v, valid, t0 = resample(cmd, odom, a)
        if a.save:
            np.savez_compressed(a.save, t=t, u=u, v=v, valid=valid, t0=t0)
            print(f"saved {a.save}")

    segs = segments(valid, int(1.0 / DT))
    print(f"{len(t) * DT:.0f} s resampled, {sum(e - s for s, e in segs) * DT:.0f} s in {len(segs)} valid segment(s)")
    if not segs:
        sys.exit("no valid segment: check that commands are published continuously (cmd_gap) during the motion")

    results = []
    for ax, (name, unit, scale) in enumerate((("vx", "m/s", 1.0), ("vy", "m/s", 1.0), ("wz", "rad/s", 1.0))):
        r = fit_axis(name, u[:, ax], v[:, ax], segs, a, scale)
        results.append(r)
        if "skip" in r:
            print(f"\n{name}: skipped, {r['skip']}")
            continue
        print(f"\n{name} ({r['n']:.0f} s of motion)")
        am = "none" if math.isinf(r["amax"]) else f"{r['amax']:.1f} {unit}/s"
        print(f"  dead time + lag:  d = {r['d']:.2f} s, tau_lag = {r['tau']:.2f} s, a_max = {am}, "
              f"rms = {r['rms']:.3f} {unit}, R^2 = {r['r2']:.3f}")
        print(f"  first order only: tau = {r['tau0']:.2f} s, rms = {r['rms0']:.3f} {unit}")
        for key in ("accel", "brake"):
            if key in r:
                d, tau, amx, n = r[key]
                am = "none" if math.isinf(amx) else f"{amx:.1f}"
                print(f"  {key:<6} only:      d = {d:.2f} s, tau_lag = {tau:.2f} s, a_max = {am} ({n:.1f} s)")

    lin = [r for r in results[:2] if "skip" not in r]
    if lin:
        tau_cbf = max(r["d"] + r["tau"] for r in lin)
        tau_brake = max((r["brake"][0] + r["brake"][1]) for r in lin if "brake" in r) if any("brake" in r for r in lin) else None
        print("\ncomposite_cbf config/anymal.yaml")
        print(f"  tau: {tau_cbf:.2f}   # slowest translational axis, dead time + lag"
              + (f" (braking only: {tau_brake:.2f})" if tau_brake else ""))
        fo = ", ".join("%s %.2f" % (r["name"], r["tau0"]) for r in lin)
        print(f"  (pure first-order fits: {fo}; they underestimate the delay at the start of a step)")
        e = np.concatenate([accel_error(u[:, i], v[:, i], results[i]["act"], tau_cbf, a.max_acc_xy)
                            for i, r in enumerate(results[:2]) if "skip" not in r])
        print(f"  rho: |measured - model acceleration| median {np.median(e):.2f}, p90 {np.percentile(e, 90):.2f}, "
              f"p95 {np.percentile(e, 95):.2f} m/s^2 (rho is a bound on this; peaks come from the dead time at steps)")
        print("sim/sim_config.yaml robot:")
        print(f"  dead_time: {np.mean([r['d'] for r in lin]):.2f}")
        for r in lin:
            print(f"  tau_{r['name']}: {r['tau']:.2f}")
        if "skip" not in results[2]:
            print(f"  tau_wz: {results[2]['tau']:.2f}")
        fin = [r["amax"] for r in lin if not math.isinf(r["amax"])]
        print(f"  max_acc: {min(fin):.1f}" if fin else "  max_acc: (no saturation found, keep)")
        resid = np.concatenate([(r["vhat"] - v[:, i])[r["act"]] for i, r in enumerate(results[:2]) if "skip" not in r])
        print(f"  track_err_std: {np.nanstd(resid):.2f}   # upper bound: includes gait ripple and odometry noise")

    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(3, 1, figsize=(14, 9), sharex=True)
        for i, (r, lab) in enumerate(zip(results, ("vx [m/s]", "vy [m/s]", "wz [rad/s]"))):
            axs[i].plot(t, u[:, i], "C0", lw=1, label="command")
            axs[i].plot(t, v[:, i], "C1", lw=1, label="odometry in base")
            if "skip" not in r:
                axs[i].plot(t, r["vhat"], "C2", lw=1, label=f"model d={r['d']:.2f} tau={r['tau']:.2f}")
            axs[i].fill_between(t, axs[i].get_ylim()[0], axs[i].get_ylim()[1], where=~valid, color="0.85", lw=0)
            axs[i].set_ylabel(lab)
            axs[i].legend(loc="upper right", fontsize=8)
            axs[i].grid(alpha=0.3)
        axs[-1].set_xlabel("t [s] (grey: invalid, not fitted)")
        fig.tight_layout()
        fig.savefig(a.plot, dpi=110)
        print(f"plot: {a.plot}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Evaluation of one simulation run recorded following team3_docs/sim_protocol.md.

Usage (inside the container, workspace sourced):
    python3 analysis/eval_run.py analysis/bags/mintime_sim_01 [--vehicle svea_a] [--fc 1.0] [--laps 5]

Prints the metrics of the first --laps complete laps and saves <bag>_report.png.
"""
import argparse
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from my_examples.path_utils import fillet_path

# ---- scenario constants: must match team3_docs/sim_protocol.md ----
POINTS = [-2.3, -7.1, 10.5, 11.7, 5.7, 15.0, -7.3, -4.3]
FILLET_RADIUS = 1.5
LIGHTS = {'light_a': (1.97, -0.83), 'light_b': (6.23, 5.43)}   # stop line positions [m]
START_XY = (-2.31, -6.49)                                       # start pose = lap line [m]
MAX_SPEED_0 = 1.7                                               # [m/s] ActuationInterface, low gear
LIGHT_COLORS = {'Rd': 'red', 'YG': 'orange', 'Gr': 'green', 'YR': 'gold'}

trapz = getattr(np, 'trapezoid', None) or np.trapz              # name differs between numpy versions


def read_bag(path, vehicle):
    """Return odometry (t, x, y, v), speed command [[t, v]] and light states {name: (times, states)}."""
    try:
        from mavros_msgs.msg import ManualControl
    except ImportError:
        ManualControl = None
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    odom_topic = f'/{vehicle}/odometry/local'
    cmd_topic = f'/{vehicle}/mavros/manual_control/send'
    odom, cmd = [], []
    lights = {name: ([], []) for name in LIGHTS}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == odom_topic:
            m = deserialize_message(data, Odometry)
            odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                         m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))
        elif topic == cmd_topic and ManualControl is not None:
            m = deserialize_message(data, ManualControl)
            percent = (500.0 - m.z) / 5.0          # inverse of ActuationInterface: z = 500 - 5 * percent
            cmd.append((stamp * 1e-9, percent / 100.0 * MAX_SPEED_0))
        else:
            for name in LIGHTS:
                if topic == f'/{name}/state':
                    lights[name][0].append(stamp * 1e-9)       # bag time [s]
                    lights[name][1].append(deserialize_message(data, String).data)
    odom = np.array(odom)
    cmd = np.array(cmd) if cmd else np.empty((0, 2))
    return odom[:, 0], odom[:, 1], odom[:, 2], odom[:, 3], cmd, lights


def estimate_acc(t, v, fc, min_dt=0.005, max_dt=0.5):
    """Same causal filter as the acc_estimator node: low-pass of dv/dt."""
    tau = 1.0 / (2.0 * math.pi * fc)
    tk, vk, ak = [], [], []
    t_prev = v_prev = None
    acc_f = 0.0
    for ti, vi in zip(t, v):
        if t_prev is None or ti - t_prev > max_dt:
            t_prev, v_prev, acc_f = ti, vi, 0.0
            continue
        dt = ti - t_prev
        if dt < min_dt:
            continue
        acc_f += dt / (tau + dt) * ((vi - v_prev) / dt - acc_f)
        t_prev, v_prev = ti, vi
        tk.append(ti); vk.append(vi); ak.append(acc_f)
    return np.array(tk), np.array(vk), np.array(ak)


def crossings_of(P, s, total, s_car, t, px, py):
    """Times at which the car passes, moving forward, the path point closest to (px, py)."""
    j = np.argmin(np.hypot(P[:, 0] - px, P[:, 1] - py))
    rel = (s_car - s[j] + total / 2) % total - total / 2      # < 0 before the point, >= 0 after
    return [t[k] for k in range(1, len(rel)) if rel[k - 1] < 0 <= rel[k] and abs(rel[k]) < 2.0]


def light_state_at(lights, name, tc):
    times, states = lights[name]
    i = np.searchsorted(times, tc, side='right') - 1
    return states[i] if i >= 0 else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--vehicle', default='svea_a')
    ap.add_argument('--fc', type=float, default=1.0)
    ap.add_argument('--laps', type=int, default=5)
    args = ap.parse_args()

    t, x, y, v, cmd, lights = read_bag(args.bag, args.vehicle)
    ta, va, aa = estimate_acc(t, v, args.fc)

    # ---- position along the closed path (arc length) ----
    P = fillet_path(np.array(POINTS).reshape(-1, 2).tolist(), FILLET_RADIUS)
    seg = np.hypot(*np.diff(P, axis=0, append=P[:1]).T)
    s = np.concatenate(([0.0], np.cumsum(seg)))[:-1]
    total = seg.sum()
    near = np.argmin(np.hypot(P[None, :, 0] - x[:, None], P[None, :, 1] - y[:, None]), axis=1)
    s_car = s[near]

    # ---- laps: first lap starts at the first motion, then every pass on the start line ----
    t0 = t[np.argmax(v > 0.1)]
    passes = [tm for tm in crossings_of(P, s, total, s_car, t, *START_XY) if tm > t0 + 5.0]
    marks = [t0] + passes
    n_laps = min(args.laps, len(marks) - 1)
    if n_laps < 1:                                            # e.g. real car runs: analyse the whole recording
        print("no complete lap in this bag: analysing the whole recording")
        n_laps = 0
        lap_times = np.array([])
        t1 = t[-1]
    else:
        lap_times = np.diff(marks[:n_laps + 1])
        t1 = marks[n_laps]                                    # end of the analysed window

    # ---- metrics on the window [t0, t1] ----
    wa = (ta >= t0) & (ta <= t1)
    int_a2 = trapz(aa[wa] ** 2, ta[wa])
    max_a = np.abs(aa[wa]).max()

    stops, was_moving = 0, False                              # speed > 0.3 and later < 0.05
    stop_times = []
    for ti, vi in zip(ta[wa], va[wa]):
        if vi > 0.3:
            was_moving = True
        elif vi < 0.05 and was_moving:
            stops += 1
            stop_times.append(ti)
            was_moving = False

    # ---- stop distance: distance to the nearest stop line when the car stops (> 0: before the line) ----
    light_s = {name: s[np.argmin(np.hypot(P[:, 0] - lx, P[:, 1] - ly))] for name, (lx, ly) in LIGHTS.items()}
    stop_dist = []
    for ts in stop_times:
        s_c = s_car[min(np.searchsorted(t, ts), len(t) - 1)]
        dist = {name: -((s_c - sl + total / 2) % total - total / 2) for name, sl in light_s.items()}
        name = min(dist, key=lambda n: abs(dist[n]))
        if abs(dist[name]) <= 3.0:                            # ignore stops far from any light
            stop_dist.append((ts, name, dist[name]))

    crossings = []
    for name, (lx, ly) in LIGHTS.items():
        for tc in crossings_of(P, s, total, s_car, t, lx, ly):
            if t0 <= tc <= t1:
                crossings.append((tc, name, light_state_at(lights, name, tc)))
    crossings.sort()
    violations = [c for c in crossings if c[2] in ('Rd', 'YG')]

    print(f"complete laps in bag: {len(marks) - 1}   analysed: {n_laps}   path length: {total:.1f} m")
    if n_laps:
        print("lap times [s]: " + "  ".join(f"{lt:.1f}" for lt in lap_times)
              + f"   mean {lap_times.mean():.1f} +- {lap_times.std():.1f}")
    per_lap = f", {int_a2 / n_laps:.2f} per lap" if n_laps else f" over {t1 - t0:.0f} s"
    print(f"int(a^2) dt: {int_a2:.2f} total{per_lap}   "
          f"max|a|: {max_a:.2f} m/s^2   stops: {stops}")
    print(f"stop line crossings: {len(crossings)}   on red/YG: {len(violations)}")
    for tc, name, st in violations:
        print(f"   VIOLATION t={tc - t0:6.1f} s  {name}  state={st}")
    if stop_dist:
        dd = np.array([d for _, _, d in stop_dist])
        print(f"stop distance to line [m]: mean {dd.mean():.2f} +- {dd.std():.2f}   "
              f"min {dd.min():.2f}   max {dd.max():.2f}   ({len(dd)} stops, > 0 = before the line)")
        for ts, name, d in stop_dist:
            print(f"   t={ts - t0:6.1f} s  {name}  {d:+.2f} m")
    if cmd.size == 0:
        print("note: no speed command in the bag (topic manual_control/send missing)")

    # ---- plot (skipped if matplotlib is missing) ----
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not available: no plot")
        return
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, sharex=True, figsize=(11, 7),
                                        gridspec_kw={'height_ratios': [3, 3, 1]})
    ax1.plot(t - t0, v, lw=0.6, alpha=0.6, label='speed (measured)')
    if cmd.size:
        ax1.plot(cmd[:, 0] - t0, cmd[:, 1], lw=1.0, label='speed command')
    ax2.plot(ta - t0, aa, lw=1.0, label=f'acceleration (fc={args.fc} Hz)')
    for row, name in enumerate(LIGHTS):                       # light phases as coloured bars
        tl, sl = lights[name]
        start = 0
        for k in range(1, len(tl) + 1):
            if k == len(tl) or sl[k] != sl[start]:
                end = tl[k] if k < len(tl) else tl[-1]
                ax3.broken_barh([(tl[start] - t0, end - tl[start])], (row - 0.4, 0.8),
                                color=LIGHT_COLORS.get(sl[start], 'grey'))
                start = k
    for tm in marks[:n_laps + 1]:                             # lap marks
        for ax in (ax1, ax2, ax3):
            ax.axvline(tm - t0, color='black', ls=':', lw=0.8)
    for tc, name, st in violations:
        for ax in (ax1, ax2):
            ax.axvline(tc - t0, color='red', ls='--', lw=1.0)
    ax1.set_ylabel('v [m/s]'); ax2.set_ylabel('a [m/s^2]'); ax3.set_xlabel('t [s]')
    ax3.set_yticks(range(len(LIGHTS))); ax3.set_yticklabels(list(LIGHTS))
    ax3.set_xlim(-2, t1 - t0 + 2)
    ax1.legend(loc='upper right'); ax2.legend(loc='upper right')
    ax1.grid(alpha=0.3); ax2.grid(alpha=0.3)
    out = args.bag.rstrip('/') + '_report.png'
    fig.savefig(out, dpi=120, bbox_inches='tight')
    print(f"saved {out}")


if __name__ == '__main__':
    main()

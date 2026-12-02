#!/usr/bin/env python3
"""Ring road with car following: speed of every car over time, to see the waves.

    python3 ring_waves.py bags/ring_follow_01 [--out fig.png]

Reads /svea_*/odometry/local, /svea_*/idm/gap, /svea_*/idm/speed_cap and
/svea_*/v2v_link_monitor/link_ok (recorded by ring_test.sh). Prints, per car,
the minimum speed after the disturbance and when it happens (the wave travels
backwards: svea_c -> svea_d -> ...), the link losses, and draws
  top:    speed of every car vs time (disturbance shaded)
  bottom: IDM gap (bumper to bumper) of every car
"""
import argparse
import os
import re
from collections import defaultdict

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    data = defaultdict(list)
    while r.has_next():
        topic, raw, t = r.read_next()
        match = re.match(r'/(svea_\w)/(.*)', topic)
        if match is None:                     # e.g. /mpc/* (ring_mpc_node.py)
            continue
        m = deserialize_message(raw, get_message(types[topic]))
        car, kind = match.groups()
        t = t * 1e-9
        if kind == 'odometry/local':
            data[(car, 'v')].append((t, m.twist.twist.linear.x))
        elif kind == 'idm/gap':
            data[(car, 'gap')].append((t, m.data))
        elif kind == 'idm/speed_cap':
            data[(car, 'cap')].append((t, m.data))
        elif kind.endswith('link_ok'):
            data[(car, 'link')].append((t, float(m.data)))
    return {k: np.array(v) for k, v in data.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    d = read(a.bag)
    cars = sorted({k[0] for k in d})
    t0 = min(v[0, 0] for v in d.values())
    # disturbance: intervals where a car had a speed cap (set_speed)
    dist = []
    for (c, k), v in d.items():
        if k != 'cap':
            continue
        on = v[:, 1] >= 0
        for i in np.where(np.diff(on.astype(int)) == 1)[0]:
            j = i + 1 + np.argmax(~on[i + 1:]) if np.any(~on[i + 1:]) else len(v) - 1
            dist.append((c, v[i + 1, 0] - t0, v[j, 0] - t0, v[i + 1, 1]))
    dist.sort(key=lambda x: x[1])
    t_dist = dist[0][1] if dist else None

    print(f"cars: {', '.join(cars)}")
    for c, ta, tb, cap in dist:
        print(f"disturbance: {c} capped at {cap:.2f} m/s from t = {ta:.1f} to {tb:.1f} s")
    print(f"\n{'car':8s} {'v before':>9s} {'v min':>7s} {'t min':>7s} {'gap min':>8s} {'link lost':>10s}")
    for c in cars:
        v = d[(c, 'v')]
        t = v[:, 0] - t0
        before = v[(t > (t_dist or 30) - 10) & (t < (t_dist or 30)), 1]
        after = (t > (t_dist or 0)) & (t < (t_dist or 0) + 30)
        i = np.argmin(np.where(after, v[:, 1], np.inf))
        gap = d.get((c, 'gap'))
        gmin = gap[(gap[:, 0] - t0 > (t_dist or 0)) & (gap[:, 1] >= 0), 1].min() if gap is not None and len(gap) else np.nan
        link = d.get((c, 'link'))
        lost = 0 if link is None else int(np.sum(np.diff(link[:, 1]) < 0))
        print(f"{c:8s} {np.mean(before) if len(before) else np.nan:9.2f} {v[i, 1]:7.2f} {t[i]:7.1f} "
              f"{gmin:8.2f} {lost:10d}")

    fig, axs = plt.subplots(2, 1, figsize=(12, 7.5), sharex=True)
    cmap = plt.get_cmap('viridis')
    for k, c in enumerate(cars):
        col = cmap(k / max(1, len(cars) - 1))
        v = d[(c, 'v')]
        axs[0].plot(v[:, 0] - t0, v[:, 1], color=col, lw=1.4, label=c)
        g = d.get((c, 'gap'))
        if g is not None:
            m = g[:, 1] >= 0
            axs[1].plot(g[m, 0] - t0, g[m, 1], color=col, lw=1.4, label=c)
    for c, ta, tb, cap in dist:
        for ax in axs:
            ax.axvspan(ta, tb, color='#eb6834', alpha=0.15, lw=0)
        axs[0].annotate(f'{c} capped at {cap:.1f} m/s', (ta, 0.02), color='#52514e', fontsize=9)
    axs[0].set_ylabel('speed [m/s]'); axs[0].grid(alpha=.3); axs[0].legend(ncol=len(cars), fontsize=8, loc='lower left')
    axs[1].set_ylabel('IDM gap, bumper to bumper [m]'); axs[1].set_xlabel('time [s]'); axs[1].grid(alpha=.3)
    axs[0].set_title(f'Ring road, {len(cars)} cars, IDM car following: {os.path.basename(a.bag.rstrip("/"))}')
    fig.tight_layout()
    out = a.out or os.path.join(a.bag.rstrip('/') + '.png')
    fig.savefig(out, dpi=130)
    print('\nfigure:', out)


if __name__ == '__main__':
    main()

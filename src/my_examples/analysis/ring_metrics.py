#!/usr/bin/env python3
"""Ring road (ghost jam): key metrics and figures from the bags of ring_test.sh.

    python3 ring_metrics.py bags/ring_jam_r1 bags/ring_jam_r2 ...   [--out DIR]
    python3 ring_metrics.py --spacetime "a=1.0, T=1.5 s:bags/ring_a10_T15" "a=0.5, T=1.0 s:bags/ring_jam_r1"

Metrics, per bag, in two windows fixed with respect to the disturbance (start of the
speed cap of the disturbed car, from /svea_*/idm/speed_cap):
    before   the 15 s before the disturbance (uniform flow)
    after    from 20 s after the disturbance to the end of the bag (record >= 150 s)

    speed      mean speed of all cars [m/s]
    flow       cars passing a fixed point per minute (laps of all cars / time)
    stopped    share of time the cars are stopped (v < 0.05 m/s) [%]
    a2         comfort / energy proxy: integral of a^2 per car per minute [(m/s^2)^2 s / min]
               (a from the speed on a 0.1 s grid, 0.5 s moving average)
    min_gap    smallest bumper-to-bumper gap [m]
    recovery   time from the disturbance until all cars drive within +-0.05 m/s of each other
               for 10 s; 'never' if it does not happen before the end of the bag

Figures: --bars: before vs after, flow / time stopped / a^2 (mean and min-max of the bags).
--string: string stability, speed drop of each car in chain order (bars).
--speeds: speed of every car vs time, one panel per run (easiest to read).
--spacetime: space-time diagram, one panel per run: position along the ring vs
time, one line per car, darker = slower. The jam is a dark band moving backwards.

Reads the bags with `mcap` + `mcap-ros2-support` (pip) or, in the container, rosbag2_py.
"""
import argparse
import glob
import json
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap, PowerNorm

CX, CY, R = 1.2, 3.0, 2.5          # ring of floor2.launch.py
L = 2 * np.pi * R

# light chart surface, same palette as the other team3 figures
BLUE, ORANGE = '#2a78d6', '#eb6834'
INK, INK2, MUTED, GRID, AXIS, SURF = '#0b0b0b', '#52514e', '#898781', '#e1e0d9', '#c3c2b7', '#fcfcfb'
# speed: one blue ramp, light = fast, dark = stopped (the jam stands out)
SPEED_CMAP = LinearSegmentedColormap.from_list(
    'speed', ['#0d366b', '#184f95', '#256abf', '#3987e5', '#86b6ef', '#cde2fb'])
plt.rcParams.update({
    'figure.facecolor': SURF, 'axes.facecolor': SURF, 'savefig.facecolor': SURF,
    'axes.edgecolor': AXIS, 'axes.labelcolor': INK2, 'xtick.color': MUTED, 'ytick.color': MUTED,
    'axes.grid': False, 'axes.spines.top': False, 'axes.spines.right': False, 'font.size': 12,
    'axes.titlesize': 13, 'axes.titleweight': 'bold', 'axes.titlecolor': INK,
    'legend.frameon': False, 'legend.labelcolor': INK2,
})


# ----------------------------------------------------------------------------- reading
def read_bag(path):
    """{car: {'t','x','y','v'}, ...}, gaps {car: (t, gap)}, caps {car: (t, cap)}; times from bag start."""
    od, gap, cap = {}, {}, {}

    def add(topic, t, msg):
        car = topic.split('/')[1]
        if topic.endswith('odometry/local'):
            p = msg.pose.pose.position
            od.setdefault(car, []).append((t, p.x, p.y, msg.twist.twist.linear.x))
        elif topic.endswith('idm/gap'):
            gap.setdefault(car, []).append((t, msg.data))
        elif topic.endswith('idm/speed_cap'):
            cap.setdefault(car, []).append((t, msg.data))

    try:
        from mcap_ros2.reader import read_ros2_messages
        for m in read_ros2_messages(glob.glob(os.path.join(path, '*.mcap'))[0]):
            add(m.channel.topic, m.log_time_ns * 1e-9, m.ros_msg)
    except ImportError:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        while r.has_next():
            topic, raw, t = r.read_next()
            add(topic, t * 1e-9, deserialize_message(raw, get_message(types[topic])))

    t0 = min(v[0][0] for v in od.values())
    cars = {}
    for c, rows in od.items():
        a = np.array(rows)
        cars[c] = dict(t=a[:, 0] - t0, x=a[:, 1], y=a[:, 2], v=a[:, 3])
    gaps = {c: np.array(v) - [t0, 0] for c, v in gap.items()}
    caps = {c: np.array(v) - [t0, 0] for c, v in cap.items()}
    return cars, gaps, caps


def disturbance(caps):
    """(car, t_start, t_end, speed) of the first speed cap."""
    for c, v in sorted(caps.items()):
        on = v[:, 1] >= 0
        if on.any():
            i = int(np.argmax(on))
            j = i + int(np.argmax(~on[i:])) if (~on[i:]).any() else len(v) - 1
            return c, v[i, 0], v[j, 0], v[i, 1]
    raise ValueError('no disturbance (idm/speed_cap) in the bag')


def arc(car):
    """Position along the ring [m], in the driving direction (ccw), 0..L."""
    return (np.arctan2(car['y'] - CY, car['x'] - CX) % (2 * np.pi)) * R


# ----------------------------------------------------------------------------- metrics
def window_metrics(cars, gaps, a, b):
    vs, stop, a2, laps, gmin = [], [], [], [], []
    for c, d in cars.items():
        m = (d['t'] > a) & (d['t'] < b)
        t, v = d['t'][m], d['v'][m]
        tg = np.arange(t[0], t[-1], 0.1)
        vf = np.convolve(np.interp(tg, t, v), np.ones(5) / 5, mode='same')
        acc = np.gradient(vf, 0.1)[5:-5]
        vs.append(v.mean())
        stop.append(np.mean(v < 0.05))
        a2.append(np.sum(acc ** 2) * 0.1 / (tg[-1] - tg[0]) * 60)
        ang = np.unwrap(np.arctan2(d['y'][m] - CY, d['x'][m] - CX))
        laps.append((ang[-1] - ang[0]) / (2 * np.pi))
        g = gaps[c]
        gm = (g[:, 0] > a) & (g[:, 0] < b) & (g[:, 1] >= 0)
        gmin.append(g[gm, 1].min())
    return dict(speed=float(np.mean(vs)), flow=float(sum(laps) / (b - a) * 60),
                stopped=float(100 * np.mean(stop)), a2=float(np.mean(a2)), min_gap=float(min(gmin)))


def recovery_time(cars, td, hold=10.0, tol=0.05):
    tg = np.arange(td, min(d['t'][-1] for d in cars.values()), 0.1)
    V = np.array([np.interp(tg, d['t'], d['v']) for d in cars.values()])
    ok = (V.max(axis=0) - V.min(axis=0)) < 2 * tol
    n = int(hold / 0.1)
    run = 0
    for k, flag in enumerate(ok):
        run = run + 1 if flag else 0
        if run >= n and tg[k - n + 1] > td + 5:      # after the disturbed car is back
            return float(tg[k - n + 1] - td)
    return None


def metrics(path):
    cars, gaps, caps = read_bag(path)
    car, td, te, cap = disturbance(caps)
    t_end = min(d['t'][-1] for d in cars.values())
    return dict(bag=os.path.basename(path.rstrip('/')), disturbed=car, cap=float(cap),
                duration=float(te - td), recorded_after=float(t_end - td),
                before=window_metrics(cars, gaps, td - 15, td),
                after=window_metrics(cars, gaps, td + 20, t_end - 1),
                recovery=recovery_time(cars, td))


# ----------------------------------------------------------------------------- figures
def spacetime(runs, out, t_before=10.0, t_after=120.0, vmax=1.0):
    fig, axs = plt.subplots(1, len(runs), figsize=(6.2 * len(runs), 4.6), sharey=True, squeeze=False)
    # colour = speed relative to the uniform flow before the slowdown (1 = normal, 0 = stopped):
    # the runs have different normal speeds. gamma > 1: any clear slowdown is already dark.
    norm = PowerNorm(2.0, 0.0, vmax)
    for ax, (title, path) in zip(axs[0], runs):
        cars, _, caps = read_bag(path)
        car, td, te, cap = disturbance(caps)
        v_ref = np.mean([d['v'][(d['t'] > td - 15) & (d['t'] < td)].mean() for d in cars.values()])
        for c, d in cars.items():
            m = (d['t'] > td - t_before) & (d['t'] < td + t_after)
            t, s, v = d['t'][m] - td, arc(d)[m], np.clip(d['v'][m] / v_ref, 0, vmax)
            pts = np.stack([t, s], axis=1)
            seg = np.stack([pts[:-1], pts[1:]], axis=1)
            keep = np.abs(np.diff(s)) < L / 2                 # no line across the wrap
            lc = LineCollection(seg[keep], cmap=SPEED_CMAP, norm=norm, linewidths=2.4, capstyle='round')
            lc.set_array(0.5 * (v[:-1] + v[1:])[keep])
            ax.add_collection(lc)
        ax.axvspan(0, te - td, color=ORANGE, alpha=0.18, lw=0)
        ax.annotate(f'{car} slowed {te - td:.0f} s', (0, L), xytext=(0, 4), textcoords='offset points',
                    va='bottom', ha='left', color=INK2, fontsize=10, annotation_clip=False)
        ax.set_xlim(-t_before, t_after)
        ax.set_ylim(0, L)
        ax.set_title(title, loc='left', pad=22)
        ax.set_xlabel('time from the slowdown [s]')
    axs[0][0].set_ylabel('position along the ring [m]')
    cb = fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=SPEED_CMAP), ax=axs[0].tolist(),
                      fraction=0.025, pad=0.01)
    cb.set_ticks([0, 0.5, 0.75, 1.0])
    cb.set_ticklabels(['stopped', '50 %', '75 %', 'normal'])
    cb.set_label('speed, relative to before the slowdown')
    cb.outline.set_visible(False)
    fig.savefig(out, dpi=160, bbox_inches='tight')
    plt.close(fig)
    print('written', out)


def speeds(runs, out, t_before=10.0, t_after=120.0):
    """Speed of every car vs time, one panel per run: the easy-to-read version of spacetime().
    The disturbed car in orange, the others in blue; 0.5 s moving average."""
    fig, axs = plt.subplots(1, len(runs), figsize=(6.2 * len(runs), 4.2), sharey=True, squeeze=False)
    for ax, (title, path) in zip(axs[0], runs):
        cars, _, caps = read_bag(path)
        car, td, te, cap = disturbance(caps)
        grid = np.arange(-t_before, t_after, 0.1)
        for c in sorted(cars, key=lambda c: c == car):          # disturbed car drawn last, on top
            d = cars[c]
            v = np.interp(grid, d['t'] - td, d['v'])
            v = np.convolve(v, np.ones(5) / 5, mode='same')
            v[:2] = v[-2:] = np.nan                                  # edges of the moving average
            v[grid > d['t'][-1] - td] = np.nan                       # after the end of the bag
            if c == car:
                ax.plot(grid, v, color=ORANGE, lw=2.2, label=f'{c} (slowed down)', zorder=3)
            else:
                ax.plot(grid, v, color=BLUE, lw=1.3, alpha=0.55,
                        label='the other 6 cars' if not ax.get_legend_handles_labels()[0] else None)
        ax.axvspan(0, te - td, color=ORANGE, alpha=0.18, lw=0)
        ax.axhline(0, color=AXIS, lw=1, zorder=0)
        ax.set_xlim(-t_before, t_after)
        ax.set_ylim(-0.05, 1.3)
        ax.set_title(title, loc='left', pad=10)
        ax.set_xlabel('time from the slowdown [s]')
    axs[0][0].set_ylabel('speed [m/s]')
    axs[0][0].legend(loc='lower right', fontsize=10, frameon=True, framealpha=0.95, facecolor=SURF, edgecolor='none')
    fig.tight_layout()
    fig.savefig(out, dpi=160, bbox_inches='tight')
    plt.close(fig)
    print('written', out)


def first_dips(path):
    """Speed drop of svea_c and of each car behind it in the first pass of the wave,
    in % of the cruise speed before the slowdown. Returns (names in chain order, drops %)."""
    cars, _, caps = read_bag(path)
    car, td, te, cap = disturbance(caps)
    order = sorted(cars)
    i = order.index(car)
    seq = [order[(i + k) % len(order)] for k in range(len(order))]
    v_ref = np.mean([d['v'][(d['t'] > td - 15) & (d['t'] < td)].mean() for d in cars.values()])
    drops = []
    for k, c in enumerate(seq):
        d = cars[c]
        # the wave reaches the k-th car behind svea_c about 1.5-2 s after the one ahead
        m = (d['t'] > td + 1.4 * k) & (d['t'] < td + 4.0 + 2.0 * k)
        v = np.convolve(d['v'][m], np.ones(5) / 5, mode='valid')
        drops.append(min(100.0, 100 * (v_ref - v.min()) / v_ref))       # a stopped car: 100 %
    return seq, drops


def string_bars(runs, out):
    """String stability, one panel per run: speed drop of each car in chain order.
    Orange = larger than the car ahead (amplified), blue = smaller (damped)."""
    fig, axs = plt.subplots(1, len(runs), figsize=(6.0 * len(runs), 4.4), sharey=True, squeeze=False)
    for ax, (title, path) in zip(axs[0], runs):
        seq, drops = first_dips(path)
        cols = ['#9a9890'] + [ORANGE if drops[k] >= 0.97 * drops[k - 1] else BLUE for k in range(1, len(drops))]
        x = np.arange(len(drops))
        ax.bar(x, drops, width=0.72, color=cols, edgecolor=SURF, linewidth=2)
        ax.axhline(100, color=INK2, lw=1.2, ls='--')
        ax.set_xticks(x, [c.replace('svea_', '') for c in seq])
        ax.set_ylim(0, 112)
        ax.set_title(title, loc='left', pad=10)
        ax.set_xlabel('car, in order behind svea_c  →')
    axs[0][0].set_ylabel('speed drop [% of cruise speed]')
    axs[0][0].text(len(drops) - 0.6, 103, 'full stop', ha='right', va='bottom', fontsize=11, color=INK2)
    from matplotlib.patches import Patch
    axs[0][-1].legend(handles=[Patch(color='#9a9890', label='svea_c, slowed down'),
                               Patch(color=BLUE, label='smaller drop than the car ahead'),
                               Patch(color=ORANGE, label='same or larger drop')],
                      loc='upper left', bbox_to_anchor=(1.01, 1.0), fontsize=11)
    fig.tight_layout()
    fig.savefig(out, dpi=160, bbox_inches='tight')
    plt.close(fig)
    print('written', out)


def bars(res, out):
    """Before vs after the slowdown, three easy metrics; bar = mean, whisker = min-max of the runs."""
    panels = [('flow', 'Traffic flow', 'cars per minute'),
              ('stopped', 'Time standing still', '% of the time'),
              ('a2', 'Harsh speed changes', '∫a² per car per minute')]
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.9))
    for ax, (key, title, unit) in zip(axs, panels):
        vals = [[r[w][key] for r in res] for w in ('before', 'after')]
        means = [np.mean(v) for v in vals]
        for k, (v, mean, col, lab) in enumerate(zip(vals, means, (BLUE, ORANGE),
                                                    ('before', 'after the slowdown'))):
            ax.bar(k, mean, 0.6, color=col, label=lab)
            if len(v) > 1:
                ax.errorbar(k, mean, yerr=[[mean - min(v)], [max(v) - mean]], color=INK2, capsize=4, lw=1.2)
            fmt = f'{mean:.1f}' if key != 'a2' else f'{mean:.2f}'
            ax.annotate(fmt, (k, max(v) if len(v) > 1 else mean), xytext=(0, 4), textcoords='offset points',
                        ha='center', color=INK, fontsize=12, fontweight='bold')
        if key == 'flow':
            sub = f'{100 * (means[1] / means[0] - 1):+.0f} %'.replace('-', '−')
        elif key == 'a2':
            sub = f'× {means[1] / max(means[0], 1e-9):.0f}'
        else:
            sub = f'{means[0]:.0f} % → {means[1]:.0f} %'
        ax.set_title(f'{title}   {sub}', loc='left')
        ax.set_xticks([0, 1], ['uniform flow\n(before)', 'ghost jam\n(after)'])
        ax.set_ylabel(unit)
        ax.set_ylim(0, max(max(v) for v in vals) * 1.25)
        ax.grid(axis='y', color=GRID, lw=0.8)
        ax.set_axisbelow(True)
    n = len(res)
    fig.suptitle(f'Ring road, 7 cars: before vs during the ghost jam ({n} run{"s" if n > 1 else ""}'
                 f'{", whisker = min–max" if n > 1 else ""})', color=INK2, fontsize=11, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(out, dpi=160, bbox_inches='tight')
    plt.close(fig)
    print('written', out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='*')
    ap.add_argument('--spacetime', nargs='*', default=[], help='"title:bag" per panel')
    ap.add_argument('--speeds', nargs='*', default=[], help='"title:bag" per panel, speed vs time')
    ap.add_argument('--string', nargs='*', default=[], help='"title:bag" per panel, speed drop per car')
    ap.add_argument('--t-after', type=float, default=120.0)
    ap.add_argument('--out', default='.')
    ap.add_argument('--bars', action='store_true', help='bar chart of the metrics of the given bags')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    res = [metrics(b) for b in a.bags]
    if res:
        print(f"\n{'bag':16s} {'window':7s} {'speed':>6s} {'flow':>6s} {'stop%':>6s} {'a2':>6s} {'gap':>5s}  recovery")
        for r in res:
            for w in ('before', 'after'):
                m = r[w]
                rec = '' if w == 'before' else ('never' if r['recovery'] is None else f"{r['recovery']:.0f} s")
                print(f"{r['bag']:16s} {w:7s} {m['speed']:6.2f} {m['flow']:6.1f} {m['stopped']:6.1f} "
                      f"{m['a2']:6.2f} {m['min_gap']:5.2f}  {rec}")
        with open(os.path.join(a.out, 'ring_metrics.json'), 'w') as f:
            json.dump(res, f, indent=1)
        print('written', os.path.join(a.out, 'ring_metrics.json'))
        if a.bars:
            bars(res, os.path.join(a.out, 'ring_metrics_bars.png'))
    if a.spacetime:
        runs = [s.rsplit(':', 1) for s in a.spacetime]
        spacetime(runs, os.path.join(a.out, 'ring_spacetime.png'), t_after=a.t_after)
    if a.string:
        runs = [s.rsplit(':', 1) for s in a.string]
        string_bars(runs, os.path.join(a.out, 'ring_string_bars.png'))
    if a.speeds:
        runs = [s.rsplit(':', 1) for s in a.speeds]
        speeds(runs, os.path.join(a.out, 'ring_speeds.png'), t_after=a.t_after)


if __name__ == '__main__':
    main()

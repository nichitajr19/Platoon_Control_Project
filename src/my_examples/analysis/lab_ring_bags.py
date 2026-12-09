#!/usr/bin/env python3
"""Plots and numbers of a ring run with the central MPC, from the bags. No ROS needed.

Reads the rosbag2 .mcap files directly (pip install mcap mcap-ros2-support matplotlib):

  host bag  the machine that runs the MPC: the V2V JSON topics of every car, /mpc/*
  car bag   optional, the real SVEA: /self/odometry/local, /self/mpc/cmd

    python3 lab_ring_bags.py --host-bag <dir or .mcap> [--car-bag <dir or .mcap>] \\
        --vehicles yuhao_a,...,yuhao_h,svea7 --real svea7 --out <folder>

Gaps are computed from the positions as they arrive (no extrapolation): the MPC's own
view, /mpc/gaps, is compared with them in clock_bias.png. Times are from the first /go.
Disturbances are the intervals with a speed_cap >= 0 in the JSON (set_speed.py).
"""
import argparse
import glob
import json
import math
import os

import numpy as np

BLUE, ORANGE, GRAY = '#257de0', '#f47230', '#9c9c9c'
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'


def mcap_path(p):
    if os.path.isdir(p):
        files = sorted(glob.glob(os.path.join(p, '*.mcap')))
        assert files, f'no .mcap in {p}'
        return files[0]
    return p


def load(path, skip=('/v2v/markers',)):
    """{topic: [(t_log, value)]}; JSON strings decoded, arrays as lists."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    factory, dec, out = DecoderFactory(), {}, {}
    with open(mcap_path(path), 'rb') as f:
        for sch, ch, msg in make_reader(f).iter_messages():
            if ch.topic in skip:
                continue
            t = msg.log_time * 1e-9
            if sch.name == 'std_msgs/msg/Empty':
                out.setdefault(ch.topic, []).append((t, None))
                continue
            if ch.id not in dec:
                dec[ch.id] = factory.decoder_for(ch.message_encoding, sch)
            m = dec[ch.id](msg.data)
            if sch.name == 'std_msgs/msg/String':
                v = json.loads(m.data) if m.data[:1] in '[{' else m.data
            elif sch.name.endswith('MultiArray'):
                v = list(m.data)
            elif sch.name == 'nav_msgs/msg/Odometry':
                v = m.twist.twist.linear.x
            else:
                v = m.data
            out.setdefault(ch.topic, []).append((t, v))
    return out


def segments(mask):
    d = np.diff(np.r_[0, mask.astype(int), 0])
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def style(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=TEXT2, labelsize=9)
    ax.yaxis.label.set_color(TEXT2)
    ax.xaxis.label.set_color(TEXT2)
    ax.grid(axis='y', color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def light_throughput(a, y, t0, g, v, ang, on, names, plt):
    """Queue discharge at every green of light_a on the ring (fleet_relay /light_a/state).

    Per green: cars waiting at the start (stopped within 6 m before the line), cars over the
    line during the green, time of the k-th crossing after green, start-up delay of each
    waiting car (green -> it moves, v > 0.1 m/s), IDM or MPC (share of the green with MPC on).
    """
    msgs = [(t - t0, str(st)) for t, st in y.get('/light_a/state', [])]
    if not msgs:
        print('no /light_a/state in the host bag: no light analysis')
        return
    th = math.radians(a.light_angle)
    R = float(a.ring.split(',')[2])
    greens, prev = [], None                  # [start, end] of every green after a red
    for t, st in msgs:
        red = st in ('Rd', 'YG')
        if prev is True and not red:
            greens.append([t, None])
        if prev is False and red and greens and greens[-1][1] is None:
            greens[-1][1] = t
        prev = red
    greens = [(t1, g[-1] if t2 is None else t2) for t1, t2 in greens]
    un = np.unwrap(ang, axis=1)                              # ccw: increasing
    # distance along the ring from each car to the line, front bumper (> 0 = before it)
    to_line = (((th - ang) % (2 * math.pi)) * R) - a.car_len / 2
    rows = []
    for tg, tr in greens:
        if tg < g[0] or tg > g[-1] - 2:
            continue
        k0 = int(np.searchsorted(g, tg))
        waiting = [i for i in range(len(names)) if v[i, k0] < 0.05 and 0 < to_line[i, k0] < 6.0]
        cross = []
        for i in range(len(names)):
            m = (g >= tg) & (g < tr)
            if not m.any():
                continue
            target = th + 2 * math.pi * np.ceil((un[i, k0] - th) / (2 * math.pi) - 1e-9)
            hit = np.flatnonzero(m & (un[i] >= target))
            if hit.size:
                cross.append(g[hit[0]] - tg)
        cross.sort()
        starts = []
        for i in sorted(waiting, key=lambda i: to_line[i, k0]):
            mv = np.flatnonzero((g >= tg) & (v[i] > 0.1))
            starts.append(g[mv[0]] - tg if mv.size else float('nan'))
        mpc = 100 * on[(g >= tg) & (g < tr)].mean()
        rows.append(dict(t=tg, green=tr - tg, mode='MPC' if mpc > 50 else 'IDM', mpc=mpc,
                         queue=len(waiting), passed=len(cross), cross=cross, starts=starts))
    if not rows:
        print('no complete green in the bag')
        return
    with open(os.path.join(a.out, 'lights.csv'), 'w') as f:
        f.write('t_green_s,green_s,mode,mpc_on_pct,queue,passed,first_cross_s,'
                'queue_cleared_s,mean_headway_s,startup_delay_last_s\n')
        print(f'\n{"green at":>9}{"mode":>6}{"green":>7}{"queue":>7}{"passed":>8}'
              f'{"1st":>7}{"queue out":>11}{"headway":>9}{"start last":>12}')
        for r in rows:
            c = r['cross']
            nq = r['queue']
            cleared = c[nq - 1] if nq and len(c) >= nq else float('nan')
            hw = float(np.mean(np.diff(c))) if len(c) > 1 else float('nan')
            last = r['starts'][-1] if r['starts'] else float('nan')
            first = c[0] if c else float('nan')
            f.write(f'{r["t"]:.1f},{r["green"]:.1f},{r["mode"]},{r["mpc"]:.0f},{nq},{r["passed"]},'
                    f'{first:.2f},{cleared:.2f},{hw:.2f},{last:.2f}\n')
            print(f'{r["t"]:9.1f}{r["mode"]:>6}{r["green"]:6.1f}s{nq:7d}{r["passed"]:8d}'
                  f'{first:6.1f}s{cleared:10.1f}s{hw:8.2f}s{last:11.1f}s')
    print('passed = cars over the line during the green; queue out = time until the cars '
          'waiting at green are all over the line; start last = start-up delay of the last '
          'waiting car')
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.9))
    for r in rows:
        col = BLUE if r['mode'] == 'MPC' else ORANGE
        axs[0].plot(range(1, len(r['cross']) + 1), r['cross'], color=col, marker='o', ms=4, lw=1.2)
        axs[1].plot(range(1, len(r['starts']) + 1), r['starts'], color=col, marker='o', ms=4, lw=1.2)
    for ax, t_, yl in ((axs[0], 'Crossing the line after green', 'time after green [s]'),
                       (axs[1], 'Start-up of the waiting cars', 'start after green [s]')):
        ax.set_title(t_)
        ax.set_ylabel(yl)
        style(ax)
    axs[0].set_xlabel('k-th car over the line')
    axs[1].set_xlabel('position in the queue (1 = first)')
    from matplotlib.lines import Line2D
    axs[0].legend([Line2D([], [], color=ORANGE, marker='o'), Line2D([], [], color=BLUE, marker='o')],
                  ['IDM', 'MPC'], frameon=False, loc='upper left')
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, 'light_discharge.png'))
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--host-bag', required=True)
    ap.add_argument('--car-bag', default='')
    ap.add_argument('--vehicles', required=True, help='all the cars in ring order (as mpc_vehicles)')
    ap.add_argument('--real', default='', help='V2V names of the real cars, comma separated, '
                    'drawn in colour (the first one: clock and tracking figures)')
    ap.add_argument('--light-angle', type=float, default=None,
                    help='[deg] light_a on the ring (launch ring_light_angle): throughput of '
                    'every green from /light_a/state -> lights.csv, light_discharge.png')
    ap.add_argument('--ring', default='1.2,3.0,2.5', help='cx,cy,radius')
    ap.add_argument('--car-len', type=float, default=0.586)
    ap.add_argument('--out', default='.')
    ap.add_argument('--settle', type=float, default=8.0, help='[s] skipped after each switch in the stats')
    a = ap.parse_args()
    reals = [r.strip() for r in a.real.split(',') if r.strip() and r.strip() != '-']
    a.real = reals[0] if reals else ''

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'text.color': TEXT,
                         'axes.titlesize': 11, 'axes.titleweight': 'bold',
                         'axes.titlelocation': 'left', 'figure.dpi': 150})
    os.makedirs(a.out, exist_ok=True)

    names = [n.strip() for n in a.vehicles.split(',') if n.strip()]
    n = len(names)
    cx, cy, R = (float(x) for x in a.ring.split(','))
    y = load(a.host_bag)
    c = load(a.car_bag) if a.car_bag else {}
    t0 = min(v[0][0] for v in y.values())
    if '/go' in y:                              # the LAST go: an aborted start may come first
        gos = [t for t, _ in y['/go']]
        starts = [t for i, t in enumerate(gos) if i == 0 or t - gos[i - 1] > 5.0]
        t0 = starts[-1]
        if len(starts) > 1:
            print(f'{len(starts)} go signals in the bag: times from the last one')

    # every car's states, from every JSON topic of the host bag
    st = {k: [] for k in names}
    caps = {k: [] for k in names}
    for topic, msgs in y.items():
        if not topic.endswith('state_json') and not topic.endswith('state_json_local'):
            continue
        for t, v in msgs:
            for d in (v if isinstance(v, list) else [v]):
                k = d.get('vehicle_id')
                if k in st:
                    st[k].append((t - t0, d['position_x'], d['position_y'], d['velocity'],
                                  t - d['timestamp']))
                    caps[k].append((t - t0, d.get('speed_cap', -1.0)))
    for k in names:
        st[k].sort()
        caps[k].sort()
    t_end = min(s[-1][0] for s in st.values())
    g = np.arange(0.0, t_end, 0.1)
    X = {}
    for k in names:
        arr = np.array(st[k])
        X[k] = arr[np.clip(np.searchsorted(arr[:, 0], g, side='right') - 1, 0, None)]
    ang = np.stack([np.arctan2(X[k][:, 2] - cy, X[k][:, 1] - cx) for k in names])
    v = np.stack([X[k][:, 3] for k in names])
    gap = np.stack([((ang[(i - 1) % n] - ang[i]) % (2 * math.pi)) * R - a.car_len for i in range(n)])

    t_mpc = np.array([t for t, _ in y.get('/mpc/status', [])]) - t0
    on = np.zeros(len(g), bool)
    if t_mpc.size:
        idx = np.searchsorted(t_mpc, g)
        near = np.minimum(np.abs(t_mpc[np.clip(idx, 0, t_mpc.size - 1)] - g),
                          np.abs(t_mpc[np.clip(idx - 1, 0, t_mpc.size - 1)] - g))
        on = near < 0.15
    dist = []                                  # (start, end, car, cap)
    for k in names:
        start = None
        for t, cap in caps[k]:
            if cap >= 0 and start is None:
                start, val = t, cap
            elif cap < 0 and start is not None:
                dist.append((start, t, k, val))
                start = None

    # ---------------------------------------------------------------- per phase
    rows = []
    for s, e in segments(on) + segments(~on):
        a0 = g[s] + (a.settle if s > 0 else 15.0)
        m = (g >= a0) & (g < g[e - 1]) & (g > 1.0)
        if m.sum() < 50:
            continue
        rows.append(dict(mode='MPC' if on[s] else 'IDM', start=g[s], end=g[e - 1],
                         v_mean=v[:, m].mean(), v_spread=v[:, m].std(0).mean(),
                         stopped=100 * (v[:, m] < 0.05).mean(), gap_min=gap[:, m].min(),
                         disturbed=any(d0 < g[e - 1] and d1 > a0 for d0, d1, _, _ in dist)))
    rows.sort(key=lambda r: r['start'])
    with open(os.path.join(a.out, 'phases.csv'), 'w') as f:
        f.write('mode,start_s,end_s,v_mean,v_spread,stopped_pct,gap_min,disturbed\n')
        for r in rows:
            f.write('{mode},{start:.1f},{end:.1f},{v_mean:.3f},{v_spread:.3f},{stopped:.1f},'
                    '{gap_min:.3f},{disturbed}\n'.format(**r))
    print(f'{"phase":<22}{"v mean":>8}{"spread":>8}{"stopped":>9}{"gap min":>9}')
    for r in rows:
        print(f'{r["mode"]} {r["start"]:5.0f}-{r["end"]:4.0f} s{"*" if r["disturbed"] else " ":<6}'
              f'{r["v_mean"]:8.2f}{r["v_spread"]:8.2f}{r["stopped"]:8.1f}%{r["gap_min"]:9.2f}')
    print('* = a disturbance inside the phase')

    # phases of experiment.py (/scenario/event from fleet_relay.py), when the bag has them;
    # a "<name>_release" (end of a brake) stays in the phase of <name>
    ev = [(t - t0, str(name)) for t, name in y.get('/scenario/event', [])
          if not str(name).endswith('_release')]
    ev = [e for i, e in enumerate(ev) if i == 0 or e[1] != ev[i - 1][1]]
    if ev:
        bounds = [t for t, _ in ev[1:]] + [g[-1]]
        with open(os.path.join(a.out, 'events.csv'), 'w') as f:
            f.write('event,start_s,end_s,mpc_on_pct,v_mean,v_spread,v_spread_last20,'
                    'stopped_pct,gap_min\n')
            print(f'\n{"event":<24}{"start":>6}{"MPC":>5}{"v mean":>8}{"spread":>8}'
                  f'{"last 20s":>9}{"stopped":>9}{"gap min":>9}')
            for (t1, name), t2 in zip(ev, bounds):
                m = (g >= t1) & (g < t2)
                if m.sum() < 10:
                    continue
                last = m & (g >= t2 - 20.0)
                r = dict(event=name, start=t1, end=t2, mpc=100 * on[m].mean(),
                         v_mean=v[:, m].mean(), v_spread=v[:, m].std(0).mean(),
                         last=v[:, last].std(0).mean(), stopped=100 * (v[:, m] < 0.05).mean(),
                         gap_min=gap[:, m].min())
                f.write('{event},{start:.1f},{end:.1f},{mpc:.0f},{v_mean:.3f},{v_spread:.3f},'
                        '{last:.3f},{stopped:.1f},{gap_min:.3f}\n'.format(**r))
                print(f'{name:<24}{t1:6.0f}{r["mpc"]:4.0f}%{r["v_mean"]:8.2f}{r["v_spread"]:8.2f}'
                      f'{r["last"]:9.2f}{r["stopped"]:8.1f}%{r["gap_min"]:9.2f}')

    def shade(ax, label=False):
        for s, e in segments(on):
            ax.axvspan(g[s], g[e - 1], color=BLUE, alpha=0.10, lw=0)
            if label:
                ax.text((g[s] + g[e - 1]) / 2, 1.02, 'MPC on', transform=ax.get_xaxis_transform(),
                        ha='center', va='bottom', fontsize=9, color=BLUE, fontweight='bold')
        for d0, d1, k, cap in dist:
            ax.axvspan(d0, d1, color=ORANGE, alpha=0.22, lw=0)
            if label:
                ax.text(d0, 0.98, f' {k} ≤ {cap:.1f}', transform=ax.get_xaxis_transform(),
                        ha='left', va='top', fontsize=8, color=TEXT2, rotation=90)

    # ---------------------------------------------------------------- timeline
    fig, axs = plt.subplots(3, 1, figsize=(11, 8), sharex=True,
                            gridspec_kw={'height_ratios': [2.2, 1, 1.3]})
    ax = axs[0]
    shade(ax, label=True)
    for i, k in enumerate(names):
        if k not in reals:
            ax.plot(g, v[i], color=GRAY, lw=0.8, alpha=0.7)
    for r in reals:
        if r in names:
            ax.plot(g, v[names.index(r)], color=BLUE, lw=1.4)
            ax.text(g[-1] + 2, v[names.index(r), -1], r, color=TEXT, fontsize=9, va='center')
    ax.text(g[-1] + 2, np.median(v[:, -1]) - 0.15, 'simulated', color=TEXT2, fontsize=9, va='center')
    ax.set_ylabel('speed [m/s]')
    ax.set_title('Speeds of all the cars', pad=18)
    style(ax)
    ax = axs[1]
    shade(ax)
    ax.plot(g, v.std(0), color=TEXT, lw=1.2)
    ax.set_ylabel('std [m/s]')
    ax.set_title('Speed spread across the cars (the wave)')
    style(ax)
    ax = axs[2]
    shade(ax)
    ax.fill_between(g, gap.min(0), gap.max(0), color=GRAY, alpha=0.35, lw=0)
    ax.plot(g, gap.min(0), color=TEXT, lw=1.0)
    ax.text(g[-1] + 2, gap.min(0)[-50], 'min', color=TEXT2, fontsize=9, va='center')
    ax.set_ylim(0, min(6, gap.max() + 0.2))
    ax.set_ylabel('gap [m]')
    ax.set_xlabel('time from go [s]')
    ax.set_title('Bumper gaps: smallest (line) and range (band)')
    style(ax)
    ax.set_xlim(0, g[-1])
    fig.text(0.01, 0.005, 'Blue band: MPC on. Orange band: a car capped by set_speed.py.',
             color=TEXT2, fontsize=8)
    fig.tight_layout(rect=(0, 0.02, 0.97, 1))
    fig.savefig(os.path.join(a.out, 'timeline.png'))
    plt.close(fig)

    # ---------------------------------------------------------------- phases
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.8))
    labels = [f'{r["mode"]}\n{r["start"]:.0f}–{r["end"]:.0f} s' + (' *' if r['disturbed'] else '')
              for r in rows]
    cols = [BLUE if r['mode'] == 'MPC' else ORANGE for r in rows]
    for ax, key, title, fmt in ((axs[0], 'v_spread', 'Speed spread across the cars [m/s]', '{:.2f}'),
                                (axs[1], 'stopped', 'Time the cars stand still [%]', '{:.0f}')):
        vals = [r[key] for r in rows]
        bars = ax.bar(range(len(rows)), vals, color=cols, width=0.6, edgecolor='white', lw=2)
        for b, val in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, val, fmt.format(val), ha='center', va='bottom',
                    fontsize=9, color=TEXT)
        ax.set_xticks(range(len(rows)))
        ax.set_xticklabels(labels, fontsize=8)
        ax.set_title(title)
        style(ax)
    from matplotlib.patches import Patch
    axs[1].legend(handles=[Patch(color=ORANGE, label='IDM'), Patch(color=BLUE, label='MPC')],
                  frameon=False, loc='upper right')
    fig.text(0.01, 0.01, f'Each phase without its first {a.settle:.0f} s. * = a disturbance '
             'inside the phase.', color=TEXT2, fontsize=8)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(a.out, 'phases.png'))
    plt.close(fig)

    # ---------------------------------------------------------------- clock bias
    if '/mpc/gaps' in y and a.real in names:
        mg = np.array([x for _, x in y['/mpc/gaps']])
        mt = np.array([t for t, _ in y['/mpc/gaps']]) - t0
        seg = max(segments(on), key=lambda se: se[1] - se[0])
        lo, hi = g[seg[0]] + a.settle, g[seg[1] - 1]
        quiet = [(lo, hi)]
        for d0, d1, _, _ in dist:                        # leave the disturbances out
            quiet = [(p, q) for p0, q0 in quiet for p, q in ((p0, min(q0, d0)), (max(p0, d1 + 10), q0))
                     if q - p > 2]
        mm = np.zeros(len(mt), bool)
        gm = np.zeros(len(g), bool)
        for p, q in quiet:
            mm |= (mt > p) & (mt < q)
            gm |= (g > p) & (g < q)
        seen, real = mg[mm].mean(0), gap[:, gm].mean(1)
        fig, ax = plt.subplots(figsize=(11, 3.8))
        x = np.arange(n)
        ax.bar(x - 0.2, real, 0.38, color=GRAY, label='measured', edgecolor='white', lw=2)
        ax.bar(x + 0.2, seen, 0.38, color=BLUE, label='seen by the MPC', edgecolor='white', lw=2)
        for xi, (r_, s_) in enumerate(zip(real, seen)):
            if abs(s_ - r_) > 0.15:
                ax.text(xi, max(r_, s_) + 0.03, f'{s_ - r_:+.2f} m'.replace('-', '−'), ha='center', fontsize=9,
                        color=TEXT, fontweight='bold')
        ax.set_xticks(x)
        ax.set_xticklabels([f'{names[i]}\n→ {names[(i - 1) % n]}' for i in range(n)], fontsize=8)
        ax.set_ylabel('mean gap [m]')
        ax.set_title(f'Gap to the car in front, MPC on {lo:.0f}–{hi:.0f} s without disturbances')
        ax.set_ylim(0, max(real.max(), seen.max()) * 1.25)
        ax.legend(frameon=False, loc='upper center', ncol=2)
        style(ax)
        ages = np.array([s[4] for s in st[a.real] if s[0] > 0])
        fig.text(0.01, 0.01, f'{a.real} state age on the MPC machine: median {np.median(ages):.2f} s '
                 '(delay + clock offset). The MPC moved the car forward by that age.',
                 color=TEXT2, fontsize=8)
        fig.tight_layout(rect=(0, 0.04, 1, 1))
        fig.savefig(os.path.join(a.out, 'clock_bias.png'))
        plt.close(fig)

    # ---------------------------------------------------------------- real car tracking
    if c.get('/self/mpc/cmd') and c.get('/self/odometry/local'):
        od = np.array(c['/self/odometry/local'])
        cmd = np.array(c['/self/mpc/cmd'])
        od[:, 0] -= t0
        cmd[:, 0] -= t0
        seg = max(segments(on), key=lambda se: se[1] - se[0])
        lo, hi = g[seg[0]] - 5, g[seg[1] - 1] + 5
        fig, ax = plt.subplots(figsize=(11, 3.6))
        shade(ax)
        m = (od[:, 0] > lo) & (od[:, 0] < hi)
        ax.plot(od[m, 0], od[m, 1], color=TEXT, lw=1.2)
        m2 = (cmd[:, 0] > lo) & (cmd[:, 0] < hi)
        ax.plot(cmd[m2, 0], cmd[m2, 1], color=BLUE, lw=1.6, ls='none', marker='.', ms=3)
        ax.text(hi + 0.5, od[m, 1][-1], 'measured', color=TEXT, fontsize=9, va='center')
        ax.text(hi + 0.5, cmd[m2, 1][-1] - 0.08, 'MPC command', color=BLUE, fontsize=9, va='center')
        steady = (od[:, 0] > g[seg[0]] + a.settle) & (od[:, 0] < g[seg[1] - 1])
        steady_c = (cmd[:, 0] > g[seg[0]] + a.settle) & (cmd[:, 0] < g[seg[1] - 1])
        ax.set_title(f'{a.real}: MPC command and measured speed '
                     f'(cruise: command {np.median(cmd[steady_c, 1]):.2f}, '
                     f'measured {np.median(od[steady, 1]):.2f} m/s)')
        ax.set_xlim(lo, hi + 8)
        ax.set_ylabel('speed [m/s]')
        ax.set_xlabel('time from go [s]')
        style(ax)
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, 'real_car_tracking.png'))
        plt.close(fig)

    # ---------------------------------------------------------------- solve time
    if '/mpc/solve_time' in y:
        stt = np.array([x for _, x in y['/mpc/solve_time']])
        fig, ax = plt.subplots(figsize=(7, 3.4))
        bins = np.logspace(np.log10(max(stt.min(), 0.5)), np.log10(stt.max() * 1.1), 40)
        ax.hist(stt, bins=bins, color=BLUE, edgecolor='white', lw=1)
        ax.set_xscale('log')
        from matplotlib.ticker import FuncFormatter
        ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f'{x:g}'))
        for q, lab in ((50, 'p50'), (95, 'p95')):
            val = np.percentile(stt, q)
            ax.axvline(val, color=TEXT, lw=1, ls='--')
            ax.text(val, ax.get_ylim()[1] * 0.95, f' {lab} {val:.0f} ms', fontsize=9, va='top')
        ax.axvline(100, color=ORANGE, lw=1.2)
        ax.text(100, ax.get_ylim()[1] * 0.6, ' 100 ms = one MPC step', fontsize=9, va='top')
        ax.set_xlabel('solve time [ms]')
        ax.set_ylabel('solves')
        ax.set_title(f'OSQP solve time, {stt.size} solves, {(stt > 100).sum()} over 100 ms')
        style(ax)
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, 'solve_time.png'))
        plt.close(fig)
    if a.light_angle is not None:
        light_throughput(a, y, t0, g, v, ang, on, names, plt)
    print('figures in', os.path.abspath(a.out))


if __name__ == '__main__':
    main()

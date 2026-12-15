#!/usr/bin/env python3
"""Presentation figures of the lab runs of ring_full (experiment.py), IDM vs MPC. No ROS.

    python3 lab_present.py --run full06:<host bag>:yuhao_a,...,svea4 \\
        --run full03:<host bag>:yuhao_a,...,svea4 --out <folder>

Every --run is label:host bag:all the cars in ring order. Times are from the last /go and the
phases from /scenario/event, as in lab_ring_bags.py. The speed each car reports is scaled
to the distance it travelled (svea4 reports about 56 % of its true speed). Writes, per run (<label>_*.png):
  brake      the same 3 s stop of one simulated car, IDM vs MPC: speeds of every car
  jam        the IDM jam and the MPC switched on inside it
  light      one red -> green cycle at the ring light, IDM vs MPC
and for all the runs together:
  startup.png   start-up delay of the waiting cars at green, by position in the queue
  string.png    string stability: the speed dip of each car after the same brake, by its
                position behind the braked car (IDM, MPC, MPC + ss pf, MPC on half the cars)
  summary.png   speed spread and time stopped, IDM vs MPC, for each test
  sim_vs_real_spread.png, sim_vs_real_stops.png   when a run's label starts with 'sim':
                the same metrics, simulation (that run) next to the lab runs (the others)
  summary.csv
"""
import argparse
import math
import re
import os

import numpy as np

from lab_ring_bags import load, style, BLUE, ORANGE, GRAY, TEXT, TEXT2, GRID

DARK = '#1b4f8c'          # real cars
RED_BG = '#fbe3e1'
GREEN_BG = '#e3f3e6'
LIGHT_ANGLE = 20.0        # [deg] floor2 ring_light_angle
RING = (1.2, 3.0, 2.5)
CAR_LEN = 0.586
STOP_V = 0.05


def prepare(path, names):
    y = load(path)
    gos = [t for t, _ in y['/go']]
    starts = [t for i, t in enumerate(gos) if i == 0 or t - gos[i - 1] > 5.0]
    t0 = starts[-1]
    st = {k: [] for k in names}
    caps = {k: [] for k in names}
    for topic, msgs in y.items():
        if not topic.endswith('state_json'):
            continue
        for t, val in msgs:
            for d in (val if isinstance(val, list) else [val]):
                k = d.get('vehicle_id')
                if k in st:
                    st[k].append((t - t0, d['position_x'], d['position_y'], d['velocity']))
                    caps[k].append((t - t0, d.get('speed_cap', -1.0)))
    t_end = min(max(s)[0] for s in st.values())
    g = np.arange(0.0, t_end, 0.1)
    cx, cy, R = RING
    ang, v = [], []
    for k in names:
        a = np.array(sorted(st[k]))
        i = np.clip(np.searchsorted(a[:, 0], g, side='right') - 1, 0, None)
        ang.append(np.arctan2(a[i, 2] - cy, a[i, 1] - cx))
        v.append(a[i, 3])
    ang, v_rep = np.array(ang), np.array(v)
    # the speed some real SVEAs report in V2V is off by a constant factor (their odometry:
    # svea4 about 0.56 of the true speed); the positions are right. Each car's reported
    # speed is scaled by distance travelled / integral of the reported speed over the run
    th = np.unwrap(ang, axis=1)
    dt = g[1] - g[0]
    scale = np.abs(th[:, -1] - th[:, 0]) * RING[2] / np.maximum(
        np.clip(v_rep, 0, None).sum(1) * dt, 1e-6)
    v = v_rep * scale[:, None]
    for k_, s_ in zip(names, scale):
        if abs(s_ - 1) > 0.05:
            print(f'  {k_}: reported speed x {s_:.2f} (from the distance travelled)')
    n = len(names)
    gap = np.stack([((ang[(i - 1) % n] - ang[i]) % (2 * math.pi)) * R - CAR_LEN
                    for i in range(n)])
    ev = [(t - t0, str(e)) for t, e in y.get('/scenario/event', [])]
    first = {}
    for t, e in ev:
        if t > -1 and e not in first:
            first[e] = t
    light = [(t - t0, s) for t, s in y.get('/light_a/state', [])]
    return dict(names=names, g=g, v=v, v_rep=v_rep, scale=scale, ang=ang, gap=gap, ev=first, light=light, n=n)


def window(r, t1, t2):
    return (r['g'] >= t1) & (r['g'] < t2)


def metrics(r, t1, t2):
    m = window(r, t1, t2)
    return dict(spread=float(r['v'][:, m].std(0).mean()),
                stopped=float(100 * (r['v'][:, m] < STOP_V).mean()),
                gap_min=float(r['gap'][:, m].min()), v_mean=float(r['v'][:, m].mean()))


def is_real(name):
    """svea7, svea1 ... are real SVEAs; svea_a, yuhao_a ... simulated."""
    return re.fullmatch(r'svea\d+', name) is not None


def cars_text(r):
    k = sum(is_real(c) for c in r['names'])
    return f'{r["n"]} cars, ' + (f'{k} real' if k else 'all simulated')


def car_style(name, braked):
    if name == braked:
        return dict(color=ORANGE, lw=2.2, zorder=4)
    if is_real(name):
        return dict(color=BLUE, lw=1.6, zorder=3)
    return dict(color=GRAY, lw=1.0, alpha=0.8, zorder=2)


def speed_panel(ax, r, t_ref, t1, t2, braked=None, shade=None):
    m = window(r, t_ref + t1, t_ref + t2)
    tt = r['g'][m] - t_ref
    for (a, b, c) in (shade or []):
        ax.axvspan(a, b, color=c, lw=0, zorder=0)
    for i, k in enumerate(r['names']):
        ax.plot(tt, r['v'][i, m], **car_style(k, braked))
    ax.set_xlim(t1, t2)
    ax.set_ylim(-0.05, 1.3)
    style(ax)


def legend(fig, braked, y=0.005, real=True):
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color=BLUE, lw=1.6), Line2D([], [], color=GRAY, lw=1.0)]
    lab = ['real SVEAs', 'simulated cars']
    if not real:
        h, lab = h[1:], lab[1:]
    if braked:
        h.insert(0, Line2D([], [], color=ORANGE, lw=2.2))
        lab.insert(0, f'{braked} (stops for 3 s)')
    fig.legend(h, lab, loc='lower center', ncol=len(h), frameon=False, fontsize=12,
               bbox_to_anchor=(0.5, y))


def fig_brake(r, label, out, plt):
    braked = r['names'][1]
    fig, axes = plt.subplots(1, 2, figsize=(14, 5.2), sharey=True)
    rows = []
    for ax, (key, mode) in zip(axes, (('idm_brake', 'IDM'), ('mpc_brake', 'MPC'))):
        tb = r['ev'][key]
        speed_panel(ax, r, tb, -5, 50, braked, [(0, 3, '#fde6da')])
        mt = metrics(r, tb, tb + 40)
        rows.append(mt)
        ax.set_title(f'{mode}: speed spread {mt["spread"]:.2f} m/s, '
                     f'{mt["stopped"]:.0f} % of the time stopped', loc='left', fontsize=14,
                     color=TEXT, fontweight='bold')
        ax.set_xlabel('time from the stop [s]', fontsize=12)
    axes[0].set_ylabel('speed [m/s]', fontsize=12)
    fig.suptitle(f'One car stops for 3 s: the IDM makes a stop-and-go wave, the MPC absorbs it '
                 f'({cars_text(r)})', x=0.01, ha='left', fontsize=16, fontweight='bold',
                 color=TEXT)
    legend(fig, braked, real=any(is_real(c) for c in r['names']))
    fig.tight_layout(rect=(0, 0.07, 1, 0.965))
    fig.savefig(os.path.join(out, f'{label}_brake.png'), dpi=160)
    plt.close(fig)
    return rows


def fig_jam(r, label, out, plt):
    t_jam, t_on = r['ev']['idm_jam'], r['ev']['mpc_rescue']
    braked = r['names'][1]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(14, 6.6), sharex=True,
                                 gridspec_kw=dict(height_ratios=[2.2, 1]))
    rel = t_on - t_jam
    speed_panel(a1, r, t_jam, -10, rel + 60, braked,
                [(0, 3, '#fde6da'), (rel, rel + 60, '#e8f0fb')])
    m = window(r, t_jam - 10, t_on + 60)
    a2.plot(r['g'][m] - t_jam, r['v'][:, m].std(0), color=TEXT, lw=1.6)
    style(a2)
    a2.set_ylim(0, 0.5)
    for ax in (a1, a2):
        ax.axvline(rel, color=BLUE, lw=1.5, ls='--')
    a1.text(rel + 1, 1.2, 'MPC on', color=BLUE, fontsize=13, fontweight='bold')
    a1.text(5, 1.2, 'IDM', color=TEXT2, fontsize=13, fontweight='bold')
    a1.set_ylabel('speed [m/s]', fontsize=12)
    a2.set_ylabel('speed spread\n[m/s]', fontsize=12)
    a2.set_xlabel('time from the stop [s]', fontsize=12)
    i, j = metrics(r, t_jam + 10, t_on), metrics(r, t_on + 10, t_on + 60)
    fig.suptitle(f'Jam with the IDM, then the MPC switched on inside it: spread '
                 f'{i["spread"]:.2f} → {j["spread"]:.2f} m/s, stopped {i["stopped"]:.0f} % → '
                 f'{j["stopped"]:.0f} %', x=0.01, ha='left', fontsize=15, fontweight='bold',
                 color=TEXT)
    legend(fig, braked, real=any(is_real(c) for c in r['names']))
    fig.tight_layout(rect=(0, 0.06, 1, 0.97))
    fig.savefig(os.path.join(out, f'{label}_jam.png'), dpi=160)
    plt.close(fig)
    return i, j


def greens(r):
    """[(t_red, t_green)] from /light_a/state."""
    out, red = [], None
    prev = None
    for t, s in r['light']:
        if s == 'Rd' and prev != 'Rd':
            red = t
        if s == 'Gr' and prev == 'Rd' and red is not None:
            out.append((red, t))
        prev = s
    return out


def queue_startup(r, t_green):
    """Start-up delay [s] of the cars waiting at green, front of the queue first."""
    i0 = np.searchsorted(r['g'], t_green)
    line = math.radians(LIGHT_ANGLE)
    R = RING[2]
    waiting = []
    for i in range(r['n']):
        d = ((line - r['ang'][i, i0]) % (2 * math.pi)) * R - CAR_LEN / 2
        if r['v'][i, i0] < STOP_V and 0 < d < 8.0:
            mv = np.flatnonzero(r['v'][i, i0:] > 0.1)
            if mv.size:
                waiting.append((d, r['g'][i0 + mv[0]] - t_green))
    return [s for _, s in sorted(waiting)]


def mode_at(r, t):
    """'IDM' or 'MPC' at time t, from the schedule's phase names."""
    best = None
    for e, te in r['ev'].items():
        if te <= t and (best is None or te > best[1]):
            best = (e, te)
    return 'MPC' if best and best[0].startswith('mpc') else 'IDM'


def fig_light(r, label, out, plt):
    cyc = {}
    for tr, tg in greens(r):
        m = mode_at(r, tg - 1)
        if m not in cyc and tg - tr > 20:
            cyc[m] = (tr, tg)
    fig, axes = plt.subplots(1, 2, figsize=(14, 5.2), sharey=True)
    for ax, mode in zip(axes, ('IDM', 'MPC')):
        tr, tg = cyc[mode]
        speed_panel(ax, r, tg, tr - tg - 3, 12, None, [(tr - tg, 0, RED_BG), (0, 12, GREEN_BG)])
        q = queue_startup(r, tg)
        ax.set_title(f'{mode}: last waiting car starts {q[-1]:.1f} s after green'
                     if q else mode, loc='left', fontsize=14, color=TEXT, fontweight='bold')
        ax.set_xlabel('time from green [s]', fontsize=12)
    axes[0].set_ylabel('speed [m/s]', fontsize=12)
    fig.suptitle('Traffic light on the ring, 25 s red then green: with the MPC the queue starts '
                 'together', x=0.01, ha='left', fontsize=16, fontweight='bold', color=TEXT)
    legend(fig, None, real=any(is_real(c) for c in r['names']))
    fig.tight_layout(rect=(0, 0.07, 1, 0.965))
    fig.savefig(os.path.join(out, f'{label}_light.png'), dpi=160)
    plt.close(fig)


def fig_startup(runs, out, plt):
    fig, ax = plt.subplots(figsize=(9, 5.2))
    marks = ['o', 's', '^', 'D']
    for k, (label, r) in enumerate(runs):
        for tr, tg in greens(r):
            mode = mode_at(r, tg - 1)
            if tg - tr < 20:
                continue
            q = queue_startup(r, tg)
            if len(q) < 2:
                continue
            ax.plot(np.arange(1, len(q) + 1), q, marker=marks[k % 4], ms=7, lw=1.4,
                    color=ORANGE if mode == 'IDM' else BLUE, alpha=0.85)
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color=ORANGE, lw=2, marker='o'), Line2D([], [], color=BLUE, lw=2, marker='o')]
    ax.legend(h, ['IDM', 'MPC'], frameon=False, fontsize=12, loc='upper left')
    style(ax)
    ax.set_xlabel('position in the queue (1 = first at the line)', fontsize=12)
    ax.set_ylabel('start after green [s]', fontsize=12)
    ax.set_title('Start-up of the waiting cars at green: the IDM starts them one by one, the MPC\n'
                 'all within about 1 s (every green of ' + ' and '.join(l for l, _ in runs) + ')',
                 loc='left', fontsize=13, color=TEXT, fontweight='bold')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'startup.png'), dpi=160)
    plt.close(fig)


STRING = (('idm_brake', 'IDM', ORANGE, 'o'), ('mpc_brake', 'MPC', BLUE, 'o'),
          ('mpc_ss_pf_brake', 'MPC + string-stability bound (pf)', DARK, 's'),
          ('mpc_few_brake', 'MPC on half of the cars, IDM on the others', GRAY, '^'))


def string_dips(r, ev):
    """Speed dip [m/s] of the braked car and of each car behind it, in that order."""
    g, tb = r['g'], r['ev'][ev]
    pre, post = (g >= tb - 5) & (g < tb), (g >= tb) & (g < tb + 20)
    order = [(1 + k) % r['n'] for k in range(r['n'])]
    return [float(r['v'][i, pre].mean() - r['v'][i, post].min()) for i in order]


def fig_string(runs, out, plt):
    fig, ax = plt.subplots(figsize=(11, 6.2))
    for label, r in runs:
        idm_clean = metrics(r, r['ev']['idm_brake'] - 20, r['ev']['idm_brake'])['stopped'] < 2
        for ev, name, c, mk in STRING:
            if ev == 'idm_brake' and not idm_clean:
                continue                 # already a stop-and-go wave before the brake
            d = string_dips(r, ev)
            ax.plot(np.arange(len(d)), d, color=c, marker=mk, ms=7, lw=1.8,
                    ls='-' if label == runs[0][0] else ':', alpha=0.9,
                    label=name if label == runs[0][0] else None)
    style(ax)
    ax.set_ylim(0, 1.0)
    ax.set_xlabel('position behind the braked car (0 = the car that stops for 3 s)', fontsize=12)
    ax.set_ylabel('largest speed drop [m/s]', fontsize=12)
    fig.legend(frameon=False, fontsize=11, loc='lower center', ncol=2,
               bbox_to_anchor=(0.5, 0.0))
    ax.set_title('String stability after the same 3 s stop: the drop shrinks along the string only '
                 'with the MPC\n(solid: ' + runs[0][0] + ', dotted: '
                 + ', '.join(l for l, _ in runs[1:]) + ')', loc='left', fontsize=13,
                 color=TEXT, fontweight='bold')
    fig.text(0.01, 0.115, 'IDM only where the ring was steady before the brake.',
             fontsize=9, color=TEXT2)
    fig.tight_layout(rect=(0, 0.13, 1, 1))
    fig.savefig(os.path.join(out, 'string.png'), dpi=160)
    plt.close(fig)


def light_block(r, mode):
    """Metrics over the greens of one mode (the whole cycles red + green)."""
    gs = [(tr, tg) for tr, tg in greens(r) if mode_at(r, tg - 1) == mode and tg - tr > 20]
    ms = [metrics(r, tg, tg + 10) for _, tg in gs]
    return {k: float(np.mean([m[k] for m in ms])) for k in ms[0]}


def last_start(r, mode):
    """Mean start-up delay [s] of the last waiting car over the greens of one mode."""
    q = [queue_startup(r, tg) for tr, tg in greens(r) if mode_at(r, tg - 1) == mode
         and tg - tr > 20]
    q = [x[-1] for x in q if len(x) >= 2]
    return float(np.mean(q)) if q else float('nan')


def fig_sim_vs_real(rows, runs, out, plt):
    """Two figures, one per row in the docs: sim_vs_real_spread.png (speed spread) and
    sim_vs_real_stops.png (time stopped + start of the last waiting car at green)."""
    sims = [l for l, _ in runs if l.startswith('sim')]
    reals = [l for l, _ in runs if not l.startswith('sim')]
    tests = ['one car\nstops 3 s', 'jam', 'green\nlight']
    bars = (('IDM', sims, ORANGE, 0.45, '//', -0.3), ('IDM', reals, ORANGE, 1.0, '', -0.1),
            ('MPC', sims, BLUE, 0.45, '//', 0.1), ('MPC', reals, BLUE, 1.0, '', 0.3))
    from matplotlib.patches import Patch
    h = [Patch(facecolor=ORANGE, alpha=0.45, hatch='//', edgecolor='white'),
         Patch(facecolor=ORANGE), Patch(facecolor=BLUE, alpha=0.45, hatch='//', edgecolor='white'),
         Patch(facecolor=BLUE)]
    names = ['IDM, simulation', 'IDM, lab', 'MPC, simulation', 'MPC, lab']

    def draw(ax, key, lab, ts):
        for mode, labels, c, alpha, hatch, dx in bars:
            for xi, t in enumerate(ts):
                vals = [r[key] for r in rows if r['test'] == t and r['mode'] == mode
                        and r['run'] in labels and key in r]
                if not vals:
                    continue
                ax.bar(xi + dx, np.mean(vals), 0.19, color=c, alpha=alpha, hatch=hatch,
                       edgecolor='white', lw=1.5)
                if len(vals) > 1:
                    ax.scatter([xi + dx] * len(vals), vals, color=TEXT, s=12, zorder=5)
        ax.set_xticks(range(len(ts)))
        ax.set_xticklabels([tests[t] for t in ts], fontsize=11)
        ax.set_ylabel(lab, fontsize=12)
        style(ax)

    sub = (' (simulation ' + ', '.join(sims) + ', lab ' + ', '.join(reals) + '; dots: each lab run)')
    for name, title, panels, ratios in (
            ('sim_vs_real_spread.png', 'Simulation vs lab: speed spread',
             (('spread', 'speed spread [m/s]', [0, 1, 2]),), None),
            ('sim_vs_real_stops.png', 'Simulation vs lab: stops and start-up at the light',
             (('stopped', 'time stopped [%]', [0, 1, 2]),
              ('last_start', 'last waiting car starts\nafter green [s]', [2])), [3, 1.3])):
        fig, axes = plt.subplots(1, len(panels), figsize=(11, 4.6),
                                 gridspec_kw=dict(width_ratios=ratios) if ratios else None)
        axes = np.atleast_1d(axes)
        for ax, (key, lab, ts) in zip(axes, panels):
            draw(ax, key, lab, ts)
        fig.legend(h, names, loc='lower center', ncol=4, frameon=False, fontsize=11.5)
        fig.suptitle(title + sub, x=0.01, ha='left', fontsize=13, fontweight='bold', color=TEXT)
        fig.tight_layout(rect=(0, 0.09, 1, 0.94))
        fig.savefig(os.path.join(out, name), dpi=160)
        plt.close(fig)


def fig_summary(rows, out, plt):
    tests = ['one car stops 3 s\n(40 s after)', 'jam\n(IDM vs MPC on in it)',
             'green light\n(10 s green)']
    fig, axes = plt.subplots(1, 2, figsize=(14, 5))
    for ax, key, lab in ((axes[0], 'spread', 'speed spread [m/s]'),
                         (axes[1], 'stopped', 'time stopped [%]')):
        x = np.arange(len(tests))
        for mode, dx, c in (('IDM', -0.18, ORANGE), ('MPC', 0.18, BLUE)):
            vals = [[r[key] for r in rows if r['test'] == t and r['mode'] == mode] for t in range(3)]
            ax.bar(x + dx, [np.mean(v) for v in vals], 0.34, color=c, label=mode,
                   edgecolor='white', lw=2)
            for xi, v in zip(x, vals):
                ax.scatter([xi + dx] * len(v), v, color=TEXT, s=14, zorder=5)
        ax.set_xticks(x)
        ax.set_xticklabels(tests, fontsize=11)
        ax.set_ylabel(lab, fontsize=12)
        style(ax)
    axes[0].legend(frameon=False, fontsize=12)
    fig.suptitle('IDM vs MPC on the ring, 4 real SVEAs + simulated cars (bars: mean of the runs, '
                 'dots: each run)', x=0.01, ha='left', fontsize=15, fontweight='bold', color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    fig.savefig(os.path.join(out, 'summary.png'), dpi=160)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--run', action='append', required=True, help='label:host bag:cars')
    ap.add_argument('--out', default='present')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 11, 'figure.facecolor': 'white'})

    runs, rows = [], []
    for spec in a.run:
        label, path, cars = spec.split(':')
        r = prepare(path, cars.split(','))
        runs.append((label, r))
        b = fig_brake(r, label, a.out, plt)
        j = fig_jam(r, label, a.out, plt)
        fig_light(r, label, a.out, plt)
        li, lm = light_block(r, 'IDM'), light_block(r, 'MPC')
        li['last_start'], lm['last_start'] = last_start(r, 'IDM'), last_start(r, 'MPC')
        for test, (mi, mm) in enumerate(((b[0], b[1]), j, (li, lm))):
            rows.append(dict(run=label, test=test, mode='IDM', **mi))
            rows.append(dict(run=label, test=test, mode='MPC', **mm))
        print(f'{label}: brake spread IDM {b[0]["spread"]:.2f} MPC {b[1]["spread"]:.2f}; '
              f'jam {j[0]["spread"]:.2f} -> {j[1]["spread"]:.2f}; green stopped IDM '
              f'{li["stopped"]:.0f} % MPC {lm["stopped"]:.0f} %')
    lab = [(l, r) for l, r in runs if not l.startswith('sim')]
    fig_startup(lab, a.out, plt)
    fig_string(lab, a.out, plt)
    fig_summary([r for r in rows if not r['run'].startswith('sim')], a.out, plt)
    if len(lab) < len(runs):
        fig_sim_vs_real(rows, runs, a.out, plt)
    names = ['brake', 'jam', 'green']
    with open(os.path.join(a.out, 'summary.csv'), 'w') as f:
        f.write('run,test,mode,spread,stopped_pct,gap_min,v_mean\n')
        for r in rows:
            f.write(f'{r["run"]},{names[r["test"]]},{r["mode"]},{r["spread"]:.3f},'
                    f'{r["stopped"]:.1f},{r["gap_min"]:.2f},{r["v_mean"]:.3f}\n')
    print('figures in', os.path.abspath(a.out))


if __name__ == '__main__':
    main()

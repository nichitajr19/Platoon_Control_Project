#!/usr/bin/env python3
"""The week-5 ghost-jam test with the MPC: same ring, same slowdown, same IDM parameters.

    python3 ring_mpc_vs_idm.py --out ../../../team3_docs/ring_mpc/vs_idm

Plant, IDM and disturbance as ring_mpc_sim.py (= ring_scan.py, which matched the ROS runs):
7 cars on the r = 2.5 m ring, the simulator actuator with the identified delay, svea_c
capped at 0.2 m/s for 3 s at t = 20 s, v0 = 1.2 m/s, s0 = 0.5 m, b = 1.0.

For each IDM (a, T) of the week-5 slide, every scenario uses the SAME parameters in the MPC
(as floor2 same_spacing:=true): h_safe = T, d_min = s0, a_acc = a, v_ref = v0. The MPC
takes over at t = 10 s (before the slowdown); mpc_late at t = 60 s, inside the jam.

Scenarios
  idm         all the cars IDM (the slide)
  mpc         MPC on the 7 cars, no string-stability constraint
  mpc_pf      + predecessor string-stability bound (ss_mode pf)
  mpc_paper   + string-stability constraints of the paper (ss_mode paper)
  mpc_3of7    MPC on cars 0, 3, 5 only (3 right behind svea_c), the others IDM
  mpc_1of7    MPC on car 3 only, right behind svea_c
  mpc_late    IDM until t = 60 s (the jam is there when T and a make it last), then MPC

Outputs in --out: one figure per scenario in the layout of the slide (<scenario>.png,
three parameter sets side by side), overview.png (every scenario), metrics.csv, metrics.md.
Needs numpy, scipy, osqp, matplotlib.
"""
import argparse
import os

import numpy as np

import ring_mpc_sim as sim
from my_examples.ring_mpc import MPCConfig

PARAMS = [(1.0, 1.5), (1.0, 0.8), (0.5, 1.0)]          # (a, T) of the week-5 slide
V0, S0, B = 1.2, 0.5, 1.0
T_DIST, T_END = 20.0, 135.0
SCEN = {
    'idm':       dict(t_on=None),
    'mpc':       dict(t_on=10.0),
    'mpc_pf':    dict(t_on=10.0, ss='pf'),
    'mpc_paper': dict(t_on=10.0, ss='paper'),
    'mpc_3of7':  dict(t_on=10.0, controlled=[0, 3, 5]),
    'mpc_1of7':  dict(t_on=10.0, controlled=[3]),
    'mpc_late':  dict(t_on=60.0),
}
TITLE = {
    'idm':       'IDM on every car (week 5)',
    'mpc':       'MPC on all 7 cars',
    'mpc_pf':    'MPC on all 7 cars + string stability (predecessor)',
    'mpc_paper': 'MPC on all 7 cars + string stability (paper)',
    'mpc_3of7':  'MPC on 3 of 7 cars (0, 3, 5), the others IDM',
    'mpc_1of7':  'MPC on 1 of 7 cars (the one behind svea_c), the others IDM',
    'mpc_late':  'IDM, then MPC on all 7 cars from 40 s after the slowdown',
}

ORANGE, BLUE, GREEN = '#eb6834', '#2a78d6', '#2f9e5b'
INK, INK2, MUTED, AXIS, SURF = '#0b0b0b', '#52514e', '#898781', '#c3c2b7', '#fcfcfb'


def one(scen, a, T):
    cfg = MPCConfig(v_ref=V0, h_safe=T, d_min=S0, a_acc=a)
    kw = dict(SCEN[scen])
    return sim.run(cfg=cfg, n=7, v0=V0, T=T, a=a, b=B, s0=S0, t_dist=T_DIST, t_end=T_END,
                   **kw)


def summary(r):
    m = sim.metrics(r)
    rec = m['recovery [s]']
    after = r['t'] >= r['t_dist']
    out = {'recovery_s': None if np.isnan(rec) else round(float(rec), 1),
           'mean_speed': round(float(m['mean speed [m/s]']), 3),
           'speed_before': round(float(r['v'][(r['t'] > 15) & (r['t'] < T_DIST)].mean()), 3),
           'stopped_pct': round(float(m['stopped [%]']), 1),
           'min_gap': round(float(m['min gap [m]']), 2),
           'speed_amp': round(float(m['speed amp max']), 2),
           'int_a2': round(float(m['int a^2 [/car/min]']), 2),
           'spread_last30': round(float(m['speed std last 30 s']), 3)}
    if len(r['solve']):
        out['solve_ms_max'] = round(1e3 * float(r['solve'].max()), 1)
        out['solver_fail'] = int((~r['ok']).sum())
    out['min_speed_behind'] = round(float(r['v'][after][:, 3].min()), 2)
    return out


def verdict(s):
    if s['recovery_s'] is None:
        return 'never ends'
    return f'fades in {s["recovery_s"]:.0f} s'


def style(plt):
    plt.rcParams.update({
        'figure.facecolor': SURF, 'axes.facecolor': SURF, 'savefig.facecolor': SURF,
        'axes.edgecolor': AXIS, 'axes.labelcolor': INK2, 'xtick.color': MUTED,
        'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
        'font.size': 12, 'axes.titlesize': 13, 'axes.titleweight': 'bold',
        'axes.titlecolor': INK, 'axes.titlelocation': 'left', 'legend.frameon': False})


def panel(ax, r, s, a, T, first, legend=False):
    tt = r['t'] - r['t_dist']
    n, dc = r['n'], r['dist_car']
    ax.axvspan(0, 3, color=ORANGE, alpha=0.15, lw=0)
    for i in range(n):
        if i != dc:
            ax.plot(tt, r['v'][:, i], color=BLUE, lw=0.8, alpha=0.75)
    ax.plot(tt, r['v'][:, dc], color=ORANGE, lw=1.8)
    if r['t_on'] is not None and r['t_on'] > r['t_dist']:
        ax.axvline(r['t_on'] - r['t_dist'], color=GREEN, ls='--', lw=1.2)
        ax.text(r['t_on'] - r['t_dist'] + 1.5, 1.33, 'MPC on', color=GREEN, fontsize=10)
    ax.set_xlim(-8, T_END - T_DIST)
    ax.set_ylim(-0.03, 1.42)
    ax.set_title(f'a = {a}, T = {T} s · {verdict(s)}', fontsize=12)
    ax.set_xlabel('time from the slowdown [s]')
    if first:
        ax.set_ylabel('speed [m/s]')
    if legend:
        from matplotlib.lines import Line2D
        ax.legend([Line2D([], [], color=BLUE, lw=1), Line2D([], [], color=ORANGE, lw=1.8)],
                  ['the other 6 cars', 'svea_c (slowed down)'], loc='lower right',
                  fontsize=10)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out', default='vs_idm')
    ap.add_argument('--scenarios', nargs='+', default=list(SCEN), choices=list(SCEN))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    style(plt)

    runs, res = {}, {}
    for scen in args.scenarios:
        for a, T in PARAMS:
            r = one(scen, a, T)
            runs[scen, a, T], res[scen, a, T] = r, summary(r)
            print(f'{scen:<10} a={a} T={T}: {verdict(res[scen, a, T])}, '
                  f'mean v {res[scen, a, T]["mean_speed"]:.2f}', flush=True)

    # one figure per scenario, the slide layout
    for scen in args.scenarios:
        fig, axes = plt.subplots(1, 3, figsize=(16, 4.4), sharey=True)
        for j, (a, T) in enumerate(PARAMS):
            panel(axes[j], runs[scen, a, T], res[scen, a, T], a, T, j == 0, legend=j == 0)
        fig.suptitle(TITLE[scen], x=0.01, ha='left', fontsize=15, fontweight='bold', color=INK)
        fig.tight_layout(rect=(0, 0, 1, 0.94))
        fig.savefig(os.path.join(args.out, f'{scen}.png'), dpi=150)
        plt.close(fig)

    # overview: every scenario
    k = len(args.scenarios)
    fig, axes = plt.subplots(k, 3, figsize=(16, 3.1 * k), sharex=True, sharey=True,
                             squeeze=False)
    for row, scen in enumerate(args.scenarios):
        for j, (a, T) in enumerate(PARAMS):
            ax = axes[row, j]
            panel(ax, runs[scen, a, T], res[scen, a, T], a, T, j == 0,
                  legend=(row == 0 and j == 0))
            if row < k - 1:
                ax.set_xlabel('')
        axes[row, 0].annotate(TITLE[scen], (0, 1.22), xycoords='axes fraction', fontsize=13,
                              fontweight='bold', color=INK)
    fig.tight_layout(h_pad=2.6)
    fig.savefig(os.path.join(args.out, 'overview.png'), dpi=120)
    plt.close(fig)

    cols = ['recovery_s', 'speed_before', 'mean_speed', 'stopped_pct', 'min_gap',
            'speed_amp', 'int_a2', 'spread_last30', 'min_speed_behind', 'solve_ms_max',
            'solver_fail']
    with open(os.path.join(args.out, 'metrics.csv'), 'w') as f:
        f.write('scenario,a,T,' + ','.join(cols) + '\n')
        for (scen, a, T), s in res.items():
            f.write(f'{scen},{a},{T},' + ','.join(
                '' if s.get(c) is None else str(s[c]) for c in cols) + '\n')
    with open(os.path.join(args.out, 'metrics.md'), 'w') as f:
        f.write('| scenario | a | T | after the slowdown | v before | mean v | stopped % | '
                'min gap | speed amp | ∫a² /car/min |\n|---|---|---|---|---|---|---|---|---|---|\n')
        for (scen, a, T), s in res.items():
            f.write(f'| {scen} | {a} | {T} | {verdict(s)} | {s["speed_before"]:.2f} | '
                    f'{s["mean_speed"]:.2f} | {s["stopped_pct"]:.1f} | {s["min_gap"]:.2f} | '
                    f'{s["speed_amp"]:.2f} | {s["int_a2"]:.2f} |\n')
    print('figures and tables in', args.out)


if __name__ == '__main__':
    main()

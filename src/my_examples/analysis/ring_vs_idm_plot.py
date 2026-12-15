#!/usr/bin/env python3
"""Figures and metrics of ring_vs_idm_batch.sh: the week-5 ghost-jam test, IDM vs MPC.

    python3 ring_vs_idm_plot.py [--bags bags] [--out ../../../team3_docs/ring_mpc/vs_idm_ros]

Reads bags/vs_<scenario>_a<a>_T<T> (missing runs are skipped). Writes, in --out:
  <scenario>.png   the week-5 slide layout: speed of every car vs time from the slowdown,
                   one panel per IDM (a, T), svea_c in orange
  summary.png      after the slowdown: fades in N s / never, for every scenario and (a, T)
  metrics.csv, metrics.md   ring_metrics.py metrics: recovery, speed and flow, time stopped,
                   a^2, min gap (window: 20 s after the slowdown to the end)
Bag reading as ring_metrics.py (pip mcap mcap-ros2-support, or rosbag2_py in the container).
"""
import argparse
import os

import numpy as np

import ring_metrics as rm
from ring_metrics import plt, BLUE, ORANGE, INK, INK2, MUTED

PARAMS = [('1.0', '1.5'), ('1.0', '0.8'), ('0.5', '1.0')]
SCEN = ['idm', 'mpc', 'mpc_pf', 'mpc_paper', 'mpc_3of7', 'mpc_1of7', 'mpc_late']
TITLE = {
    'idm':       'IDM on every car (week 5)',
    'mpc':       'MPC on all 7 cars',
    'mpc_pf':    'MPC on all 7 cars + string stability (predecessor)',
    'mpc_paper': 'MPC on all 7 cars + string stability (paper)',
    'mpc_3of7':  'MPC on 3 of 7 cars (svea_a, svea_d, svea_f), the others IDM',
    'mpc_1of7':  'MPC on 1 of 7 cars (svea_d, right behind svea_c), the others IDM',
    'mpc_late':  'IDM, then MPC on all 7 cars 40 s after the slowdown',
}
SHORT = {'idm': 'IDM', 'mpc': 'MPC, all 7', 'mpc_pf': 'MPC + SS pf', 'mpc_paper': 'MPC + SS paper',
         'mpc_3of7': 'MPC on 3 of 7', 'mpc_1of7': 'MPC on 1 of 7', 'mpc_late': 'MPC on in the jam'}
GREEN = '#2f9e5b'
T_LATE = 40.0       # [s] after the slowdown: MPC on in mpc_late (ring_vs_idm_batch.sh)


def load(bags, scen, a, T):
    path = os.path.join(bags, f'vs_{scen}_a{a}_T{T}')
    if not os.path.isdir(path):
        return None
    cars, gaps, caps = rm.read_bag(path)
    try:
        car, td, te, cap = rm.disturbance(caps)
    except ValueError as e:                      # e.g. a car missed the go
        print(f'{os.path.basename(path)}: skipped ({e})')
        return None
    t_end = min(d['t'][-1] for d in cars.values())
    return dict(cars=cars, car=car, td=td,
                before=rm.window_metrics(cars, gaps, td - 15, td),
                after=rm.window_metrics(cars, gaps, td + 20, t_end - 1),
                recovery=rm.recovery_time(cars, td), t_end=t_end - td)


def verdict(r):
    return 'never ends' if r['recovery'] is None else f'fades in {r["recovery"]:.0f} s'


def panel(ax, r, a, T, scen, first, legend):
    ax.axvspan(0, 3, color=ORANGE, alpha=0.15, lw=0)
    for c, d in sorted(r['cars'].items()):
        if c != r['car']:
            ax.plot(d['t'] - r['td'], d['v'], color=BLUE, lw=0.8, alpha=0.75)
    d = r['cars'][r['car']]
    ax.plot(d['t'] - r['td'], d['v'], color=ORANGE, lw=1.8)
    if scen == 'mpc_late':
        ax.axvline(T_LATE, color=GREEN, ls='--', lw=1.2)
        ax.text(T_LATE + 1.5, 1.33, 'MPC on', color=GREEN, fontsize=10)
    ax.set_xlim(-8, 115)
    ax.set_ylim(-0.03, 1.42)
    ax.set_title(f'a = {a}, T = {T} s · {verdict(r)}', fontsize=12, loc='left')
    ax.set_xlabel('time from the slowdown [s]')
    if first:
        ax.set_ylabel('speed [m/s]')
    if legend:
        from matplotlib.lines import Line2D
        ax.legend([Line2D([], [], color=BLUE, lw=1), Line2D([], [], color=ORANGE, lw=1.8)],
                  ['the other 6 cars', 'svea_c (slowed down)'], loc='lower right', fontsize=10)


def summary_fig(res, scens, out):
    """Matrix: rows = scenarios, columns = (a, T); text = fades in N s / never + mean speed."""
    fig, ax = plt.subplots(figsize=(12, 0.62 * len(scens) + 1.4))
    ax.set_xlim(0, 3)
    ax.set_ylim(len(scens), 0)
    ax.axis('off')
    for j, (a, T) in enumerate(PARAMS):
        ax.text(j + 0.5, -0.25, f'a = {a}, T = {T} s', ha='center', va='bottom', fontsize=12,
                fontweight='bold', color=INK)
    for i, s in enumerate(scens):
        ax.text(-0.04, i + 0.5, SHORT[s], ha='right', va='center', fontsize=12, color=INK)
        for j, (a, T) in enumerate(PARAMS):
            r = res.get((s, a, T))
            if r is None:
                continue
            never = r['recovery'] is None
            ax.add_patch(plt.Rectangle((j + 0.03, i + 0.08), 0.94, 0.84, lw=0,
                                       color='#f9ece7' if never else '#e7f1fb'))
            ax.text(j + 0.5, i + 0.5, f'{verdict(r)}  ·  {r["after"]["speed"]:.2f} m/s',
                    ha='center', va='center', fontsize=11, color=INK)
    fig.text(0.01, 0.01, 'ROS simulation, 7 cars on the ring, svea_c at 0.2 m/s for 3 s. '
             'Speed = mean speed from 20 s after the slowdown. MPC: h = T, d_min = 0.5, '
             'a_acc = a, v_ref = 1.2.', fontsize=9, color=MUTED)
    fig.tight_layout(rect=(0.12, 0.04, 1, 1))
    fig.savefig(out, dpi=150)
    plt.close(fig)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--bags', default=os.path.join(here, 'bags'))
    ap.add_argument('--out', default=os.path.join(here, '../../../team3_docs/ring_mpc/vs_idm_ros'))
    ap.add_argument('--summary-scens', default='',
                    help='comma-separated scenarios of the extra summary (e.g. idm,mpc,mpc_pf,mpc_3of7,mpc_1of7)')
    ap.add_argument('--summary-name', default='summary_main.png', help='file of the extra summary')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    res = {}
    for s in SCEN:
        for a, T in PARAMS:
            r = load(args.bags, s, a, T)
            if r is not None:
                res[s, a, T] = r
                print(f'{s:<10} a={a} T={T}: {verdict(r)}, after {r["after"]["speed"]:.2f} m/s, '
                      f'stopped {r["after"]["stopped"]:.1f} %', flush=True)
    scens = [s for s in SCEN if any((s, a, T) in res for a, T in PARAMS)]

    for s in scens:
        fig, axes = plt.subplots(1, 3, figsize=(16, 4.4), sharey=True)
        for j, (a, T) in enumerate(PARAMS):
            if (s, a, T) in res:
                panel(axes[j], res[s, a, T], a, T, s, j == 0, j == 0)
            else:
                axes[j].set_title(f'a = {a}, T = {T} s · no run', fontsize=12, loc='left')
        fig.suptitle(TITLE[s], x=0.01, ha='left', fontsize=15, fontweight='bold', color=INK)
        fig.tight_layout(rect=(0, 0, 1, 0.97))
        fig.savefig(os.path.join(args.out, f'{s}.png'), dpi=150)
        plt.close(fig)
    summary_fig(res, scens, os.path.join(args.out, 'summary.png'))
    if args.summary_scens:
        sub = [x for x in args.summary_scens.split(',') if x in scens]
        summary_fig(res, sub, os.path.join(args.out, args.summary_name))

    keys = ['speed', 'flow', 'stopped', 'a2', 'min_gap']
    with open(os.path.join(args.out, 'metrics.csv'), 'w') as f:
        f.write('scenario,a,T,recovery_s,' + ','.join(f'before_{k}' for k in keys) + ','
                + ','.join(f'after_{k}' for k in keys) + '\n')
        for (s, a, T), r in res.items():
            f.write(f'{s},{a},{T},{"" if r["recovery"] is None else round(r["recovery"], 1)},'
                    + ','.join(f'{r["before"][k]:.3f}' for k in keys) + ','
                    + ','.join(f'{r["after"][k]:.3f}' for k in keys) + '\n')
    with open(os.path.join(args.out, 'metrics.md'), 'w') as f:
        f.write('| scenario | a | T | after the slowdown | speed [m/s] | flow [cars/min] | '
                'stopped [%] | a² [/car/min] | min gap [m] |\n|---|---|---|---|---|---|---|---|---|\n')
        for (s, a, T), r in res.items():
            m = r['after']
            f.write(f'| {SHORT[s]} | {a} | {T} | {verdict(r)} | {m["speed"]:.2f} | '
                    f'{m["flow"]:.1f} | {m["stopped"]:.1f} | {m["a2"]:.2f} | {m["min_gap"]:.2f} |\n')
    print('figures and tables in', os.path.abspath(args.out))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Offline test of the centralized ring MPC (my_examples/ring_mpc.py). No ROS.

Plant = ring_scan.py (it matched the ROS runs): N cars on the 15.7 m ring, the
SpeedActuator of the simulator with the identified delay, sim step 0.025 s, control and
V2V at 10 Hz, the IDM of static_path_follower_yuhao.py. Disturbance as ring_test.sh:
svea_c (index 2) capped at 0.2 m/s for 3 s at t = 20 s. While it is capped the MPC does
not command it: it only sees its speed (and assumes it stays constant).

Scenarios
  idm          baseline: IDM a = 0.5, T = 1.0 (the ghost jam that never ends)
  mpc          MPC on all the cars from t = 10 s (before the disturbance)
  mpc_late     IDM until t = 60 s (the jam is already there), then MPC: recovery from a
               jam, the gaps are below d_min when it starts
  mpc_nodelay  as mpc, but the MPC model has no dead time (d = 0)
  mpc_paper    as mpc, with the string-stability constraints of the paper (ss_mode paper)
  mpc_pf       as mpc, with the predecessor string-stability bound (ss_mode pf)
  late_paper, late_pf   as mpc_late with ss_mode paper / pf

--controlled 0,3: the MPC commands only cars 0 and 3, the others keep their IDM (the MPC
predicts them at constant speed).

String-stability metrics (window: 40 s from the disturbance), along the chain behind the
disturbed car (c1 = right behind it, ...):
  speed amp max   max over the chain of  max|v_ci - v_eq| / max|v_dist - v_eq|
  gap amp max     max over c2.. of  max|g_ci - g_eq| / max|g_c1 - g_eq|  (1 = no growth)

    python3 ring_mpc_sim.py                         # the main scenarios, metrics table
    python3 ring_mpc_sim.py --plot ../../../team3_docs/ring_mpc
    python3 ring_mpc_sim.py --scenarios mpc --horizon 30 --v-ref 1.0
    python3 ring_mpc_sim.py --scenarios idm mpc mpc_paper mpc_pf --controlled 0,3

Needs numpy, scipy, osqp (and matplotlib for --plot).
"""
import argparse
import importlib.util
import os
import sys
from dataclasses import replace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))                 # my_examples package
from my_examples.ring_mpc import MPCConfig, RingMPC          # noqa: E402

spec = importlib.util.spec_from_file_location('act', os.path.join(
    HERE, '../../svea_core/svea_core/models/actuation.py'))
act = importlib.util.module_from_spec(spec)
spec.loader.exec_module(act)

L_RING = 2 * np.pi * 2.5
CAR = 0.586
DT = 0.025          # plant step
CTRL = 0.1          # control and V2V period
K_CTRL = int(round(CTRL / DT))

SCENARIOS = {
    'idm':         dict(t_on=None),
    'mpc':         dict(t_on=10.0),
    'mpc_late':    dict(t_on=60.0),
    'mpc_nodelay': dict(t_on=10.0, theta=0.0),
    'mpc_paper':   dict(t_on=10.0, ss='paper'),
    'mpc_pf':      dict(t_on=10.0, ss='pf'),
    'late_paper':  dict(t_on=60.0, ss='paper'),
    'late_pf':     dict(t_on=60.0, ss='pf'),
}
DEFAULT_SCENARIOS = ['idm', 'mpc', 'mpc_late', 'mpc_nodelay']
TITLES = {
    'idm':         'IDM only, no MPC (baseline)',
    'mpc':         'MPC on all the cars from t = -10 s',
    'mpc_late':    'IDM until t = +40 s (jam), then MPC on all the cars',
    'mpc_nodelay': 'MPC on all the cars from t = -10 s, model WITHOUT the dead time',
    'mpc_paper':   'MPC + string stability (paper) from t = -10 s',
    'mpc_pf':      'MPC + string stability (predecessor) from t = -10 s',
    'late_paper':  'IDM until t = +40 s, then MPC + string stability (paper)',
    'late_pf':     'IDM until t = +40 s, then MPC + string stability (predecessor)',
}


def idm_command(gap, v_self, v_lead, v0, T, a, b, s0):
    """IDM speed command of ring_scan.py (integrates its own last command v_self)."""
    ss = s0 + v_self * T + v_self * (v_self - v_lead) / (2 * np.sqrt(a * b))
    acc = a * (1 - (v_self / v0) ** 4) - (a * (ss / max(gap, 1e-6)) ** 2 if gap < 5 else 0)
    return max(0.0, min(v_self + min(acc, a) * CTRL, v0))


def run(t_on=None, theta=None, cfg=None, n=7, v0=1.2, T=1.0, a=0.5, b=1.0, s0=0.5,
        dist_car=2, cap=(0.2, 3.0), t_dist=20.0, t_end=120.0, ss=None, controlled=None):
    """One run. t_on = time the MPC takes over (None = IDM only); ss = string-stability mode
    of the MPC; controlled = indices of the cars the MPC commands (None = all; the others
    keep their IDM). Returns a dict of arrays."""
    acts = [act.SpeedActuator(**act.IDENTIFIED) for _ in range(n)]
    x = (-(L_RING / n) * np.arange(n)) % L_RING    # car i behind car i-1
    v = np.zeros(n)
    u = np.zeros(n)
    vlast = np.zeros(n)                            # IDM: its own last command
    hist = np.zeros((n, 8))                        # commands sent, column 0 the newest
    lead = np.roll(np.arange(n), 1)

    mpc = None
    if t_on is not None:
        cfg = cfg or MPCConfig()
        if theta is not None:
            cfg = replace(cfg, theta=theta)
        if ss is not None:
            cfg = replace(cfg, ss_mode=ss)
        mpc = RingMPC(n, cfg)
    sel = np.ones(n, bool)
    if controlled is not None:
        sel = np.zeros(n, bool)
        sel[list(controlled)] = True

    rec = dict(t=[], v=[], acc=[], gap=[], tc=[], u=[], solve=[], slack=[], ok=[], iters=[],
               ss_slack=[])
    snap_x, snap_v = x.copy(), v.copy()
    mpc_on = False
    for k in range(int(t_end / DT)):
        t = k * DT
        if k % K_CTRL == 0:
            snap_x, snap_v = x.copy(), v.copy()    # V2V snapshot, 10 Hz
            gaps = (snap_x[lead] - snap_x) % L_RING - CAR
            capped = t_dist <= t < t_dist + cap[1]
            if mpc is not None and t >= t_on - 1e-9:
                if not mpc_on:                     # take over from the IDM
                    mpc.set_command_history(hist)
                    mpc_on = True
                ctrl = sel.copy()
                if capped:
                    ctrl[dist_car] = False
                r = mpc.solve(gaps, snap_v, controlled=ctrl,
                              ref_car=dist_car if capped else None)
                u = r.u.copy()
                for i in np.flatnonzero(~sel):     # not MPC: their own IDM
                    u[i] = idm_command(gaps[i], vlast[i], snap_v[lead[i]], v0, T, a, b, s0)
                if capped:
                    u[dist_car] = min(u[dist_car], cap[0]) if not sel[dist_car] else cap[0]
                vlast = u.copy()
                rec['tc'].append(t)
                rec['solve'].append(r.solve_time)
                rec['slack'].append(r.max_slack)
                rec['ss_slack'].append(r.ss_slack)
                rec['ok'].append(r.ok)
                rec['iters'].append(r.iters)
            else:
                for i in range(n):
                    vd = idm_command(gaps[i], vlast[i], snap_v[lead[i]], v0, T, a, b, s0)
                    if i == dist_car and capped:
                        vd = min(vd, cap[0])
                    vlast[i] = vd
                    u[i] = vd
            hist = np.column_stack([u, hist[:, :-1]])
            rec['u'].append(u.copy())
        acc = np.array([acts[i].step(t, u[i], v[i]) for i in range(n)])
        v += acc * DT
        x = (x + v * DT) % L_RING
        rec['t'].append(t)
        rec['v'].append(v.copy())
        rec['acc'].append(acc)
        rec['gap'].append((x[lead] - x) % L_RING - CAR)
    out = {k: np.array(val) for k, val in rec.items()}
    out['n'], out['t_dist'], out['t_on'], out['dist_car'] = n, t_dist, t_on, dist_car
    return out


def recovery_time(t, v, t_from, tol=0.05, hold=10.0):
    """Seconds after t_from until all the speeds stay within tol of their mean for hold s."""
    spread = np.abs(v - v.mean(axis=1, keepdims=True)).max(axis=1) < tol
    i0 = np.searchsorted(t, t_from)
    need = int(hold / DT)
    run_len = 0
    for i in range(i0, len(t)):
        run_len = run_len + 1 if spread[i] else 0
        if run_len >= need:
            return t[i - need + 1] - t_from
    return float('nan')


def ss_metrics(r, window=40.0):
    """Amplification of the disturbance along the chain behind the disturbed car."""
    t, v, g, n, dc = r['t'], r['v'], r['gap'], r['n'], r['dist_car']
    pre = (t >= r['t_dist'] - 5.0) & (t < r['t_dist'])
    w = (t >= r['t_dist']) & (t < r['t_dist'] + window)
    v_eq = v[pre].mean()
    g_eq = L_RING / n - CAR
    chain = [(dc + k) % n for k in range(1, n)]
    dv = np.abs(v[w] - v_eq).max(axis=0)
    dg = np.abs(g[w] - g_eq).max(axis=0)
    return {'speed amp max': max(dv[c] for c in chain) / max(dv[dc], 1e-6),
            'gap amp max': max(dg[c] for c in chain[1:]) / max(dg[chain[0]], 1e-6)}


def metrics(r):
    t, v, a, g, n = r['t'], r['v'], r['acc'], r['gap'], r['n']
    m = t >= r['t_dist']
    dur = t[m][-1] - t[m][0]
    vm = v[m].mean()
    out = {
        'mean speed [m/s]': vm,
        'flow [cars/min]': n * vm / L_RING * 60,
        'stopped [%]': 100 * (v[m] < 0.05).mean(),
        'int a^2 [/car/min]': (a[m] ** 2).sum() * DT / n / (dur / 60),
        'min gap [m]': g[m].min(),
        'speed std last 30 s': v[t >= t[-1] - 30].std(axis=0).mean(),
        'recovery [s]': recovery_time(t, v, r['t_dist'] + 3.0),
    }
    out.update(ss_metrics(r))
    if len(r['solve']):
        out['solve mean / max [ms]'] = (1e3 * r['solve'].mean(), 1e3 * r['solve'].max())
        out['max slack [m]'] = np.nanmax(r['slack'])
        out['solver failures'] = int((~r['ok']).sum())
        out['max ss slack [m]'] = float(np.max(r['ss_slack']))
    return out


def fmt(val):
    if isinstance(val, tuple):
        return ' / '.join(f'{x:.1f}' for x in val)
    if isinstance(val, int):
        return str(val)
    return f'{val:.2f}'


def plot(runs, out_dir, file_name='ring_mpc_speeds_gaps.png'):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    os.makedirs(out_dir, exist_ok=True)
    names = list(runs)
    fig, axes = plt.subplots(len(names), 2, figsize=(13, 2.6 * len(names)),
                             sharex=True, squeeze=False)
    for row, name in enumerate(names):
        r = runs[name]
        tt = r['t'] - r['t_dist']
        for i in range(r['n']):
            c = 'tab:orange' if i == r['dist_car'] else 'tab:blue'
            lw = 1.6 if i == r['dist_car'] else 0.9
            axes[row, 0].plot(tt, r['v'][:, i], color=c, lw=lw, alpha=0.85)
            axes[row, 1].plot(tt, r['gap'][:, i], color=c, lw=lw, alpha=0.85)
        axes[row, 1].axhline(MPCConfig().d_min, color='k', ls=':', lw=1)
        for ax in axes[row]:
            ax.axvspan(0, 3, color='tab:orange', alpha=0.12)
            if r['t_on'] is not None:
                ax.axvline(r['t_on'] - r['t_dist'], color='tab:green', ls='--', lw=1)
            ax.grid(alpha=0.3)
        axes[row, 0].set_title(TITLES.get(name, name), loc='left', fontsize=10)
        axes[row, 0].set_ylabel('speed [m/s]')
        axes[row, 1].set_ylabel('gap [m]')
        axes[row, 0].set_ylim(-0.05, 1.45)
    axes[-1, 0].set_xlabel('time after the disturbance [s]')
    axes[-1, 1].set_xlabel('time after the disturbance [s]')
    from matplotlib.lines import Line2D
    fig.legend([Line2D([], [], color='tab:orange', lw=1.6), Line2D([], [], color='tab:blue'),
                Line2D([], [], color='tab:green', ls='--'), Line2D([], [], color='k', ls=':')],
               ['svea_c, the disturbed car (3 s at 0.2 m/s, shaded)', 'the other 6 cars',
                'MPC switched on', 'd_min'], loc='upper center', ncol=4, frameon=False,
               bbox_to_anchor=(0.5, 0.985))
    fig.suptitle('7 cars on the ring. Colors = which car, not which controller: '
                 'in each row all the cars use the controller named in the row title', y=0.998)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    path = os.path.join(out_dir, file_name)
    fig.savefig(path, dpi=130)
    print('saved', path)


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--scenarios', nargs='+', default=DEFAULT_SCENARIOS, choices=list(SCENARIOS))
    p.add_argument('--controlled', default='',
                   help='indices of the cars the MPC commands, e.g. 0,3 (default: all)')
    p.add_argument('--ss-gamma', type=float, default=None, help='default: 0.45 paper, 0.9 pf')
    p.add_argument('--ss-eps', type=float, default=MPCConfig.ss_eps)
    p.add_argument('--ss-rho', type=float, default=MPCConfig.ss_rho)
    p.add_argument('--horizon', type=int, default=MPCConfig.horizon)
    p.add_argument('--v-ref', type=float, default=MPCConfig.v_ref)
    p.add_argument('--n', type=int, default=7)
    p.add_argument('--t-end', type=float, default=120.0)
    p.add_argument('--plot', metavar='DIR', help='save the figures in DIR')
    p.add_argument('--plot-name', default='ring_mpc_speeds_gaps.png', help='file name of the figure')
    args = p.parse_args()

    cfg = MPCConfig(horizon=args.horizon, v_ref=args.v_ref, ss_gamma=args.ss_gamma,
                    ss_eps=args.ss_eps, ss_rho=args.ss_rho)
    controlled = [int(x) for x in args.controlled.split(',') if x.strip()] or None
    runs = {}
    for name in args.scenarios:
        runs[name] = run(cfg=cfg, n=args.n, t_end=args.t_end, controlled=controlled,
                         **SCENARIOS[name])

    res = {name: metrics(r) for name, r in runs.items()}
    keys = list(dict.fromkeys(k for m in res.values() for k in m))
    w = max(len(k) for k in keys)
    print(f'{"":{w}}  ' + '  '.join(f'{nm:>14}' for nm in res))
    for k in keys:
        print(f'{k:{w}}  ' + '  '.join(f'{fmt(m[k]) if k in m else "-":>14}'
                                       for m in res.values()))
    if args.plot:
        plot(runs, args.plot, args.plot_name)


if __name__ == '__main__':
    main()

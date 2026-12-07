#!/usr/bin/env python3
"""Offline platoon test of the straight MPC (my_examples/straight_mpc.py) with and without
string stability. No ROS, no traffic lights.

Plant as ring_mpc_sim.py: SpeedActuator with the identified delay, sim step 0.025 s, control
and V2V at 10 Hz. N cars on an open lane, 1.5 m gaps, 1.2 m/s. Disturbance: the leader (car 0)
is capped at 0.2 m/s for 3 s at t = 10 s; while capped the MPC does not command it.

Scenarios
  idm        every follower runs the IDM of the follower node (a = 0.5, T = 1.0)
  mpc        straight MPC on all the cars (the leader too, except while capped)
  mpc_paper  + string stability, ss_mode paper
  mpc_pf     + string stability, ss_mode pf

Metrics (40 s from the disturbance), along the platoon:
  speed amp max   max over the followers of max|v_i - v_eq| / max|v_0 - v_eq|
  gap amp max     max over cars 2.. of max|g_i - g_eq| / max|g_1 - g_eq|  (< 1 = attenuated)
  gap amp tail    the same for the last car

    python3 straight_mpc_sim.py
    python3 straight_mpc_sim.py --n 5 --scenarios mpc mpc_pf --ss-gamma 0.7
"""
import argparse
import importlib.util
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from my_examples.straight_mpc import StraightMPC, StraightMPCConfig  # noqa: E402

spec = importlib.util.spec_from_file_location('act', os.path.join(
    HERE, '../../svea_core/svea_core/models/actuation.py'))
act = importlib.util.module_from_spec(spec)
spec.loader.exec_module(act)

CAR = 0.586
DT = 0.025
CTRL = 0.1
K_CTRL = int(round(CTRL / DT))
SCENARIOS = {'idm': None, 'mpc': 'off', 'mpc_paper': 'paper', 'mpc_pf': 'pf'}


def idm_command(gap, v_self, v_lead, v0, T, a, b, s0):
    ss = s0 + v_self * T + v_self * (v_self - v_lead) / (2 * np.sqrt(a * b))
    acc = a * (1 - (v_self / v0) ** 4) - (a * (ss / max(gap, 1e-6)) ** 2 if gap < 5 else 0)
    return max(0.0, min(v_self + min(acc, a) * CTRL, v0))


def run(ss=None, n=7, v0=1.2, gap0=1.5, T=1.0, a=0.5, b=1.0, s0=0.5, cap=(0.2, 3.0),
        t_dist=10.0, t_end=50.0, cfg_kw=None):
    """ss = None: IDM; otherwise the straight MPC with ss_mode = ss."""
    acts = [act.SpeedActuator(**act.IDENTIFIED) for _ in range(n)]
    x = -np.arange(n) * (CAR + gap0)
    v = np.full(n, v0)
    for ac in acts:                                   # start at the cruise speed
        ac.step(0.0, v0, v0)
    u = np.full(n, v0)
    vlast = u.copy()
    mpc = None
    if ss is not None:
        mpc = StraightMPC(n, StraightMPCConfig(gap_ref=gap0, v_ref=v0, ss_mode=ss,
                                               **(cfg_kw or {})))
        mpc.z = np.full((n, mpc.d), v0)
        mpc.last_u = np.full(n, v0)
    rec = dict(t=[], v=[], gap=[], solve=[], ok=[], ss_slack=[])
    for k in range(int(t_end / DT)):
        t = k * DT
        if k % K_CTRL == 0:
            capped = t_dist <= t < t_dist + cap[1]
            gaps = np.r_[np.inf, x[:-1] - x[1:] - CAR]
            if mpc is None:
                u[0] = cap[0] if capped else v0
                for i in range(1, n):
                    u[i] = idm_command(gaps[i], vlast[i], v[i - 1], v0, T, a, b, s0)
            else:
                ctrl = np.ones(n, bool)
                ctrl[0] = not capped
                hold = v.copy()
                if capped:
                    hold[0] = cap[0]
                r = mpc.solve(x, v, [], controlled=ctrl, v_hold=hold)
                u = r.u.copy()
                rec['solve'].append(r.solve_time)
                rec['ok'].append(r.ok)
                rec['ss_slack'].append(r.ss_slack)
            vlast = u.copy()
        acc = np.array([acts[i].step(t, u[i], v[i]) for i in range(n)])
        v = v + acc * DT
        x = x + v * DT
        rec['t'].append(t)
        rec['v'].append(v.copy())
        rec['gap'].append(x[:-1] - x[1:] - CAR)
    out = {key: np.array(val) for key, val in rec.items()}
    out.update(n=n, t_dist=t_dist)
    return out


def metrics(r, window=40.0):
    t, v, g = r['t'], r['v'], r['gap']
    pre = (t >= r['t_dist'] - 3.0) & (t < r['t_dist'])
    w = (t >= r['t_dist']) & (t < r['t_dist'] + window)
    v_eq = v[pre].mean(axis=0)
    g_eq = g[pre].mean(axis=0)
    dv = np.abs(v[w] - v_eq).max(axis=0)
    dg = np.abs(g[w] - g_eq).max(axis=0)          # dg[i-1] = gap of car i
    out = {'min gap [m]': g[w].min(),
           'speed amp max': dv[1:].max() / max(dv[0], 1e-6),
           'gap amp max': dg[1:].max() / max(dg[0], 1e-6),
           'gap amp tail': dg[-1] / max(dg[0], 1e-6),
           'max |gap err| [m]': dg.max()}
    if len(r['solve']):
        out['solve mean / max [ms]'] = (1e3 * r['solve'].mean(), 1e3 * r['solve'].max())
        out['solver failures'] = int((~r['ok']).sum())
        out['max ss slack [m]'] = float(r['ss_slack'].max())
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--scenarios', nargs='+', default=list(SCENARIOS), choices=list(SCENARIOS))
    p.add_argument('--n', type=int, default=7)
    p.add_argument('--t-end', type=float, default=50.0)
    p.add_argument('--ss-gamma', type=float, default=None)
    p.add_argument('--ss-eps', type=float, default=StraightMPCConfig.ss_eps)
    p.add_argument('--ss-rho', type=float, default=StraightMPCConfig.ss_rho)
    args = p.parse_args()
    kw = dict(ss_gamma=args.ss_gamma, ss_eps=args.ss_eps, ss_rho=args.ss_rho)
    res = {nm: metrics(run(SCENARIOS[nm], n=args.n, t_end=args.t_end, cfg_kw=kw))
           for nm in args.scenarios}
    keys = list(dict.fromkeys(k for m in res.values() for k in m))
    w = max(len(k) for k in keys)
    print(f'{"":{w}}  ' + '  '.join(f'{nm:>14}' for nm in res))
    for k in keys:
        cells = []
        for m in res.values():
            val = m.get(k)
            if val is None:
                cells.append('-')
            elif isinstance(val, tuple):
                cells.append(' / '.join(f'{x:.1f}' for x in val))
            elif isinstance(val, int):
                cells.append(str(val))
            else:
                cells.append(f'{val:.2f}')
        print(f'{k:{w}}  ' + '  '.join(f'{c:>14}' for c in cells))


if __name__ == '__main__':
    main()

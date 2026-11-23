#!/usr/bin/env python3
"""Offline check of the simulated actuation (svea_core/models/actuation.py).

    python3 check_actuation.py

No ROS needed. Runs speed steps through SpeedActuator at the simulator rate
(40 Hz) and fits theta and tau with the same least squares as step_fit.py.
The fitted values must match the ones put in the model.
"""
import importlib.util
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import step_fit as sf  # noqa: E402

# load actuation.py directly: the svea_core package needs rclpy
spec = importlib.util.spec_from_file_location(
    'actuation', os.path.join(HERE, '../../svea_core/svea_core/models/actuation.py'))
act = importlib.util.module_from_spec(spec)
spec.loader.exec_module(act)

SIM_DT = 0.025   # sim_svea.py time_step


def run(model, schedule, v0=0.0):
    """Speed on the sf.DT grid for a list of (command, duration) segments."""
    a = act.SpeedActuator(**model)
    t, v, ts, vs, us = 0.0, v0, [], [], []
    for u, dur in schedule:
        for _ in range(int(round(dur / SIM_DT))):
            acc = a.step(t, u, v)
            ts.append(t); vs.append(v); us.append(u)
            v += acc * SIM_DT
            t += SIM_DT
    grid = np.arange(0.0, ts[-1], sf.DT)
    return grid, np.interp(grid, ts, vs), np.interp(grid, ts, us)


def fit(t, v, t_step, v0, v1):
    seg = v[(t >= t_step) & (t < t_step + sf.FIT_WINDOW)]
    return sf.fit_step(seg, v0, v1)


def check(name, got, want, tol):
    ok = abs(got - want) <= tol
    print(f"  {name:28s} {got:5.2f} s  (expected {want:.2f} +- {tol:.2f})  {'OK' if ok else 'FAIL'}")
    return ok


def main():
    ok = True
    real = dict(act.IDENTIFIED)
    tol = SIM_DT + 0.02   # one sim step + the 0.02 s grid of the fit

    print("model 'real':", real)
    # from standstill: theta_still; while moving (up and down): theta
    t, v, _ = run(real, [(0.0, 1.0), (0.5, 4.0), (0.8, 4.0), (0.5, 4.0)])
    th, ta, _ = fit(t, v, 1.0, 0.0, 0.5)
    ok &= check('up from standstill: theta', th, real['theta_still'], tol)
    ok &= check('up from standstill: tau', ta, real['tau'], tol)
    th, ta, _ = fit(t, v, 5.0, 0.5, 0.8)
    ok &= check('up while moving: theta', th, real['theta'], tol)
    ok &= check('up while moving: tau', ta, real['tau'], tol)
    th, ta, _ = fit(t, v, 9.0, 0.8, 0.5)
    ok &= check('down while moving: theta', th, real['theta'], tol)
    ok &= check('down while moving: tau', ta, real['tau'], tol)

    # braking limit: 0.8 -> 0 must not decelerate faster than a_dec
    t, v, _ = run(real, [(0.8, 0.0), (0.0, 3.0)], v0=0.8)
    a_min = float(np.min(np.diff(v) / sf.DT))
    print(f"  {'braking 0.8 -> 0: max decel':28s} {-a_min:5.2f} m/s2 (limit {real['a_dec']:.2f})  "
          f"{'OK' if -a_min <= real['a_dec'] + 1e-6 else 'FAIL'}")
    ok &= -a_min <= real['a_dec'] + 1e-6

    # stop then restart quickly: no old command replayed (speed never goes up while stopping)
    t, v, _ = run(real, [(0.0, 0.5), (0.5, 4.0), (0.0, 3.0)])
    after = v[t > 4.5 + real['theta'] + SIM_DT]
    rebound = bool(np.any(np.diff(after) > 1e-9))
    print(f"  {'stop: no replay of old cmd':28s} {'OK' if not rebound else 'FAIL'}")
    ok &= not rebound

    # ideal model = the original simulator (no dead time, tau 0.1)
    ideal = dict(theta=0.0, theta_still=0.0, tau=0.1)
    t, v, _ = run(ideal, [(0.0, 1.0), (0.5, 3.0)])
    th, ta, _ = fit(t, v, 1.0, 0.0, 0.5)
    print("model 'ideal':", ideal)
    ok &= check('up from standstill: theta', th, 0.0, tol)
    ok &= check('up from standstill: tau', ta, 0.1, tol)

    print('\nALL OK' if ok else '\nSOME CHECKS FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

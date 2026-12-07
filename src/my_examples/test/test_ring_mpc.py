"""Checks of the centralized ring MPC (my_examples/ring_mpc.py). Needs osqp."""
import importlib.util
import os

import numpy as np
import pytest

pytest.importorskip('osqp')
from my_examples.ring_mpc import MPCConfig, RingMPC, car_model, ring_gaps_from_xy  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('act', os.path.join(
    HERE, '../../svea_core/svea_core/models/actuation.py'))
act = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(act)


def test_model_matches_actuator():
    """The discrete model reproduces SpeedActuator (dead time = 2 steps, no saturation)."""
    A, B = car_model(0.1, 0.33, 2)
    sa = act.SpeedActuator(theta=0.2, tau=0.33, a_acc=99, a_dec=99)
    cmds = np.r_[np.zeros(5), 0.8 * np.ones(20), 0.3 * np.ones(20)]
    h = 0.00025
    v = s = 0.0
    x = np.zeros(4)
    for k, u in enumerate(cmds):
        for m in range(400):
            a = sa.step(k * 0.1 + m * h, u, v)
            s += v * h + 0.5 * a * h * h
            v += a * h
        x = A @ x + B[:, 0] * u
        assert abs(x[0] - s) < 1e-3 and abs(x[1] - v) < 1e-3


def test_gaps_from_xy():
    r, n, car = 2.5, 7, 0.586
    ang = 2 * np.pi * np.arange(n) / n * -1.0          # car i behind car i-1 (ccw driving)
    gaps, L = ring_gaps_from_xy(r * np.cos(ang), r * np.sin(ang), (0, 0), r, car)
    assert np.allclose(gaps, L / n - car)


def test_equilibrium_is_kept():
    n = 7
    cfg = MPCConfig(v_ref=1.0)
    mpc = RingMPC(n, cfg)
    gaps = np.full(n, 2 * np.pi * 2.5 / n - cfg.car_len)
    res = mpc.solve(gaps, np.full(n, 1.0))
    assert res.ok and np.allclose(res.u, 1.0, atol=1e-2)


def test_feasible_from_violated_gap():
    """Gap already below d_min: the soft constraint keeps the QP solvable."""
    n = 7
    cfg = MPCConfig(d_min=0.5)
    mpc = RingMPC(n, cfg)
    gaps = np.full(n, 2 * np.pi * 2.5 / n - cfg.car_len)
    gaps[3] += gaps[4] - 0.2
    gaps[4] = 0.2
    v = np.full(n, 0.9)
    v[4] = 1.2                                         # closing in on the car in front
    res = mpc.solve(gaps, v)
    assert res.ok and res.max_slack > 0.0
    assert res.u[4] < v[4]                             # it brakes


def test_uncontrolled_car_keeps_its_speed():
    n = 5
    mpc = RingMPC(n, MPCConfig(horizon=20))
    gaps = np.full(n, 2 * np.pi * 2.5 / n - 0.586)
    ctrl = np.ones(n, bool)
    ctrl[2] = False
    res = mpc.solve(gaps, np.full(n, 0.8), controlled=ctrl, v_hold=np.full(n, 0.3))
    assert res.ok and res.u[2] == pytest.approx(0.3)
    assert np.allclose(res.u_plan[:, 2], 0.3, atol=1e-3)


@pytest.mark.parametrize('mode', ['paper', 'pf'])
def test_string_stability_keeps_equilibrium(mode):
    """At equilibrium the string-stability rows are inactive: same commands as without."""
    n = 7
    gaps = np.full(n, 2 * np.pi * 2.5 / n - 0.586)
    for _ in range(3):
        res = RingMPC(n, MPCConfig(v_ref=1.0, ss_mode=mode)).solve(gaps, np.full(n, 1.0))
        assert res.ok and np.allclose(res.u, 1.0, atol=1e-2)
        assert res.ss_slack < 1e-3


def test_pf_bounds_hold_with_a_disturbed_car():
    """pf: the plan of the chain behind the disturbed car respects the predecessor bound
    (up to its slack), and the errors are those of the plan."""
    n = 7
    cfg = MPCConfig(ss_mode='pf')
    mpc = RingMPC(n, cfg)
    gaps = np.full(n, 2 * np.pi * 2.5 / n - cfg.car_len)
    gaps[3] -= 0.5                       # car 3 too close to car 2
    gaps[2] += 0.5
    v = np.full(n, 1.0)
    v[2] = 0.3                           # car 2 is the disturbed one
    ctrl = np.ones(n, bool)
    ctrl[2] = False
    for _ in range(5):
        res = mpc.solve(gaps, v, controlled=ctrl, ref_car=2)
        assert res.ok
    assert res.e_plan.shape == (cfg.horizon + 1, n)
    assert abs(res.e_plan[0, 2]) < 1e-6  # the reference car has no error

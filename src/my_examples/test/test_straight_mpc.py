"""Checks of the straight MPC stop lines (my_examples/straight_mpc.py). Needs osqp.

The cases are the bugs found offline (5 cars, 1.5 m gaps): a red line too close to
stop before it made the QP infeasible at every step, and the fallback sent u = v
(or u = 0) to every car. robust_stop=False keeps the original behaviour; the tests
on it only document it.
"""
import numpy as np
import pytest

pytest.importorskip('osqp')
from my_examples.ring_mpc import car_model  # noqa: E402
from my_examples.straight_mpc import StraightMPC, StraightMPCConfig  # noqa: E402

L = 0.586
N = 5
GAP = 1.5


def platoon():
    return np.array([-(L + GAP) * i for i in range(N)], float)


def make(robust=True, **kw):
    return StraightMPC(N, StraightMPCConfig(gap_ref=GAP, robust_stop=robust, **kw))


def test_original_red_too_close_is_infeasible():
    """Documents the original behaviour: infeasible, u = v sent to every car."""
    mpc = make(robust=False)
    res = mpc.solve(platoon(), np.full(N, 1.2), [(1.0, True)])
    assert not res.ok and res.valid
    assert np.allclose(res.u, 1.2)


@pytest.mark.parametrize('line', [3.0, 1.0, 0.6])
def test_red_ahead_is_feasible_and_brakes(line):
    mpc = make()
    res = mpc.solve(platoon(), np.full(N, 1.2), [(line, True)])
    assert res.ok and res.valid
    assert res.u[0] < 1.0                      # the first car brakes
    assert np.all(res.u[1:] > 0.5)             # the others are not stopped by its line


def test_stopped_close_to_line_stays_stopped():
    """Car stopped with its center 0.4 m before a red line: it must not move on."""
    mpc = make()
    v = np.zeros(N)
    res = mpc.solve(platoon(), v, [(0.4, True)])
    assert res.ok and res.valid
    assert res.u[0] < 0.05
    assert np.all(res.v_plan[:, 0] < 0.05)


def test_yellow_dilemma_zone_passes_and_keeps_passing_on_red():
    mpc = make()
    s = platoon()
    res = mpc.solve(s, np.full(N, 1.2), [(1.0, True, True)])    # yellow, too close to stop
    assert res.ok and res.u[0] > 1.0
    assert 1.0 in mpc.passing[0] and not mpc.passing[1]         # the second car stops
    # the light turns red while the first car is still before the line: it keeps going
    res = mpc.solve(s + 0.12, np.full(N, 1.2), [(1.0, True, False)])
    assert res.ok and res.u[0] > 1.0


def test_yellow_far_away_stops():
    mpc = make()
    res = mpc.solve(platoon(), np.full(N, 1.2), [(3.0, True, True)])
    assert res.ok and res.u[0] < 1.0 and not mpc.passing[0]


def simulate(mpc, s, v, light, red_steps, steps):
    """Closed loop with the MPC model as the plant; red for red_steps, then green.
    Returns the final states, the furthest front bumper of each car during the red,
    the lowest speed of each car during the red and the invalid results."""
    A, B = car_model(mpc.cfg.dt, mpc.cfg.tau, mpc.d)
    x = np.zeros((N, mpc.nx))
    x[:, 0], x[:, 1], x[:, 2:] = s, v, v[:, None]
    front, v_min, n_invalid = np.full(N, -np.inf), v.copy(), 0
    for k in range(steps):
        red = k < red_steps
        res = mpc.solve(x[:, 0], x[:, 1], [(light, red)])
        n_invalid += not res.valid
        for i in range(N):
            x[i] = A @ x[i] + B[:, 0] * res.u[i]
        assert np.all(np.diff(-x[:, 0]) > L)    # no collision
        if red:
            front = np.maximum(front, x[:, 0] + L / 2)
            v_min = np.minimum(v_min, x[:, 1])
    return x, front, v_min, n_invalid


def test_closed_loop_red_then_green():
    mpc = make()
    x, front, _, n_invalid = simulate(mpc, platoon(), np.full(N, 1.2), light=3.0,
                                      red_steps=60, steps=160)
    assert n_invalid == 0
    assert np.all(front <= 3.0)                # nobody crosses the red line
    assert np.all(x[:, 0] > 3.0)               # after the green everybody went through


def test_closed_loop_red_too_close():
    """Red at 0.6 m at 1.2 m/s: the first car cannot stop before the line. It brakes as
    hard as the model allows, then, past the line, goes on; the others stop."""
    mpc = make()
    _, front, v_min, n_invalid = simulate(mpc, platoon(), np.full(N, 1.2), light=0.6,
                                          red_steps=60, steps=80)
    assert n_invalid == 0
    assert v_min[0] < 0.9                      # the first car braked
    assert np.all(front[1:] <= 0.6)            # the others stopped before the line
    assert v_min[1] < 0.05                     # the second one stopped (the queue behind still creeps)


class _Fail:
    """Stands in for the OSQP result of a failed solve."""
    class info:
        status = 'primal infeasible'
        iter = 0
    x = None


def test_failure_without_plan_is_not_published(monkeypatch):
    import osqp
    monkeypatch.setattr(osqp.OSQP, 'solve', lambda self: _Fail())
    res = make().solve(platoon(), np.full(N, 1.2), [])
    assert not res.ok and not res.valid


def test_failures_in_a_row_stop_publishing(monkeypatch):
    import osqp
    mpc = make(max_fail=5)
    assert mpc.solve(platoon(), np.full(N, 1.2), []).valid     # a real plan first
    monkeypatch.setattr(osqp.OSQP, 'solve', lambda self: _Fail())
    valid = [mpc.solve(platoon(), np.full(N, 1.2), []).valid for _ in range(7)]
    assert valid == [True] * 5 + [False] * 2   # 5 shifted plans, then nothing


@pytest.mark.parametrize('mode', ['paper', 'pf'])
def test_string_stability_straight(mode):
    """Equilibrium unchanged; with a slow leader the solver works and car 0 is the reference."""
    mpc = make(ss_mode=mode)
    res = mpc.solve(platoon(), np.full(N, 1.2), [])
    assert res.ok and np.allclose(res.u, 1.2, atol=3e-2) and res.ss_slack < 1e-3
    v = np.full(N, 1.2)
    v[0] = 0.3
    ctrl = np.ones(N, bool)
    ctrl[0] = False
    for _ in range(5):
        res = mpc.solve(platoon(), v, [], controlled=ctrl)
        assert res.ok and res.valid
    assert np.allclose(res.e_plan[:, 0], 0.0)

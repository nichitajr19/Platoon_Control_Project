"""Checks of the experiment schedule and the fleet state (my_examples/fleet_cmd.py)."""
import json

import pytest

from my_examples.fleet_cmd import FleetApplier, make_state, parse_schedule, state_at

DOC = {'cars': ['a', 'b', 'svea7'],
       'steps': [{'at': 0, 'event': 'cruise', 'mpc': False, 'v_ref': 1.2},
                 {'at': 40, 'event': 'brake', 'cap': {'b': 0.0}, 'for': 3},
                 {'at': 100, 'event': 'mpc_on', 'mpc': True},
                 {'at': 150, 'event': 'pf', 'ss': 'pf', 'controlled': ['a', 'svea7']},
                 {'at': 200, 'event': 'end', 'stop': True, 'end': True}]}


def test_schedule_and_states():
    cars, steps = parse_schedule(DOC)
    assert cars == ['a', 'b', 'svea7']
    assert [p['event'] for _, p in steps] == ['cruise', 'brake', 'brake_release', 'mpc_on',
                                              'pf', 'end']
    assert state_at(steps, 41)['caps'] == {'b': 0.0}
    assert state_at(steps, 44)['caps'] == {}
    s = state_at(steps, 160)
    assert s['mpc'] == {'enabled': True, 'ss_mode': 'pf', 'ss_gamma': None,
                        'controlled': ['a', 'svea7']}
    assert s['v_ref'] == 1.2 and not s['end']
    end = state_at(steps, 200)
    assert end['end'] and end['caps'] == {'a': 0.0, 'b': 0.0, 'svea7': 0.0}


@pytest.mark.parametrize('bad', [{'steps': []}, {'steps': [{'event': 'x'}]},
                                 {'steps': [{'at': 0, 'speed': 1}]},
                                 {'steps': [{'at': 0, 'ss': 'fast'}]},
                                 {'steps': [{'at': 0, 'for': 3}]},
                                 {'steps': [{'at': 0, 'stop': True}]}])
def test_bad_schedules(bad):
    with pytest.raises(ValueError):
        parse_schedule(bad)


def msgs(steps, times, run='r1', t0=1000.0):
    return [make_state(state_at(steps, t), run, k, t, stamp=t0 + t) for k, t in enumerate(times)]


def test_applier_only_changes():
    _, steps = parse_schedule(DOC)
    app = FleetApplier({'b': 'b', 'svea7': 'self'})
    m = msgs(steps, [0, 1, 40, 41, 43, 100, 150])
    acts = [app.update(x, t_rx=1000.0 + t) for x, t in zip(m, [0, 1, 40, 41, 43, 100, 150])]
    assert ('v_ref', 1.2) in acts[0] and ('mpc_enable', False) in acts[0]
    assert acts[1] == []                                  # nothing changed
    assert ('cap', 'b', 0.0, 'b') in acts[2]
    assert acts[3] == []
    assert ('cap', 'b', -1.0, 'b') in acts[4]             # released after 3 s
    assert ('mpc_enable', True) in acts[5]
    cfg = [a for a in acts[6] if a[0] == 'mpc_config'][0][1]
    assert cfg == {'ss_mode': 'pf', 'controlled': ['a', 'svea7']}


def test_applier_loss_and_reorder():
    """Any later message gives the right state; older or repeated ones change nothing."""
    _, steps = parse_schedule(DOC)
    app = FleetApplier({'b': 'b'})
    m = msgs(steps, [0, 41, 101])
    acts = app.update(m[2], t_rx=1101.0)                  # the first two were lost
    assert ('mpc_enable', True) in acts and not any(a[0] == 'cap' for a in acts)
    assert app.update(m[1], t_rx=1101.5) == []            # older seq
    assert app.update(m[2], t_rx=1101.5) == []            # repeated


def test_applier_old_and_new_run():
    _, steps = parse_schedule(DOC)
    app = FleetApplier({'svea7': 'self'})
    old = make_state(state_at(steps, 200), 'old', 5, 200, stamp=900.0)
    assert app.update(old, t_rx=1000.0) == []             # FleetMQ delivers the last run again
    end = make_state(state_at(steps, 200), 'r2', 0, 200, stamp=1000.0)
    assert ('cap', 'self', 0.0, 'svea7') in app.update(end, t_rx=1000.1)
    again = make_state(state_at(steps, 0), 'r3', 0, 0, stamp=1001.0)
    acts = app.update(again, t_rx=1001.1)                 # a new run applies everything again
    assert ('v_ref', 1.2) in acts and ('mpc_enable', False) in acts


def test_state_json_fields():
    _, steps = parse_schedule(DOC)
    d = json.loads(make_state(state_at(steps, 41), 'r', 7, 41.0, stamp=5.0))
    assert {'run', 'seq', 'stamp', 't', 'event', 'event_seq', 'v_ref', 'caps', 'mpc'} <= set(d)


def test_mpc_apply_config():
    np = pytest.importorskip('numpy')
    pytest.importorskip('osqp')
    from my_examples.ring_mpc import MPCConfig, RingMPC, apply_config
    names = ['a', 'b', 'svea7']
    cfg = MPCConfig(v_ref=1.0)
    new, sel, rebuild = apply_config(cfg, names, {'v_ref': 0.6})
    assert new.v_ref == 0.6 and sel is None and not rebuild and cfg.v_ref == 1.0
    new, sel, rebuild = apply_config(new, names, {'ss_mode': 'pf', 'controlled': ['svea7']})
    assert rebuild and new.ss_mode == 'pf' and list(sel) == [False, False, True]
    _, sel, rebuild = apply_config(new, names, {'ss_mode': 'pf', 'controlled': []})
    assert not rebuild and sel.all()
    assert apply_config(new, names, {'ss_gamma': -1.0})[0].ss_gamma is None
    with pytest.raises(ValueError):
        apply_config(new, names, {'controlled': ['zz']})
    with pytest.raises(ValueError):
        apply_config(new, names, {'ss_mode': 'fast'})
    # a rebuilt solver works with the new config
    m = RingMPC(3, apply_config(cfg, names, {'ss_mode': 'pf', 'v_ref': 0.6})[0])
    res = m.solve(np.array([1.0, 1.0, 1.0]), np.array([0.6, 0.6, 0.6]))
    assert res.ok


def test_light_and_car_placeholders():
    doc = {'cars': ['a', 'b', 'svea7'],
           'steps': [{'at': 0, 'event': 'go', 'light': 'green', 'controlled': ['@0', '@2']},
                     {'at': 10, 'event': 'red', 'light': 'red', 'cap': {'@1': 0.0}, 'for': 2}]}
    cars, steps = parse_schedule(doc)
    assert state_at(steps, 0)['mpc']['controlled'] == ['a', 'svea7']
    assert state_at(steps, 11)['caps'] == {'b': 0.0} and state_at(steps, 11)['light'] == 'red'
    app = FleetApplier({'b': 'b'})
    m = msgs(steps, [0, 1, 10])
    acts = [app.update(x, t_rx=1000.0 + t) for x, t in zip(m, [0, 1, 10])]
    assert ('light', 'green') in acts[0] and acts[1] == [] and ('light', 'red') in acts[2]
    for bad in ({'cars': ['a'], 'steps': [{'at': 0, 'cap': {'@3': 0.0}}]},
                {'cars': ['a'], 'steps': [{'at': 0, 'light': 'yellow'}]}):
        with pytest.raises(ValueError):
            parse_schedule(bad)


def test_shipped_schedules():
    yaml = pytest.importorskip('yaml')
    import glob
    import os
    here = os.path.join(os.path.dirname(__file__), '..', 'experiments')
    files = glob.glob(os.path.join(here, '*.yaml'))
    assert files
    for f in files:
        with open(f) as fh:
            cars, steps = parse_schedule(yaml.safe_load(fh))
        assert steps[-1][1].get('end') and len(cars) == 9

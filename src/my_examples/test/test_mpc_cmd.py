"""Checks of the MPC command plans between machines (my_examples/mpc_cmd.py)."""
import json

import pytest

from my_examples.mpc_cmd import (PlanFollower, cmd_topic, machine_cmd_topic, pack_plans,
                                 parse_machines, parse_topic_map)


def test_pack_and_follow_plan():
    text = pack_plans(['a', 'b'], [[0.1, 0.2, 0.3], [1.0, 1.1, 1.2]], seq=5, stamp=100.0,
                      dt=0.1, k=3)
    f = PlanFollower(['a'])
    assert f.update(text, t_rx=10.0) == ['a']           # b is not on this machine
    assert f.command('a', 10.0) == 0.1
    assert f.command('a', 10.05) == 0.1
    assert f.command('a', 10.1) == 0.2                  # no new message: next command
    assert f.command('a', 10.25) == 0.3
    assert f.command('a', 10.3) is None                 # plan finished: the IDM drives
    assert f.command('b', 10.0) is None


def test_older_plan_ignored():
    f = PlanFollower(['a'])
    f.update(pack_plans(['a'], [[0.5] * 5], seq=10, stamp=0, dt=0.1), t_rx=1.0)
    f.update(pack_plans(['a'], [[0.9] * 5], seq=9, stamp=0, dt=0.1), t_rx=1.05)   # reordered
    assert f.command('a', 1.06) == 0.5
    f.update(pack_plans(['a'], [[0.7] * 5], seq=10, stamp=0, dt=0.1), t_rx=1.1)   # repeated
    assert f.command('a', 1.1) == 0.5
    f.update(pack_plans(['a'], [[0.7] * 5], seq=11, stamp=0, dt=0.1), t_rx=1.2)
    assert f.command('a', 1.2) == 0.7


def test_restarted_mpc_accepted():
    f = PlanFollower(['a'])
    f.update(pack_plans(['a'], [[0.5]], seq=50, stamp=0, dt=0.1, run='x'), t_rx=1.0)
    f.update(pack_plans(['a'], [[0.7]], seq=1, stamp=0, dt=0.1, run='y'), t_rx=2.0)
    assert f.command('a', 2.0) == 0.7


def test_bad_messages():
    f = PlanFollower(['a'])
    with pytest.raises(ValueError):
        f.update('garbage', 0.0)
    with pytest.raises(ValueError):
        f.update(json.dumps([{'vehicle_id': 'a'}]), 0.0)
    assert f.update(json.dumps([{'vehicle_id': 'a', 'seq': 1, 'dt': 0.1,
                                 'u': [float('nan')]}]), 0.0) == []


def test_parse_launch_strings():
    m = parse_machines('svea7:svea7; stefano:stefano_a, stefano_b')
    assert m == {'svea7': ['svea7'], 'stefano': ['stefano_a', 'stefano_b']}
    assert parse_machines('') == {}
    with pytest.raises(ValueError):
        parse_machines('svea7')
    tm = parse_topic_map(['svea7:/self/mpc/cmd', ''])
    assert cmd_topic('svea7', tm) == '/self/mpc/cmd'
    assert cmd_topic('svea_a', tm) == '/svea_a/mpc/cmd'
    assert machine_cmd_topic('svea2') == '/svea2/mpc/cmd_json'

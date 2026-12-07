"""The MPC nodes and the command relay with a fake rclpy (test/fake_ros.py): wiring only.

Checks that the states arrive from several JSON topics (objects and arrays), that the
central node sends the plans of the remote cars to their machine, that the replicated node
publishes only its own cars, and that the relay replays a plan through a gap.
"""
import json
import math
import os
import sys

import pytest

pytest.importorskip('osqp')
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fake_ros  # noqa: E402

msgs = fake_ros.install()
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import mpc_cmd_relay  # noqa: E402
import ring_mpc_node  # noqa: E402
import straight_mpc_node  # noqa: E402
from fake_ros import FakeNode, deliver  # noqa: E402

RING = (1.2, 3.0, 2.5)
NAMES = ['svea_a', 'svea_b', 'svea7', 'svea_c']


def ring_state(name, i, n, v=0.8, t=100.0, cap=None):
    a = -2 * math.pi * i / n
    d = {'vehicle_id': name, 'seq': 1, 'timestamp': t,
         'position_x': RING[0] + RING[2] * math.cos(a),
         'position_y': RING[1] + RING[2] * math.sin(a),
         'yaw': a + math.pi / 2, 'velocity': v, 'acceleration': 0.0}
    if cap is not None:
        d['speed_cap'] = cap
    return d


@pytest.fixture(autouse=True)
def clean():
    FakeNode.subs.clear()
    FakeNode.overrides = {}
    yield


def make_ring(**params):
    FakeNode.overrides = dict(vehicles=NAMES, ring=list(RING), **params)
    return ring_mpc_node.RingMPCNode()


def feed_ring(caps=None):
    caps = caps or {}
    local = [ring_state(nm, i, 4, cap=caps.get(nm)) for i, nm in enumerate(NAMES) if nm != 'svea7']
    deliver('/pc/v2v/state_json_local', msgs.String(data=json.dumps(local)))
    remote = ring_state('svea7', 2, 4, cap=caps.get('svea7'))
    deliver('/svea7/v2v/state_json', msgs.String(data=json.dumps(remote)))   # single object


def test_central_ring_sends_local_and_remote():
    node = make_ring(json_topics=['/pc/v2v/state_json_local', '/svea7/v2v/state_json'],
                     mode='central', local=['svea_a', 'svea_b', 'svea_c'],
                     machines=['svea7:svea7'])
    feed_ring()
    node.step()
    pub = node.published
    for nm in ('svea_a', 'svea_b', 'svea_c'):
        assert len(pub[f'/{nm}/mpc/cmd']) == 1
    assert '/svea7/mpc/cmd' not in pub
    plans = json.loads(pub['/svea7/mpc/cmd_json'][0].data)
    assert [p['vehicle_id'] for p in plans] == ['svea7'] and len(plans[0]['u']) == 10


def test_capped_remote_car_from_json_is_not_commanded():
    node = make_ring(json_topics=['/pc/v2v/state_json_local', '/svea7/v2v/state_json'],
                     mode='central', local=['svea_a', 'svea_b', 'svea_c'],
                     machines=['svea7:svea7'])
    feed_ring(caps={'svea7': 0.2})
    node.step()
    assert '/svea7/mpc/cmd_json' not in node.published      # the disturbance: no plan
    assert len(node.published['/svea_a/mpc/cmd']) == 1


def test_replicated_publishes_only_its_cars():
    node = make_ring(json_topics=['/pc/v2v/state_json_local', '/svea7/v2v/state_json'],
                     mode='replicated', local=['svea7'],
                     cmd_topic_map=['svea7:/self/mpc/cmd'])
    feed_ring()
    node.step()
    assert list(k for k in node.published if k.endswith('/cmd')) == ['/self/mpc/cmd']
    assert not any(k.endswith('cmd_json') for k in node.published)


def test_stale_state_publishes_nothing():
    node = make_ring(json_topics=['/pc/v2v/state_json_local'], local=['svea_a'])
    feed_ring()                       # svea7 arrives on a topic this node does not read
    node.step()
    assert not any(k.endswith('/cmd') for k in node.published)


def test_relay_replays_the_plan(monkeypatch):
    FakeNode.overrides = dict(cmd_topic='/svea7/mpc/cmd_json', vehicles=['svea7'],
                              cmd_topic_map=['svea7:/self/mpc/cmd'])
    relay = mpc_cmd_relay.MpcCmdRelay()
    now = [50.0]
    monkeypatch.setattr(mpc_cmd_relay.time, 'monotonic', lambda: now[0])
    plan = [{'vehicle_id': 'svea7', 'run': 'r', 'seq': 1, 'stamp': 0.0, 'dt': 0.1,
             'u': [0.5, 0.6, 0.7]}]
    deliver('/svea7/mpc/cmd_json', msgs.String(data=json.dumps(plan)))
    out = []
    for t in (50.0, 50.1, 50.2, 50.3, 50.4):         # no new message after the first
        now[0] = t
        relay.tick()
        out = [m.data for m in relay.published.get('/self/mpc/cmd', [])]
    assert out == [0.5, 0.6, 0.7]                    # then silent: the IDM takes over


def test_straight_central_node():
    FakeNode.overrides = dict(vehicles=['a', 'b', 'c'], json_topics=['/x'], mode='central',
                              local=['a'], machines=['m2:b,c'], use_lights=False,
                              path_points=[0.0, 0.0, 100.0, 0.0])
    node = straight_mpc_node.StraightMPCNode()
    import time as _t
    now = _t.time()
    states = [{'vehicle_id': nm, 'timestamp': now, 'position_x': 20.0 - 2.1 * i,
               'position_y': 0.0, 'yaw': 0.0, 'velocity': 1.0} for i, nm in enumerate('abc')]
    deliver('/x', msgs.String(data=json.dumps(states)))
    node.step()
    assert len(node.published['/a/mpc/cmd']) == 1
    plans = json.loads(node.published['/m2/mpc/cmd_json'][0].data)
    assert [p['vehicle_id'] for p in plans] == ['b', 'c']

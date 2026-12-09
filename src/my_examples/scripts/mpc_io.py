"""Inputs and outputs shared by ring_mpc_node.py and straight_mpc_node.py (ROS 2).

Parameters (declared on the node):
  json_topic      V2V JSON topic of this machine's cars (single, older launch files)
  json_topics     all the V2V JSON topics: this machine's and the other machines' (FleetMQ);
                  [''] = json_topic. One object or an array (v2v_batcher.py, v2v_server.py)
  mode            central: this node commands every car; the cars of other machines get
                  their plan on /<machine>/mpc/cmd_json (mpc_cmd_relay.py there)
                  replicated: every machine runs the same node with all the states and
                  publishes only for its own cars (local)
  local           cars of this machine ([''] = all the vehicles): their command goes on
                  their command topic
  machines        central: ['machine:car,car', ...] the cars of the other machines
  cmd_topic_map   ['car:/topic', ...] command topic of a car ('' = /<car>/mpc/cmd); the
                  real SVEA listens to /self/mpc/cmd
  plan_len        central: commands of the plan sent to the other machines (10 = 1 s)
  clock_correction  true: estimate each sender's clock offset from its messages
                  (my_examples/clock_offset.py) and store the stamps on this machine's
                  clock, so the state ages are right without synchronized clocks
  clock_latency   [s] one-way delay assumed for the fastest message of a corrected sender

A "speed_cap" field in the JSON (v2v_gate.py) marks a capped car also when it runs on
another machine; the /<car>/idm/speed_cap topic does the same for this machine's cars.
"""
import time
import uuid

import numpy as np
from std_msgs.msg import Float32, String

from my_examples.clock_offset import ClockOffset
from my_examples.mpc_cmd import (cmd_topic, machine_cmd_topic, pack_plans, parse_machines,
                                 parse_topic_map)
from v2v_receiver import parse_states


class MpcIO:

    def __init__(self, node, names, dt):
        self.node, self.names, self.dt = node, list(names), float(dt)
        self.idx = {name: i for i, name in enumerate(self.names)}
        n = len(self.names)
        self.states = [None] * n     # (x, y, yaw, v, stamp, t_rx) of each car
        self.caps = np.full(n, -1.0)
        log = node.get_logger()
        decl = node.declare_parameter
        json_topic = decl('json_topic', '/team3/v2v/state_json').value
        topics = [t for t in decl('json_topics', ['']).value if t] or [json_topic]
        self.mode = decl('mode', 'central').value
        local = [c for c in decl('local', ['']).value if c] or self.names
        machines = parse_machines([m for m in decl('machines', ['']).value if m])
        tmap = parse_topic_map(decl('cmd_topic_map', ['']).value)
        self.plan_len = int(decl('plan_len', 10).value)
        self.clock = (ClockOffset(latency=float(decl('clock_latency', 0.05).value))
                      if decl('clock_correction', True).value else None)
        assert self.mode in ('central', 'replicated'), f'mode must be central or replicated'
        for car in set(local) | {c for cs in machines.values() for c in cs}:
            assert car in self.idx, f'{car} is not in vehicles {self.names}'

        for t in dict.fromkeys(topics):
            node.create_subscription(String, t, self.on_json, 50)
        for name in self.names:
            node.create_subscription(Float32, f'/{name}/idm/speed_cap',
                                     lambda m, i=self.idx[name]: self.on_cap(i, m), 10)

        self.local = [self.idx[c] for c in local]
        self.local_pub = {self.idx[c]: node.create_publisher(Float32, cmd_topic(c, tmap), 10)
                          for c in local}
        self.remote = {}
        if self.mode == 'central':
            for m, cars in machines.items():
                cars = [c for c in cars if c not in local]
                if cars:
                    self.remote[m] = ([self.idx[c] for c in cars],
                                      node.create_publisher(String, machine_cmd_topic(m), 10))
        reached = set(self.local) | {i for ids, _ in self.remote.values() for i in ids}
        missing = [self.names[i] for i in range(n) if i not in reached]
        if missing:
            log.warn(f'no command topic for {", ".join(missing)} '
                     f'({"other machines" if self.mode == "replicated" else "add them to machines"})')
        self.run = uuid.uuid4().hex[:8]
        self.seq = 0
        log.info(f'MPC {self.mode}: states from {", ".join(dict.fromkeys(topics))}; '
                 f'commands here for {", ".join(self.names[i] for i in self.local) or "none"}'
                 + ''.join(f'; {m}: {", ".join(self.names[i] for i in ids)} on '
                           f'{machine_cmd_topic(m)}' for m, (ids, _) in self.remote.items()))

    # ------------------------------------------------------------ inputs
    def on_json(self, msg):
        try:
            states = parse_states(msg.data)
        except ValueError as e:
            self.node.get_logger().warn(f'bad V2V JSON: {e}', throttle_duration_sec=5.0)
            return
        for d in states:
            try:
                i = self.idx.get(d['vehicle_id'])
                if i is None:
                    continue
                stamp = float(d['timestamp'])
                if self.clock is not None:      # the stamp on this machine's clock
                    stamp = self.clock.local_stamp(d['vehicle_id'], stamp, time.time())
                self.states[i] = (float(d['position_x']), float(d['position_y']),
                                  float(d['yaw']), float(d['velocity']), stamp,
                                  time.monotonic())
                if 'speed_cap' in d:
                    self.caps[i] = float(d['speed_cap'])
            except (ValueError, KeyError, TypeError) as e:
                self.node.get_logger().warn(f'bad V2V JSON: {e}', throttle_duration_sec=5.0)

    def clock_note(self):
        """' clock offsets: svea7 +0.34 s' for the log, '' if every clock agrees."""
        offs = {k: o for k, o in (self.clock.offsets() if self.clock else {}).items() if o}
        if not offs:
            return ''
        return '; clock offsets: ' + ', '.join(f'{k} {o:+.2f} s' for k, o in sorted(offs.items()))

    def on_cap(self, i, msg):
        self.caps[i] = float(msg.data)

    # ------------------------------------------------------------ outputs
    def publish(self, u0, u_plan, controlled):
        """Send the commands: u0 (n,) now, u_plan (H, n) the plan; only controlled cars."""
        self.seq += 1
        for i in self.local:
            if controlled[i]:
                self.local_pub[i].publish(Float32(data=float(u0[i])))
        if not self.remote:
            return
        plan = np.clip(np.asarray(u_plan, float), 0.0, None)
        plan[0] = u0
        stamp = time.time()
        for ids, pub in self.remote.values():
            sel = [i for i in ids if controlled[i]]
            if sel:
                pub.publish(String(data=pack_plans(
                    [self.names[i] for i in sel], [plan[:, i] for i in sel], self.seq, stamp,
                    self.dt, self.plan_len, self.run)))

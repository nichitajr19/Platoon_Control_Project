#! /usr/bin/env python3
"""Centralized MPC of the ring road: V2V states of all the cars in, one speed per car out.

The optimization is my_examples/ring_mpc.py (OSQP, no ROS): this node only feeds it.

    in   json_topics              std_msgs/String  JSON of every car (v2v_gate.py, one object
                                  or an array), 10 Hz each; several topics with FleetMQ
         /<car>/idm/speed_cap     std_msgs/Float32 set_speed cap of the car (>= 0 = capped):
                                  a capped car is not commanded, the MPC predicts it at
                                  constant speed (it is the disturbance); also the
                                  "speed_cap" field of the JSON (cars of other machines)
         /mpc/enable              std_msgs/Bool    switch the MPC on / off at runtime
         /go                      std_msgs/Empty   with wait_for_go: start at the go
    out  /<car>/mpc/cmd           std_msgs/Float32 desired speed [m/s]; the follower
                                  (static_path_follower_yuhao.py, speed_source:=mpc) applies
                                  it, falls back to its IDM if it is older than 0.3 s
                                  (cmd_topic_map: another topic, e.g. /self/mpc/cmd)
         /<machine>/mpc/cmd_json  std_msgs/String  mode central: plans of the cars of another
                                  machine (mpc_cmd_relay.py there), see scripts/mpc_io.py
         /mpc/solve_time          std_msgs/Float32 [ms]
         /mpc/max_slack           std_msgs/Float32 [m] violation of the minimum gap in the plan
         /mpc/status              std_msgs/String  OSQP status
         /mpc/gaps, /mpc/cmds     std_msgs/Float32MultiArray (in car order, for the bags)

Every step (rate, 10 Hz): take the last state of every car, move it forward to now with its
speed (the V2V messages have different ages), compute the gaps on the ring, solve, publish.
If a car has no state younger than max_state_age nothing is published: the followers go
back to the IDM, and the MPC restarts from scratch when the states come back.

    ros2 run my_examples ring_mpc_node.py --ros-args -p n_vehicles:=7
    ros2 topic pub --once /mpc/enable std_msgs/msg/Bool "{data: false}"   # IDM again
"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray, String

from my_examples.ring_mpc import MPCConfig, RingMPC, apply_config, ring_gaps_from_xy
from mpc_io import MpcIO                # sibling script, as v2v_receiver in v2v_stack.py

MPC_PARAMS = ('horizon', 'theta', 'latency', 'tau', 'a_acc', 'a_dec', 'v_max', 'v_ref',
              'd_min', 'h_safe', 'q_v', 'q_g', 'q_dv', 'r_du', 'w_term', 'rho1', 'rho2',
              'ss_mode', 'ss_gamma', 'ss_gamma_min', 'ss_eps', 'ss_rho', 'ss_floor')


def mpc_kwargs(dflt, get):
    """MPCConfig fields from the node parameters (ss_gamma <= 0 = default of ss_mode)."""
    out = {}
    for name in MPC_PARAMS:
        val = get(name)
        if name == 'ss_gamma':
            out[name] = float(val) if float(val) > 0 else None
        else:
            out[name] = type(getattr(dflt, name))(val)
    return out


class RingMPCNode(Node):

    def __init__(self):
        super().__init__('ring_mpc')
        dflt = MPCConfig()
        self.declare_parameter('n_vehicles', 7)
        self.declare_parameter('vehicles', [''])          # ring order; [''] = svea_a, svea_b, ...
        self.declare_parameter('ring', [1.2, 3.0, 2.5])   # [cx, cy, radius] as floor2.launch.py
        self.declare_parameter('car_length', dflt.car_len)
        self.declare_parameter('rate', 1.0 / dflt.dt)     # [Hz] = 1 / MPC sampling time
        self.declare_parameter('max_state_age', 0.5)      # [s]
        self.declare_parameter('enabled', True)
        self.declare_parameter('wait_for_go', False)
        # cars the MPC commands ([''] = all); the others keep their IDM and the MPC predicts
        # them at constant speed
        self.declare_parameter('controlled', [''])
        for name in MPC_PARAMS:
            self.declare_parameter(name, -1.0 if name == 'ss_gamma' else getattr(dflt, name))

        gp = lambda name: self.get_parameter(name).value   # noqa: E731
        names = [v for v in gp('vehicles') if v]
        if not names:
            names = [f'svea_{chr(ord("a") + i)}' for i in range(int(gp('n_vehicles')))]
        self.names = names
        self.idx = {name: i for i, name in enumerate(names)}
        cx, cy, r = [float(x) for x in gp('ring')]
        assert r > 0.0, 'ring radius must be > 0: the MPC is for the ring road'
        self.center, self.radius = (cx, cy), r
        self.max_age = float(gp('max_state_age'))
        self.enabled = bool(gp('enabled'))
        self.started = not bool(gp('wait_for_go'))

        rate = float(gp('rate'))
        cfg = MPCConfig(dt=1.0 / rate, car_len=float(gp('car_length')), ring=True,
                        **mpc_kwargs(dflt, gp))
        self.cfg = cfg
        self.mpc = RingMPC(len(names), cfg)
        self.running = False                 # True while the MPC publishes

        n = len(names)
        self.io = MpcIO(self, names, cfg.dt)  # V2V states in, commands out
        self.state = self.io.states          # (x, y, yaw, v, stamp, t_rx) of each car
        self.cap = self.io.caps
        sel = [c for c in gp('controlled') if c]
        unknown = set(sel) - set(names)
        assert not unknown, f'controlled cars not in vehicles: {sorted(unknown)}'
        self.selected = np.array([not sel or name in sel for name in names])

        self.create_subscription(Bool, '/mpc/enable', self.on_enable, 10)
        self.create_subscription(Empty, '/go', self.on_go, 10)
        # runtime changes from fleet_relay.py: {"v_ref", "ss_mode", "ss_gamma", "controlled"}
        self.create_subscription(String, '/mpc/config', self.on_config,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.t_pub = self.create_publisher(Float32, '/mpc/solve_time', 10)
        self.slack_pub = self.create_publisher(Float32, '/mpc/max_slack', 10)
        self.status_pub = self.create_publisher(String, '/mpc/status', 10)
        self.gaps_pub = self.create_publisher(Float32MultiArray, '/mpc/gaps', 10)
        self.cmds_pub = self.create_publisher(Float32MultiArray, '/mpc/cmds', 10)

        self.stats = []                      # solve times [ms] since the last log
        self.fails = 0
        self.create_timer(1.0 / rate, self.step)
        self.create_timer(2.0, self.log)
        self.get_logger().info(
            f'ring MPC for {", ".join(names)} (ring order), ring r={r} m at ({cx}, {cy}), '
            f'{rate:.0f} Hz, horizon {cfg.horizon} steps, dead time {self.mpc.d} steps, '
            f'v_ref {cfg.v_ref} m/s, d_min {cfg.d_min} m, string stability {cfg.ss_mode}'
            + ('' if self.enabled else ', DISABLED (/mpc/enable)')
            + ('' if self.started else ', waiting for /go'))

    # ------------------------------------------------------------ inputs
    def on_enable(self, msg):
        if bool(msg.data) == self.enabled:
            return
        self.enabled = bool(msg.data)
        self.get_logger().info('MPC enabled' if self.enabled else 'MPC disabled: the IDM drives')

    def on_config(self, msg):
        try:
            changes = apply_config(self.cfg, self.names, json.loads(msg.data))
        except (ValueError, TypeError, KeyError) as e:
            self.get_logger().error(f'bad /mpc/config {msg.data!r}: {e}')
            return
        cfg, selected, rebuild = changes
        if selected is not None:
            self.selected = selected
        if rebuild:                          # the QP changes shape: new solver, warm restart
            self.mpc = RingMPC(len(self.names), cfg)
            self.running = False
        self.cfg = cfg
        self.mpc.cfg = cfg                   # v_ref is read at every solve
        n_sel = int(self.selected.sum())
        self.get_logger().info(
            f'config: v_ref {cfg.v_ref} m/s, string stability {cfg.ss_mode}'
            + (f' (gamma {cfg.ss_gamma})' if cfg.ss_gamma else '')
            + f', {n_sel} of {len(self.names)} cars controlled' + (', solver rebuilt' if rebuild else ''))

    def on_go(self, _msg):
        if not self.started:
            self.started = True
            self.get_logger().info('GO')

    # ------------------------------------------------------------ control step
    def current_states(self):
        """Positions and speeds of all the cars moved forward to now, or None if one is stale."""
        now_mono, now_wall = time.monotonic(), time.time()
        xs, ys, vs = [], [], []
        for i, st in enumerate(self.state):
            if st is None or now_mono - st[5] > self.max_age:
                return None, self.names[i]
            x, y, _, v, stamp, t_rx = st
            age = now_wall - stamp
            if not 0.0 <= age <= self.max_age:      # sender clock not comparable: use arrival
                age = now_mono - t_rx
            # move the car along the circle by v * age (constant speed over < max_age)
            a = math.atan2(y - self.center[1], x - self.center[0]) + v * age / self.radius
            xs.append(self.center[0] + self.radius * math.cos(a))
            ys.append(self.center[1] + self.radius * math.sin(a))
            vs.append(max(v, 0.0))
        return (np.array(xs), np.array(ys), np.array(vs)), None

    def stop_running(self, why):
        if self.running:
            self.get_logger().warn(f'MPC stopped ({why}): the IDM drives')
        self.running = False
        self.mpc.reset()

    def step(self):
        if not (self.enabled and self.started):
            self.stop_running('disabled')
            return
        states, missing = self.current_states()
        if states is None:
            self.stop_running(f'no fresh state of {missing}')
            return
        xs, ys, vs = states
        gaps, _ = ring_gaps_from_xy(xs, ys, self.center, self.radius, self.cfg.car_len)
        if not self.running:                       # (re)start: commands so far ~ the speeds
            self.mpc.set_command_history(np.tile(vs[:, None], (1, max(self.mpc.d, 1))))
            self.running = True
            self.get_logger().info('MPC drives all the cars')

        capped = np.flatnonzero(self.cap >= 0.0)
        controlled = self.selected & (self.cap < 0.0)
        res = self.mpc.solve(gaps, vs, controlled=controlled,
                             ref_car=int(capped[0]) if capped.size else None)
        self.io.publish(res.u, res.u_plan, controlled)

        self.stats.append(1e3 * res.solve_time)
        self.fails += int(not res.ok)
        self.t_pub.publish(Float32(data=float(1e3 * res.solve_time)))
        self.slack_pub.publish(Float32(data=float(res.max_slack)))
        self.status_pub.publish(String(data=res.status))
        self.gaps_pub.publish(Float32MultiArray(data=[float(g) for g in gaps]))
        self.cmds_pub.publish(Float32MultiArray(data=[float(u) for u in res.u]))

    def log(self):
        if not self.running or not self.stats:
            return
        s = np.array(self.stats)
        self.get_logger().info(f'solve {s.mean():.1f} / {s.max():.1f} ms (mean / max), '
                               f'{self.fails} failures, {int((self.cap >= 0).sum())} capped'
                               + self.io.clock_note())
        self.stats, self.fails = [], 0


def main():
    rclpy.init()
    node = RingMPCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

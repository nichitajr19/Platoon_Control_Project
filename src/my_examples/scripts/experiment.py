#! /usr/bin/env python3
"""Run a whole experiment from a schedule: go, then IDM/MPC switches, speed references, string
stability, the set of MPC-controlled cars and disturbances, at fixed times. Run it on the host.

    ros2 run my_examples experiment.py ring_big --fleet-topic /yuhao/fleet_json \\
        --go-topic /yuhao/go_json --n 8

  schedule      a file, or a name in share/my_examples/experiments/ (.yaml added)
  --n           local listeners on /go to wait for (the cars of this machine)
  --cars        the cars that stop: true brings to 0 (default: cars of the schedule)
  --dry-run     print the timeline and exit

It sends the go (like go_all.py), then publishes the full fleet state (my_examples/fleet_cmd.py)
at --rate Hz on --fleet-topic. fleet_relay.py, started by floor2.launch.py with
fleet_topic:=..., applies it on every machine (this one too): /fleet/v_ref, /<car>/set_speed,
/mpc/enable, /mpc/config, /scenario/event. Ctrl-C: every car in `cars` is capped at 0, the
MPC is switched off.
"""
import argparse
import json
import os
import time

import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty, String

from my_examples.fleet_cmd import make_state, new_run_id, parse_schedule, state_at
from my_examples.go_signal import make_go

TIMEOUT = 60.0  # [s] maximum wait for the local /go listeners


def load(path):
    if not os.path.exists(path):
        from ament_index_python.packages import get_package_share_directory
        name = path if path.endswith(('.yaml', '.yml', '.json')) else path + '.yaml'
        path = os.path.join(get_package_share_directory('my_examples'), 'experiments', name)
    with open(path) as f:
        text = f.read()
    if path.endswith('.json'):
        return json.loads(text), path
    import yaml
    return yaml.safe_load(text), path


def describe(steps):
    lines = []
    for t, p in steps:
        what = [f'{k}={v}' for k, v in p.items() if k != 'event']
        lines.append(f'{t:7.1f} s  {p["event"]:<22} {" ".join(what)}')
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('schedule')
    ap.add_argument('--fleet-topic', required=True, help='e.g. /yuhao/fleet_json (FleetMQ)')
    ap.add_argument('--go-topic', default='', help='JSON go topic for the other machines')
    ap.add_argument('--n', type=int, default=1, help='local listeners on /go to wait for')
    ap.add_argument('--rate', type=float, default=5.0, help='[Hz] fleet state messages')
    ap.add_argument('--cars', default='', help='comma separated: replaces "cars" of the schedule')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args(remove_ros_args()[1:])

    doc, path = load(args.schedule)
    if args.cars.strip():
        doc['cars'] = [c.strip() for c in args.cars.split(',') if c.strip()]
    cars, steps = parse_schedule(doc)
    print(f'schedule {path}: {len(steps)} steps, {steps[-1][0]:.0f} s\n{describe(steps)}')
    if args.dry_run:
        return
    if not steps[-1][1].get('end'):
        print('note: no step with end: true, the run goes on until Ctrl-C')

    rclpy.init()
    node = rclpy.create_node('experiment')
    log = node.get_logger()
    fleet_pub = node.create_publisher(String, args.fleet_topic, 10)
    go_pub = node.create_publisher(Empty, '/go', 10)
    go_json = node.create_publisher(String, args.go_topic, 10) if args.go_topic else None
    run = new_run_id()

    # the state before go (step 0 if it is at t = 0), so every machine is set up before it starts
    pre = state_at(steps, 0.0)
    seq = 0
    t_wait = time.monotonic()
    while go_pub.get_subscription_count() < args.n and time.monotonic() - t_wait < TIMEOUT:
        fleet_pub.publish(String(data=make_state(pre, run, seq, 0.0)))
        seq += 1
        rclpy.spin_once(node, timeout_sec=0.2)
    if go_pub.get_subscription_count() < args.n:
        log.warn(f'only {go_pub.get_subscription_count()} of {args.n} listeners on /go')
    if fleet_pub.get_subscription_count() == 0:
        log.warn(f'nobody listens to {args.fleet_topic}: launch with fleet_topic:= on every machine')
    for _ in range(10):                      # 2 s of the initial state, then go
        fleet_pub.publish(String(data=make_state(pre, run, seq, 0.0)))
        seq += 1
        rclpy.spin_once(node, timeout_sec=0.2)

    go_pub.publish(Empty())
    go = make_go()
    t0 = time.monotonic()
    log.info(f'GO, run {run}')
    last_event = None
    period = 1.0 / args.rate
    try:
        while rclpy.ok():
            t = time.monotonic() - t0
            if t < 2.0:                      # repeated: a listener matched late still gets it
                go_pub.publish(Empty())
                if go_json is not None:
                    go_json.publish(String(data=go))
            st = state_at(steps, t)
            fleet_pub.publish(String(data=make_state(st, run, seq, t)))
            seq += 1
            if st['event_seq'] != last_event:
                last_event = st['event_seq']
                log.info(f'{t:6.1f} s  {st["event"]}  v_ref={st["v_ref"]}  caps={st["caps"]}  '
                         f'mpc={st["mpc"]}')
            if st['end'] and t > steps[-1][0] + 2.0:
                break
            rclpy.spin_once(node, timeout_sec=period)
    except KeyboardInterrupt:
        st = dict(state_at(steps, time.monotonic() - t0))
        st['caps'] = dict(st['caps'], **{c: 0.0 for c in cars})
        st['mpc'] = dict(st['mpc'], enabled=False)
        st['event'], st['event_seq'] = 'abort', st['event_seq'] + 1
        for _ in range(10):
            fleet_pub.publish(String(data=make_state(st, run, seq, time.monotonic() - t0)))
            seq += 1
            time.sleep(0.1)
        log.warn('aborted: cars capped at 0, MPC off')
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

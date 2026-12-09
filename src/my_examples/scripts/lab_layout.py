#! /usr/bin/env python3
"""Every command of a ring run with real SVEAs and simulated cars, for one layout. No ROS.

    ros2 run my_examples lab_layout.py --host yuhao --sim 5 --real svea7,svea1,svea2,svea3
    python3 lab_layout.py --host stefano --sim 7 --real svea7,svea2 --schedule ring_light

Layout: the host PC runs the simulated cars <host>_a, <host>_b, ... in slots 0..sim-1, the
central MPC and experiment.py; the real cars take the LAST slots, in the order given (the
host's cars must fill consecutive slots from first_slot, so they cannot be interleaved).
Each car follows the one ahead: real car 1 -> last simulated car, real car k -> real car
k-1, the host's first car -> the last real car.

Prints: the launch command of every machine, its FleetMQ topics (web app, SDK - ROS), the
experiment.py command, the bag commands and the analysis command.
"""
import argparse

V2V = '/{m}/v2v/state_json'
DEFAULTS = {'target_velocity': '1.2', 'idm_accel': '0.5', 'idm_time_gap': '1.0',
            'idm_min_gap': '0.5', 'same_spacing': 'true'}


def sim_names(host, n):
    return [f'{host}_{chr(ord("a") + i)}' for i in range(n)]


def layout(host, n_sim, real, light=True, light_angle=20.0, extra=None):
    """{machine: {'args': {launch arg: value}, 'pub': [topics], 'sub': [topics]}} and the
    car list in ring order."""
    sims = sim_names(host, n_sim)
    cars = sims + list(real)
    n = len(cars)
    fleet = f'/{host}/fleet_json'
    common = dict(DEFAULTS, track='ring', follow='true', wait_for_go='true', total_slots=str(n),
                  mpc='true', mpc_vehicles=','.join(cars), fleet_topic=fleet)
    if light:
        common.update(ring_light='true', ring_light_angle=f'{light_angle:g}')
    common.update(extra or {})
    out = {}
    host_args = dict(common, use_lidar='false', use_acc_estimator='false',
                     vehicle_names=','.join(sims), first_slot='0',
                     v2v_topic=V2V.format(m=host), go_topic=f'/{host}/go_json',
                     mpc_enabled='false', mpc_v_ref=common['target_velocity'],
                     mpc_max_state_age='0.5', mpc_latency='0.06')
    if real:
        host_args.update(remote_v2v_topic=','.join(V2V.format(m=c) for c in real),
                         first_leader=real[-1],
                         mpc_machines='"' + '; '.join(f'{c}:{c}' for c in real) + '"')
    out[host] = {'args': host_args,
                 'pub': [V2V.format(m=host), f'/{host}/go_json', fleet]
                 + [f'/{c}/mpc/cmd_json' for c in real],
                 'sub': [V2V.format(m=c) for c in real]}
    for k, car in enumerate(real):
        slot = n_sim + k
        others = [V2V.format(m=host)] + [V2V.format(m=c) for c in real if c != car]
        out[car] = {'args': dict(common, is_sim='false', real_ld='true', vehicle_names=car,
                                 first_slot=str(slot),
                                 first_leader=cars[slot - 1], v2v_topic=V2V.format(m=car),
                                 remote_v2v_topic=','.join(others),
                                 remote_go_topics=f'/{host}/go_json', mpc_host='false'),
                    'pub': [V2V.format(m=car)],
                    'sub': others + [f'/{host}/go_json', fleet, f'/{car}/mpc/cmd_json']}
    return out, cars


def launch_cmd(args):
    order = ['is_sim', 'track', 'follow', 'real_ld', 'wait_for_go', 'use_lidar', 'use_acc_estimator',
             'vehicle_names', 'total_slots', 'first_slot', 'first_leader']
    keys = [k for k in order if k in args] + [k for k in args if k not in order]
    parts = [f'{k}:={args[k]}' for k in keys]
    lines, cur = [], 'ros2 launch my_examples floor2.launch.py'
    for p in parts:
        if len(cur) + len(p) > 95:
            lines.append(cur + ' \\')
            cur = '    ' + p
        else:
            cur += ' ' + p
    return '\n'.join(lines + [cur])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--host', required=True, help='name of the PC: topics /<host>/...')
    ap.add_argument('--sim', type=int, required=True, help='simulated cars on the host')
    ap.add_argument('--real', default='', help='real SVEAs in ring order, e.g. svea7,svea2')
    ap.add_argument('--schedule', default='ring_full')
    ap.add_argument('--no-light', action='store_true', help='no traffic light on the ring')
    ap.add_argument('--light-angle', type=float, default=20.0)
    ap.add_argument('--run', default='<run>', help='bag name prefix')
    ap.add_argument('--set', nargs='*', default=[], metavar='ARG:=VALUE',
                    help='other launch arguments for every machine')
    a = ap.parse_args()

    real = [c.strip() for c in a.real.split(',') if c.strip()]
    extra = dict(s.split(':=', 1) for s in a.set)
    machines, cars = layout(a.host, a.sim, real, not a.no_light, a.light_angle, extra)
    n = len(cars)
    print(f'# {n} cars in ring order (slot 0 ..): {", ".join(cars)}')
    if n < 8:
        print('# note: the schedules are written for 8 or 9 cars (@0..@7, @1 brakes)')
    for m, d in machines.items():
        print(f'\n# ---------------------------------------------------------------- {m}')
        print(launch_cmd(d['args']))
    print('\n# ---------------------------------------------------------------- FleetMQ '
          '(SDK - ROS, names without the leading /)')
    for m, d in machines.items():
        print(f'# {m}: publishes {", ".join(t.lstrip("/") for t in d["pub"])}')
        print(f'#   {" " * len(m)}subscribes {", ".join(t.lstrip("/") for t in d["sub"])}')
    print('# every topic: ONE publisher device, the devices that subscribe it as subscribers')

    print('\n# ---------------------------------------------------------------- experiment '
          f'(on {a.host}, when every car is in its slot and every launch is up)')
    print(f'ros2 run my_examples experiment.py {a.schedule} --fleet-topic /{a.host}/fleet_json '
          f'\\\n    --go-topic /{a.host}/go_json --n {a.sim + 1} --cars {",".join(cars)}')

    print('\n# ---------------------------------------------------------------- bags')
    host_topics = ([f'/{a.host}/v2v/state_json', f'/{a.host}/v2v/state_json_local']
                   + [V2V.format(m=c) for c in real] + [f'/{c}/mpc/cmd_json' for c in real]
                   + ['/mpc/status', '/mpc/solve_time', '/mpc/max_slack', '/mpc/gaps',
                      '/mpc/cmds', '/mpc/enable', '/mpc/config', '/go', '/scenario/event',
                      '/fleet/v_ref', '/light_a/state'])
    print(f'# {a.host}\nros2 bag record -s mcap -o bags/{a.run}_host ' + ' '.join(host_topics))
    for c in real:
        print(f'# {c}\nros2 bag record -s mcap -o bags/{a.run}_{c} /self/odometry/local '
              '/self/idm/gap /self/idm/v_follow /self/idm/v_des /self/idm/speed_cap '
              '/self/mpc/cmd /self/v2v_link_monitor/link_ok /light_a/state /scenario/event')

    print('\n# ---------------------------------------------------------------- analysis (any PC)')
    print(f'python3 src/my_examples/analysis/lab_ring_bags.py --host-bag bags/{a.run}_host '
          f'--vehicles {",".join(cars)} \\\n    --real {",".join(real) or "-"}'
          + ('' if a.no_light else f' --light-angle {a.light_angle:g}')
          + f' --out bags/{a.run}_plots')


if __name__ == '__main__':
    main()

"""MPC commands between machines (no ROS dependencies).

Central MPC (mpc_mode:=central): one PC solves for every car. The commands of the cars of
another machine travel as ONE JSON message per machine and step, on /<machine>/mpc/cmd_json
(FleetMQ), with the first K commands of each car's plan:

    [{"vehicle_id": "svea7", "run": "3f9c", "seq": 812, "stamp": 1794250347.5, "dt": 0.1,
      "u": [0.71, 0.72, 0.74, ...]}, ...]

run is an id of the MPC node's run: seq starts again from 1 when the node restarts.

On that machine mpc_cmd_relay.py publishes u[k] on the car's command topic, with
k = floor((now - arrival) / dt): when a message is late or lost it goes on with the next
commands of the last plan, so it rides out gaps up to K*dt. After that it stops and the
follower goes back to its IDM (mpc_timeout).

Also here: the parsing of the launch strings that say which car is on which machine.
"""
import json
import math


def pack_plans(vehicle_ids, u_plan, seq, stamp, dt, k=10, run=''):
    """JSON text of the plans of the cars vehicle_ids; u_plan[i] = commands of car i."""
    out = []
    for vid, u in zip(vehicle_ids, u_plan):
        out.append({'vehicle_id': str(vid), 'run': str(run), 'seq': int(seq),
                    'stamp': float(stamp),
                    'dt': float(dt), 'u': [round(float(x), 4) for x in list(u)[:k]]})
    return json.dumps(out)


class PlanFollower:
    """Last plan of each car and the command to apply now (relay side)."""

    def __init__(self, vehicles):
        self.vehicles = set(vehicles)
        self.plans = {}          # vehicle -> (seq, t_rx, dt, [u...], run)

    def update(self, text, t_rx):
        """Store the plans in the JSON text received at t_rx (monotonic) [s].
        Returns the vehicles updated; raises ValueError on a bad message."""
        try:
            data = json.loads(text)
        except (TypeError, ValueError) as e:
            raise ValueError(f'not valid JSON ({e})')
        if isinstance(data, dict):
            data = [data]
        updated = []
        for d in data:
            try:
                vid, seq, run = str(d['vehicle_id']), int(d['seq']), str(d.get('run', ''))
                dt = float(d['dt'])
                u = [float(x) for x in d['u']]
            except (KeyError, TypeError, ValueError) as e:
                raise ValueError(f'bad plan ({e})')
            if vid not in self.vehicles or not u or dt <= 0 or \
                    not all(math.isfinite(x) for x in u):
                continue
            old = self.plans.get(vid)
            if old is not None and old[4] == run and seq <= old[0]:
                continue                       # older or repeated message of the same run
            self.plans[vid] = (seq, t_rx, dt, u, run)
            updated.append(vid)
        return updated

    def command(self, vehicle, now):
        """Command for vehicle at now (monotonic), or None if there is none (too old)."""
        p = self.plans.get(vehicle)
        if p is None:
            return None
        _, t_rx, dt, u, _ = p
        k = int(math.floor((now - t_rx) / dt + 1e-9))
        if k < 0:
            k = 0
        return u[k] if k < len(u) else None


def parse_machines(text):
    """'svea7:svea7; stefano:stefano_a,stefano_b' -> {'svea7': ['svea7'], 'stefano': [...]}.

    Machines are separated by ';' (or given as a list), cars by ','."""
    items = text if isinstance(text, (list, tuple)) else str(text).split(';')
    out = {}
    for item in items:
        item = str(item).strip()
        if not item:
            continue
        if ':' not in item:
            raise ValueError(f'machine entry {item!r} is not machine:car,car')
        machine, cars = item.split(':', 1)
        names = [c.strip() for c in cars.split(',') if c.strip()]
        if not machine.strip() or not names:
            raise ValueError(f'machine entry {item!r} has no machine or no car')
        out[machine.strip()] = names
    return out


def parse_topic_map(items):
    """['svea7:/self/mpc/cmd'] -> {'svea7': '/self/mpc/cmd'} (topic of a car's command)."""
    out = {}
    for item in items:
        item = str(item).strip()
        if not item:
            continue
        car, topic = item.split(':', 1)
        out[car.strip()] = topic.strip()
    return out


def cmd_topic(car, topic_map):
    """Command topic of a car: from the map, else /<car>/mpc/cmd."""
    return topic_map.get(car, f'/{car}/mpc/cmd')


def machine_cmd_topic(machine):
    """Topic of the central MPC's commands for the cars of a machine."""
    return f'/{machine}/mpc/cmd_json'

"""One experiment, many phases: the schedule and the fleet state it drives (no ROS dependencies).

experiment.py (on the host) reads a schedule and publishes, a few times per second, the FULL
current state of the run as JSON on /<host>/fleet_json. FleetMQ carries it to the other
machines; fleet_relay.py on every machine (the host too) turns the changes into local topics:

  {"run": "3f2a9c1e", "seq": 412, "stamp": 1796816000.1, "t": 82.4,
   "event": "brake_b", "event_seq": 3,
   "v_ref": 1.2,                                   IDM target speed of every car (and MPC v_ref)
   "caps": {"yuhao_b": 0.0},                       active set_speed caps [m/s]
   "mpc": {"enabled": true, "ss_mode": "pf", "ss_gamma": -1.0, "controlled": []},
   "light": "red"}                                 light_a on the ring (ring_light:=true), or null

Sending the whole state, not the single commands, makes the link loss-tolerant: FleetMQ keeps
only the latest message of a topic and may drop some, and any message received is enough to
put a machine in the right state. The relay applies only what changed (FleetApplier).

Schedule (YAML or JSON), times in seconds after go:

  cars: [yuhao_a, ..., svea7]          optional: the cars that `stop: true` brings to 0
  steps:
    - {at: 0,   event: idm_cruise, mpc: false, v_ref: 1.2}
    - {at: 40,  event: brake_b, cap: {yuhao_b: 0.0}, for: 3}     cap released after 3 s
    - {at: 100, event: mpc_on, mpc: true}
    - {at: 220, event: ss_pf, ss: pf}                            off | pf | paper
    - {at: 300, event: few_cars, controlled: [yuhao_a, svea7]}   'all' or [] = every car
    - {at: 400, event: red, light: red}                          red | green
    - {at: 660, event: end, stop: true, end: true}               caps every car to 0, stops

Keys of a step: at (required), event, mpc, v_ref, ss, ss_gamma, controlled, cap, for, stop,
end, light. A key that is absent keeps its previous value.

Car names may be written '@k': the k-th car of `cars` (0 = first), so one schedule fits
any layout: cars in ring order, given with experiment.py --cars.
"""
import json
import time
import uuid

__all__ = ['STEP_KEYS', 'LIGHTS', 'car_name', 'parse_schedule', 'state_at', 'make_state', 'FleetApplier']

STEP_KEYS = {'at', 'event', 'mpc', 'v_ref', 'ss', 'ss_gamma', 'controlled', 'cap', 'for',
             'stop', 'end', 'light'}
SS_MODES = ('off', 'pf', 'paper')
LIGHTS = ('red', 'green')


def car_name(name, cars, k):
    """'@2' -> cars[2]; any other name unchanged."""
    name = str(name)
    if not name.startswith('@'):
        return name
    try:
        return cars[int(name[1:])]
    except (ValueError, IndexError):
        raise ValueError(f'step {k}: {name} is not one of the {len(cars)} cars') from None


def parse_schedule(doc):
    """Check a schedule (dict with 'steps') and return (cars, steps sorted by time).

    Each step becomes (t, patch); a 'cap' with 'for' adds the release as its own step.
    """
    cars = [str(c) for c in (doc.get('cars') or [])]
    steps = doc.get('steps')
    if not isinstance(steps, list) or not steps:
        raise ValueError('the schedule needs a non-empty list "steps"')
    out = []
    for k, s in enumerate(steps):
        if not isinstance(s, dict) or 'at' not in s:
            raise ValueError(f'step {k}: a mapping with "at" is needed, got {s!r}')
        bad = set(s) - STEP_KEYS
        if bad:
            raise ValueError(f'step {k}: unknown keys {sorted(bad)}')
        t = float(s['at'])
        if t < 0:
            raise ValueError(f'step {k}: "at" must be >= 0')
        patch = {'event': str(s.get('event') or f'step{k}')}
        if 'mpc' in s:
            patch['enabled'] = bool(s['mpc'])
        if 'v_ref' in s:
            patch['v_ref'] = float(s['v_ref'])
            if patch['v_ref'] < 0:
                raise ValueError(f'step {k}: v_ref must be >= 0')
        if 'ss' in s:
            if str(s['ss']) not in SS_MODES:
                raise ValueError(f'step {k}: ss must be one of {SS_MODES}')
            patch['ss_mode'] = str(s['ss'])
        if 'ss_gamma' in s:
            patch['ss_gamma'] = float(s['ss_gamma'])
        if 'controlled' in s:
            c = s['controlled']
            patch['controlled'] = [] if c in ('all', None) else [car_name(x, cars, k) for x in c]
        if 'cap' in s:
            if not isinstance(s['cap'], dict):
                raise ValueError(f'step {k}: cap must map car -> speed')
            patch['cap'] = {car_name(car, cars, k): float(v) for car, v in s['cap'].items()}
        if s.get('stop'):
            if not cars:
                raise ValueError(f'step {k}: stop needs the list "cars"')
            patch['cap'] = dict(patch.get('cap', {}), **{c: 0.0 for c in cars})
        if s.get('end'):
            patch['end'] = True
        if 'light' in s:
            if str(s['light']) not in LIGHTS:
                raise ValueError(f'step {k}: light must be one of {LIGHTS}')
            patch['light'] = str(s['light'])
        out.append((t, k, patch))
        if 'for' in s:
            if 'cap' not in s:
                raise ValueError(f'step {k}: "for" needs "cap"')
            out.append((t + float(s['for']), k + 0.5,
                        {'event': patch['event'] + '_release', 'release': list(patch['cap'])}))
    out.sort(key=lambda x: (x[0], x[1]))
    return cars, [(t, p) for t, _, p in out]


def initial_state():
    return {'event': 'start', 'event_seq': 0, 'v_ref': None, 'caps': {},
            'mpc': {'enabled': None, 'ss_mode': None, 'ss_gamma': None, 'controlled': None},
            'light': None, 'end': False}


def apply_patch(state, patch):
    """New state = state + one step (state is not modified)."""
    s = json.loads(json.dumps(state))
    s['event'], s['event_seq'] = patch['event'], s['event_seq'] + 1
    if 'v_ref' in patch:
        s['v_ref'] = patch['v_ref']
    for key in ('enabled', 'ss_mode', 'ss_gamma', 'controlled'):
        if key in patch:
            s['mpc'][key] = patch[key]
    s['caps'].update(patch.get('cap', {}))
    for car in patch.get('release', []):
        s['caps'].pop(car, None)
    if patch.get('end'):
        s['end'] = True
    if 'light' in patch:
        s['light'] = patch['light']
    return s


def state_at(steps, t):
    """Fleet state t seconds after go: every step with time <= t applied in order."""
    s = initial_state()
    for t_step, patch in steps:
        if t_step > t:
            break
        s = apply_patch(s, patch)
    return s


def make_state(state, run, seq, t, stamp=None):
    """JSON text of the fleet state."""
    d = dict(state, run=run, seq=int(seq), t=round(float(t), 2),
             stamp=time.time() if stamp is None else float(stamp))
    return json.dumps(d, separators=(',', ':'))


class FleetApplier:
    """Turns fleet-state messages into the local actions that changed since the last one.

    local: {car V2V name: its ROS namespace} of this machine ('self' for a real SVEA).
    Actions: ('v_ref', v) ('cap', ns, v, car) [v < 0 = no cap] ('mpc_enable', bool)
             ('mpc_config', {v_ref?, ss_mode?, ss_gamma?, controlled?}) ('event', name)
             ('light', 'red' | 'green')
    """

    def __init__(self, local, max_age=10.0):
        self.local = dict(local)
        self.max_age = float(max_age)
        self.run = None
        self.seq = -1
        self.last = None

    def update(self, text, t_rx=None):
        """Actions for one received JSON text ([] if old, repeated or unchanged)."""
        t_rx = time.time() if t_rx is None else float(t_rx)
        try:
            d = json.loads(text)
            run, seq, stamp = str(d['run']), int(d['seq']), float(d['stamp'])
        except (TypeError, ValueError, KeyError):
            return []
        if t_rx - stamp > self.max_age:
            return []                       # an old run delivered again by FleetMQ
        if run != self.run:                 # a new run: apply everything again
            self.run, self.seq, self.last = run, -1, None
        if seq <= self.seq:
            return []
        self.seq = seq
        last = self.last or {'v_ref': None, 'caps': {}, 'event_seq': -1, 'light': None,
                             'mpc': {'enabled': None, 'ss_mode': None, 'ss_gamma': None,
                                     'controlled': None}}
        acts = []
        if d.get('event_seq', 0) != last['event_seq']:
            acts.append(('event', str(d.get('event', ''))))
        if d.get('v_ref') is not None and d['v_ref'] != last['v_ref']:
            acts.append(('v_ref', float(d['v_ref'])))
        caps = {str(k): float(v) for k, v in (d.get('caps') or {}).items()}
        for car, ns in self.local.items():
            new, old = caps.get(car, -1.0), last['caps'].get(car, -1.0)
            if new != old or (self.last is None and car in caps):
                acts.append(('cap', ns, new, car))
        mpc, lm = d.get('mpc') or {}, last['mpc']
        if mpc.get('enabled') is not None and mpc['enabled'] != lm.get('enabled'):
            acts.append(('mpc_enable', bool(mpc['enabled'])))
        cfg = {k: mpc[k] for k in ('ss_mode', 'ss_gamma', 'controlled')
               if mpc.get(k) is not None and mpc[k] != lm.get(k)}
        if d.get('v_ref') is not None and d['v_ref'] != last['v_ref']:
            cfg['v_ref'] = float(d['v_ref'])
        if cfg:
            acts.append(('mpc_config', cfg))
        if d.get('light') in LIGHTS and d['light'] != last['light']:
            acts.append(('light', d['light']))
        self.last = {'v_ref': d.get('v_ref'), 'caps': caps, 'event_seq': d.get('event_seq', 0),
                     'light': d.get('light'),
                     'mpc': {k: mpc.get(k) for k in ('enabled', 'ss_mode', 'ss_gamma',
                                                     'controlled')}}
        return acts


def new_run_id():
    return uuid.uuid4().hex[:8]

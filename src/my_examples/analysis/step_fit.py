#!/usr/bin/env python3
"""Longitudinal model of the SVEA from step_test bags.

    python3 step_fit.py bags/step_small_steps_real_02 bags/step_brake_real_02 ... [--out step_model]

For every step of the speed command (topic step/v_cmd) it measures, on the raw
wheel encoder speed:
    theta, tau  dead time and time constant of a first-order model, fitted
                together by least squares on the first 3 s of the step [s]
    v_ss        steady-state speed (mean of the last second of the step) [m/s]
    a_max       largest slope of the speed during the step [m/s^2] (diagnostic)
    theta10     time until the speed has moved 10% of the step [s] (diagnostic)
Steps are grouped as up / down and from standstill / while moving; a step to a
negative command (brake program with allow_negative) is its own group.

Model fitted (the one used by the MPC and by the plant in simulation):
    v_target(t) = K(u(t - theta))                       static map, table u -> v_ss
    dv/dt       = (v_target - v) / tau
If a_max grows in proportion to the step size, no acceleration limit was
reached: the largest a_max is then only a lower bound of the real limit.

It also estimates the lag of the measurements: IMU acceleration vs derivative of
the wheel speed, and EKF speed (odometry/local) vs wheel speed.

Outputs: a table on screen, <out>.json (model parameters) and <out>.png.
Reads bags with rosbag2_py (inside the container) or with the `mcap` package.
"""
import argparse
import json
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

DT = 0.01            # [s] resampling step
STEP_MIN = 0.05      # [m/s] smallest command change counted as a step
HOLD_MIN = 1.5       # [s] shortest step kept
STILL = 0.05         # [m/s] below this the car is at standstill
FIT_WINDOW = 3.0     # [s] part of each step used for the fit


# ---------------------------------------------------------------- reading
def bag_file(path):
    """Accept a bag folder or an .mcap file."""
    if os.path.isdir(path):
        files = sorted(f for f in os.listdir(path) if f.endswith('.mcap'))
        return os.path.join(path, files[0])
    return path


def extract(topic, msg):
    """(key, value) for the topics we use, None for the others."""
    tail = topic.split('/', 2)[-1]          # drop the namespace (/self or /svea_a)
    if tail == 'step/v_cmd':
        return 'cmd', msg.data
    if tail == 'step/segment':
        return 'seg', msg.data
    if tail == 'mavros/wheel_odometry/velocity':
        return 'vw', msg.twist.twist.linear.x
    if tail == 'odometry/local':
        return 'vo', msg.twist.twist.linear.x
    if tail in ('mavros/imu/data_raw', 'mavros/imu/data'):
        return 'ax', msg.linear_acceleration.x
    if tail == 'mavros/battery':
        return 'bat', msg.voltage
    return None


def read_bag(path):
    """Dict key -> array of (t [s], value), times from the bag receive clock."""
    path = bag_file(path)
    out = {}
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        classes = {}
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            if not _wanted(topic):
                continue
            cls = classes.setdefault(topic, get_message(types[topic]))
            kv = extract(topic, deserialize_message(data, cls))
            if kv:
                out.setdefault(kv[0], []).append((stamp * 1e-9, kv[1]))
    except ImportError:
        from mcap.reader import make_reader
        from mcap_ros2.decoder import DecoderFactory
        with open(path, 'rb') as f:
            reader = make_reader(f, decoder_factories=[DecoderFactory()])
            for _, channel, message, msg in reader.iter_decoded_messages():
                kv = extract(channel.topic, msg)
                if kv:
                    out.setdefault(kv[0], []).append((message.log_time * 1e-9, kv[1]))
    return {k: np.array(v, dtype=float) for k, v in out.items()}


def _wanted(topic):
    tail = topic.split('/', 2)[-1]
    return tail in ('step/v_cmd', 'step/segment', 'mavros/wheel_odometry/velocity', 'odometry/local',
                    'mavros/imu/data_raw', 'mavros/imu/data', 'mavros/battery')


# ---------------------------------------------------------------- helpers
def resample(series, t):
    """Linear interpolation of a (t, value) array on the time grid t."""
    return np.interp(t, series[:, 0], series[:, 1])


def hold(series, t):
    """Zero-order hold (the command is piecewise constant)."""
    i = np.searchsorted(series[:, 0], t, side='right') - 1
    return np.where(i >= 0, series[np.clip(i, 0, None), 1], 0.0)


def smooth(x, n):
    """Centered moving average over n samples."""
    if n < 2:
        return x
    return np.convolve(x, np.ones(n) / n, mode='same')


def lag_xcorr(a, b, max_lag):
    """Lag [samples] that best aligns b to a (b lags a when positive)."""
    a = a - a.mean()
    b = b - b.mean()
    lags = np.arange(-max_lag, max_lag + 1)
    c = [np.dot(a[max(0, -k):len(a) - max(0, k)], b[max(0, k):len(b) - max(0, -k)]) for k in lags]
    return int(lags[int(np.argmax(c))])


def simulate(u_target, v0, theta, tau, a_acc=99.0, a_dec=99.0, before=None, order=1):
    """Model response on the DT grid; u_target = K(u) already mapped to speed.

    before: speed target before the start (default: u_target[0]); a step response
            needs before = v0, otherwise the dead time is not simulated.
    order:  1 = one lag tau, 2 = two equal lags tau in series.
    """
    d = int(round(theta / DT))
    pre = u_target[0] if before is None else before
    target = np.concatenate([np.full(d, pre), u_target])[:len(u_target)]
    v = np.empty_like(target)
    v[0] = v0
    x = v0                                       # state of the first lag when order = 2
    for i in range(1, len(v)):
        if order == 2:
            x += DT * (target[i - 1] - x) / tau
            a = (x - v[i - 1]) / tau
        else:
            a = (target[i - 1] - v[i - 1]) / tau
        v[i] = v[i - 1] + DT * min(max(a, -a_dec), a_acc)
    return v


def fit_step(seg, v0, v_ss):
    """Least squares (theta, tau) of a first-order step response with dead time.

    Model on the DT grid: v[0] = v0, target = v0 before theta and v_ss after,
    v[i] = v[i-1] + DT (target[i-1] - v[i-1]) / tau. Grid search, all tau at once.
    Returns theta [s], tau [s], RMS error [m/s].
    """
    n = len(seg)
    taus = np.arange(0.04, 1.0, 0.02)
    best = (np.inf, 0.0, 0.0)
    for theta in np.arange(0.0, 0.62, 0.02):
        d = int(round(theta / DT))
        target = np.where(np.arange(n) < d, v0, v_ss)
        x = np.full(len(taus), v0, dtype=float)
        out = np.empty((len(taus), n))
        out[:, 0] = x
        for i in range(1, n):
            x = x + DT * (target[i - 1] - x) / taus
            out[:, i] = x
        err = np.sqrt(np.mean((out - seg) ** 2, axis=1))
        j = int(np.argmin(err))
        if err[j] < best[0]:
            best = (float(err[j]), float(theta), float(taus[j]))
    return best[1], best[2], best[0]


# ---------------------------------------------------------------- per step
def analyse_bag(path):
    d = read_bag(path)
    name = os.path.basename(os.path.normpath(path))
    if 'cmd' not in d or 'vw' not in d:
        print(f"{name}: no step/v_cmd or wheel speed, skipped")
        return name, [], {}

    t = np.arange(d['vw'][0, 0], d['vw'][-1, 0], DT)
    u = hold(d['cmd'], t)
    u[t < d['cmd'][0, 0]] = 0.0
    v = resample(d['vw'], t)
    dv = np.gradient(smooth(v, 15), DT)          # 0.15 s window against the encoder noise

    # step times: where the held command changes
    idx = np.flatnonzero(np.abs(np.diff(u)) > STEP_MIN) + 1
    bounds = list(idx) + [len(t)]
    steps = []
    for k, i0 in enumerate(idx):
        i1 = bounds[k + 1]
        u0, u1 = u[i0 - 1], u[i0]
        negative = u1 < 0                        # brake program: short step to a negative command
        if (i1 - i0) * DT < (0.8 if negative else HOLD_MIN):
            continue
        if negative:                             # the next segment (back to 0) shows where it stops
            i1 = min(bounds[k + 2] if k + 2 < len(bounds) else len(t), i0 + int(3.0 / DT))
        v0 = v[max(i0 - 20, 0):i0].mean()
        last = v[max(i1 - int(1.0 / DT), i0):i1]
        v_ss = last.mean()
        dv_ss = v_ss - v0
        rec = dict(bag=name, t=float(t[i0] - t[0]), u0=float(u0), u1=float(u1), v0=float(v0),
                   v_ss=float(v_ss), hold=float((i1 - i0) * DT),
                   dir='neg' if negative else ('up' if u1 > u0 else 'down'),
                   start='still' if abs(v0) < STILL else 'moving')
        if abs(dv_ss) < 0.08:                    # the speed did not really move (dead zone)
            rec.update(theta=None, a_max=None, tau=None)
            steps.append(rec)
            continue
        seg_v = v[i0:min(i1, i0 + int(FIT_WINDOW / DT))]
        moved = np.flatnonzero(np.sign(dv_ss) * (seg_v - v0) > 0.1 * abs(dv_ss))
        theta10 = moved[0] * DT if len(moved) else None
        slope = np.sign(dv_ss) * dv[i0:i1]
        a_max = float(slope.max())
        theta, tau, err = fit_step(seg_v, v0, v_ss)
        rec.update(theta=theta, tau=tau, rms=err, rms_rel=err / abs(dv_ss), theta10=theta10,
                   a_max=a_max, a_per_dv=a_max / abs(dv_ss))
        steps.append(rec)

    # measurement lags, on the moving part only
    lags = {}
    moving = np.abs(v) > STILL
    if 'ax' in d and moving.sum() > 500:
        ax = resample(d['ax'], t)
        ax = smooth(ax - np.median(ax[~moving]) if (~moving).any() else ax, 15)
        lags['wheel_vs_imu'] = lag_xcorr(ax, dv, int(1.0 / DT)) * DT
    if 'vo' in d:
        vo = resample(d['vo'], t)
        lags['ekf_vs_wheel'] = lag_xcorr(v, vo, int(1.0 / DT)) * DT
    if 'bat' in d:
        lags['battery_V'] = (float(d['bat'][0, 1]), float(d['bat'][-1, 1]))
    return name, steps, lags


# ---------------------------------------------------------------- summary
def med(values):
    vals = [x for x in values if x is not None]
    return (float(np.median(vals)), float(np.min(vals)), float(np.max(vals)), len(vals)) if vals else None


def fmt(m, unit=''):
    return f"{m[0]:.2f} {unit} (range {m[1]:.2f}-{m[2]:.2f}, n={m[3]})" if m else '-'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+', help='bag folders (or .mcap files)')
    ap.add_argument('--out', default='step_model', help='prefix of the .json and .png outputs')
    args = ap.parse_args()

    all_steps, all_lags = [], {}
    for b in args.bags:
        name, steps, lags = analyse_bag(b)
        all_steps += steps
        all_lags[name] = lags

    print(f"\n{'bag':26s} {'t':>6s} {'u0':>5s} {'u1':>5s} {'v0':>6s} {'v_ss':>6s} "
          f"{'theta':>6s} {'a_max':>6s} {'tau':>5s}  kind")
    for s in all_steps:
        th = f"{s['theta']:6.2f}" if s['theta'] is not None else '     -'
        am = f"{s['a_max']:6.2f}" if s['a_max'] is not None else '     -'
        ta = f"{s['tau']:5.2f}" if s['tau'] is not None else '    -'
        print(f"{s['bag']:26s} {s['t']:6.1f} {s['u0']:5.2f} {s['u1']:5.2f} {s['v0']:6.2f} {s['v_ss']:6.2f} "
              f"{th} {am} {ta}  {s['dir']}/{s['start']}")

    groups = {}
    for s in all_steps:
        groups.setdefault((s['dir'], s['start']), []).append(s)

    print("\nSummary per group (median, range, number of steps)")
    model = {'groups': {}}
    for (dr, st), ss in sorted(groups.items()):
        fit = [s for s in ss if s['theta'] is not None]
        g = {'theta': med([s['theta'] for s in ss]), 'tau': med([s['tau'] for s in ss]),
             'a_max': med([s['a_max'] for s in ss]), 'a_per_dv': med([s.get('a_per_dv') for s in ss])}
        if len(fit) >= 3:
            dvs = [abs(s['v_ss'] - s['v0']) for s in fit]
            g['corr_a_dv'] = float(np.corrcoef(dvs, [s['a_max'] for s in fit])[0, 1])
        model['groups'][f'{dr}_{st}'] = g
        corr = f" | corr(a, dv) {g['corr_a_dv']:.2f}" if 'corr_a_dv' in g else ''
        print(f"  {dr:4s} from {st:6s}: theta {fmt(g['theta'], 's')} | tau {fmt(g['tau'], 's')}\n"
              f"  {'':16s} a_max {fmt(g['a_max'], 'm/s2')} | a/dv {fmt(g['a_per_dv'], '1/s')}{corr}")

    # the model in one place (what the MPC and the simulated plant use)
    gr = model['groups']
    pick = lambda key, field: (gr.get(key) or {}).get(field)
    taus = [s['tau'] for s in all_steps if s['tau'] is not None and s['dir'] in ('up', 'down')]
    a_obs = [s['a_max'] for s in all_steps if s['a_max'] is not None]
    model['model'] = {
        'theta_up_still': pick('up_still', 'theta')[0] if pick('up_still', 'theta') else None,
        'theta_up_moving': pick('up_moving', 'theta')[0] if pick('up_moving', 'theta') else None,
        'theta_down': pick('down_moving', 'theta')[0] if pick('down_moving', 'theta') else None,
        'tau': float(np.median(taus)) if taus else None,
        'a_limit_lower_bound': float(max(a_obs)) if a_obs else None,
    }
    print("\nModel: " + ", ".join(f"{k} = {v:.2f}" for k, v in model['model'].items() if v is not None))

    # static map from steps that end at a constant command and are long enough
    ss = [s for s in all_steps if s['hold'] >= 2.5 and s['dir'] != 'neg']
    us = sorted({round(s['u1'], 2) for s in ss})
    kmap = []
    print("\nStatic map u -> v_ss (steps held >= 2.5 s)")
    for uu in us:
        vals = [s['v_ss'] for s in ss if round(s['u1'], 2) == uu]
        kmap.append((uu, float(np.median(vals)), float(np.std(vals)), len(vals)))
        gain = f"x{np.median(vals) / uu:.2f}" if uu > 0 else ''
        print(f"  u = {uu:5.2f} -> v = {np.median(vals):5.2f} +- {np.std(vals):.2f} m/s  (n={len(vals)}) {gain}")
    model['static_map'] = [{'u': a, 'v': b, 'std': c, 'n': n} for a, b, c, n in kmap]

    print("\nMeasurement lags (cross-correlation, > 0 = the second signal is late)")
    for name, lg in all_lags.items():
        parts = [f"{k} {v:+.2f} s" for k, v in lg.items() if k != 'battery_V']
        bat = lg.get('battery_V')
        print(f"  {name:26s} " + "  ".join(parts) + (f"  battery {bat[0]:.2f}->{bat[1]:.2f} V" if bat else ''))
    model['lags'] = all_lags
    model['steps'] = all_steps

    with open(f'{args.out}.json', 'w') as f:
        json.dump(model, f, indent=1)
    plot(args.bags, all_steps, kmap, model, f'{args.out}.png')
    print(f"\nwritten {args.out}.json and {args.out}.png")


# ---------------------------------------------------------------- figure
def plot(bags, steps, kmap, model, out):
    fig, axs = plt.subplots(2, 2, figsize=(15, 9))
    # (a) static map
    ax = axs[0, 0]
    if kmap:
        u_, v_, s_, _ = zip(*kmap)
        ax.errorbar(u_, v_, yerr=s_, fmt='o-', color='C0', label='real car')
    uu = np.linspace(0, max([k[0] for k in kmap] + [0.8]), 20)
    ax.plot(uu, uu, '--', color='gray', label='v = command')
    ax.set_xlabel('command u [m/s]'); ax.set_ylabel('steady-state speed [m/s]')
    ax.set_title('Static map'); ax.legend(); ax.grid(alpha=.3)
    # (b) dead time per step
    ax = axs[0, 1]
    kinds = [('up_still', 'C1', 'up from still'), ('up_moving', 'C0', 'up moving'),
             ('down_moving', 'C2', 'down (to u >= 0)'), ('neg_moving', 'C3', 'down to u < 0')]
    rng = np.random.default_rng(0)
    for i, (key, c, _) in enumerate(kinds):
        dr, st = key.split('_')
        th = [s['theta'] for s in steps if s['dir'] == dr and s['start'] == st and s['theta'] is not None]
        ax.scatter(np.full(len(th), i) + rng.uniform(-.12, .12, len(th)), th, color=c)
    ax.set_xticks(range(len(kinds))); ax.set_xticklabels([k[2] for k in kinds])
    ax.set_ylabel('dead time theta [s]'); ax.set_title('Dead time per step'); ax.grid(alpha=.3)
    # (c) slope against step size: a straight line through 0 = first order, a ceiling = acceleration limit
    ax = axs[1, 0]
    for key, c, label in kinds:
        dr, st = key.split('_')
        ss = [s for s in steps if s['dir'] == dr and s['start'] == st and s['a_max'] is not None]
        ax.scatter([abs(s['v_ss'] - s['v0']) for s in ss], [s['a_max'] for s in ss], color=c, label=label)
    tau = model['model'].get('tau')
    if tau:
        xx = np.linspace(0, 1.2, 10)
        ax.plot(xx, xx / tau, '--', color='gray', label=f'first order, tau = {tau:.2f} s')
    ax.set_xlabel('speed change of the step |dv| [m/s]'); ax.set_ylabel('max |acceleration| [m/s²]')
    ax.set_title('Acceleration grows with the step: no limit reached'); ax.legend(); ax.grid(alpha=.3)
    # (d) model vs data on the first bag with steps while moving
    ax = axs[1, 1]
    for b in bags:
        name = os.path.basename(os.path.normpath(b))
        if any(s['bag'] == name and s['start'] == 'moving' for s in steps):
            d = read_bag(b)
            t = np.arange(d['vw'][0, 0], d['vw'][-1, 0], DT)
            u = hold(d['cmd'], t); u[t < d['cmd'][0, 0]] = 0.0
            v = resample(d['vw'], t)
            moving = np.flatnonzero(u > 0)
            if not len(moving):
                continue
            sl = slice(max(moving[0] - 100, 0), min(moving[-1] + 300, len(t)))
            if kmap:
                ku, kv = np.array([k[0] for k in kmap]), np.array([k[1] for k in kmap])
                target = np.interp(u, np.r_[0.0, ku], np.r_[0.0, kv]) * (u > 0)
            else:
                target = u
            mm = model['model']
            if mm.get('theta_up_moving') and mm.get('tau'):
                vm = simulate(target[sl], v[sl][0], mm['theta_up_moving'], mm['tau'], 99.0, 99.0)
                ax.plot(t[sl] - t[sl][0], vm, color='C3', lw=1.5, label='model')
            ax.step(t[sl] - t[sl][0], u[sl], where='post', color='C1', label='command')
            ax.plot(t[sl] - t[sl][0], v[sl], color='C0', lw=1, label='wheel speed')
            ax.set_title(f'Model vs data: {name}')
            break
    ax.set_xlabel('t [s]'); ax.set_ylabel('v [m/s]'); ax.legend(); ax.grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(out, dpi=110)


if __name__ == '__main__':
    main()

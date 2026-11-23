#!/usr/bin/env python3
"""Figures: the simulator now has the actuation delay of the real car.

    python3 team3_docs/sim_delay/make_figures.py [run_id]      (default run_id 01)

Needs the bags of src/my_examples/analysis/sim_step_tests.sh (simulator, models
ideal and real) and the real-car step bags of week 3, all in
src/my_examples/analysis/bags. Runs inside the container (rosbag2_py) or on a
machine with the `mcap` + `mcap-ros2-support` packages.

    fig1_sim_before_after.png   one step in the simulator, ideal vs real model
    fig2_vs_real_car.png        normalised step responses: real car vs both simulators
    fig3_parameters.png         fitted dead time and time constant, three cars
"""
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ANALYSIS = os.path.join(HERE, '..', '..', 'src', 'my_examples', 'analysis')
sys.path.insert(0, ANALYSIS)
import step_fit as sf  # noqa: E402

BAGS = os.path.join(ANALYSIS, 'bags')
RUN = sys.argv[1] if len(sys.argv) > 1 else '01'
REAL = ['step_small_steps_real_01', 'step_small_steps_real_02', 'step_low_map_real_02',
        'step_brake_real_02', 'step_break_neg_real_01']
SIM = {m: [f'step_small_steps_sim_{m}_{RUN}', f'step_low_map_sim_{m}_{RUN}'] for m in ('ideal', 'real')}

# palette of the week-3 figures (light chart surface)
BLUE, ORANGE = '#2a78d6', '#eb6834'
INK, INK2, MUTED, GRID, AXIS, SURF = '#0b0b0b', '#52514e', '#898781', '#e1e0d9', '#c3c2b7', '#fcfcfb'
plt.rcParams.update({
    'figure.facecolor': SURF, 'axes.facecolor': SURF, 'savefig.facecolor': SURF,
    'axes.edgecolor': AXIS, 'axes.labelcolor': INK2, 'xtick.color': MUTED, 'ytick.color': MUTED,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.spines.top': False,
    'axes.spines.right': False, 'font.size': 11, 'axes.titlesize': 13, 'axes.titleweight': 'bold',
    'axes.titlecolor': INK, 'legend.frameon': False, 'legend.labelcolor': INK2, 'lines.linewidth': 2,
})
# one identity per car, same in every figure
STYLE = {
    'real car': dict(color=BLUE, ls='-'),
    'sim, before (ideal)': dict(color=MUTED, ls='--'),
    'sim, now (real model)': dict(color=ORANGE, ls='-'),
}
PRE, POST = 0.5, 2.5      # [s] window around each step


def grid_of(name):
    d = sf.read_bag(os.path.join(BAGS, name))
    t = np.arange(d['vw'][0, 0], d['vw'][-1, 0], sf.DT)
    u = sf.hold(d['cmd'], t)
    u[t < d['cmd'][0, 0]] = 0.0
    return t, u, sf.resample(d['vw'], t)


def collect(names):
    """Steps with a fit, each with its speed and command around the step."""
    out = []
    for name in names:
        if not os.path.exists(os.path.join(BAGS, name)):
            print('missing bag:', name)
            continue
        _, steps, _ = sf.analyse_bag(os.path.join(BAGS, name))
        t, u, v = grid_of(name)
        for s in steps:
            if s['theta'] is None or s['dir'] not in ('up', 'down'):
                continue
            i0 = int(round(s['t'] / sf.DT))
            a, b = i0 - int(PRE / sf.DT), i0 + int(POST / sf.DT)
            if a < 0 or b > len(v):
                continue
            s = dict(s, v=v[a:b], u=u[a:b], norm=(v[a:b] - s['v0']) / (s['v_ss'] - s['v0']))
            out.append(s)
    return out


def group(steps, start, direction='up'):
    return [s for s in steps if s['start'] == start and s['dir'] == direction]


def med(steps, key):
    vals = [s[key] for s in steps if s.get(key) is not None]
    return float(np.median(vals)) if vals else float('nan')


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, name), dpi=150)
    plt.close(fig)
    print('written', name)


def main():
    data = {'real car': collect(REAL),
            'sim, before (ideal)': collect(SIM['ideal']),
            'sim, now (real model)': collect(SIM['real'])}
    tt = np.arange(-int(PRE / sf.DT), int(POST / sf.DT)) * sf.DT

    # ---- fig 1: the same step in the simulator, before and after
    fig, ax = plt.subplots(figsize=(9, 4.8))
    cmd_drawn = False
    for label in ('sim, before (ideal)', 'sim, now (real model)'):
        s = next((x for x in group(data[label], 'moving')
                  if abs(x['u0'] - 0.3) < .01 and abs(x['u1'] - 0.5) < .01), None)
        if s is None:
            continue
        if not cmd_drawn:
            ax.step(tt, s['u'] / 1.27, where='post', color=INK2, lw=1.2,
                    label='command (as steady speed)')
            cmd_drawn = True
        g = group(data[label], 'moving')     # medians of all steps while moving (one step is noisy)
        th = med(g, 'theta')
        ax.plot(tt, s['v'], label=f"{label}: dead time {th:.2f} s, "
                f"tau {med([x for x in data[label] if x['start'] == 'moving'], 'tau'):.2f} s",
                **STYLE[label])
        if label.startswith('sim, now'):
            ax.axvspan(0, th, color=ORANGE, alpha=0.12, lw=0)
            ax.annotate(f'dead time\n{th:.2f} s', (th / 2, 0.98), xycoords=('data', 'axes fraction'),
                        ha='center', va='top', color=INK2, fontsize=10)
    ax.axvline(0, color=AXIS, lw=1)
    ax.set_xlabel('time from the command change [s]'); ax.set_ylabel('speed [m/s]')
    ax.set_title('Simulator, command 0.3 -> 0.5 m/s: now the car reacts late')
    ax.legend(loc='lower right')
    save(fig, 'fig1_sim_before_after.png')

    # ---- fig 2: normalised steps, real car against both simulators
    fig, axs = plt.subplots(1, 2, figsize=(13, 5.8), sharey=True)
    for ax, start, title in [(axs[0], 'still', 'Start from standstill'),
                             (axs[1], 'moving', 'Speed up while moving')]:
        for label, steps in data.items():
            g = group(steps, start)
            if not g:
                continue
            curves = np.array([s['norm'] for s in g])
            if label == 'real car':      # every real step, thin, behind the median
                for c in curves:
                    ax.plot(tt, c, color=BLUE, lw=0.7, alpha=0.25)
            ax.plot(tt, np.median(curves, axis=0),
                    label=f"{label} (n={len(g)}): dead time {med(g, 'theta'):.2f} s", **STYLE[label])
        ax.axvline(0, color=AXIS, lw=1)
        ax.axhline(1, color=AXIS, lw=1)
        ax.set_title(title); ax.set_xlabel('time from the command change [s]')
        ax.set_xlim(-PRE, POST); ax.set_ylim(-0.15, 1.2)
        ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.16))
    axs[0].set_ylabel('normalised speed (v - v0) / (v_ss - v0)')
    fig.suptitle('Step response: the simulator now matches the real car (median, thin lines = single real steps)',
                 color=INK, fontsize=12)
    save(fig, 'fig2_vs_real_car.png')

    # ---- fig 3: parameters side by side
    params = [('dead time\nfrom standstill', 'still', 'up', 'theta'),
              ('dead time\nwhile moving', 'moving', 'up', 'theta'),
              ('time constant\ntau', 'moving', None, 'tau')]
    fig, ax = plt.subplots(figsize=(9, 4.6))
    w = 0.26
    x = np.arange(len(params))
    print(f"\n{'':24s}" + ''.join(f"{p[0].replace(chr(10), ' '):>26s}" for p in params))
    for k, (label, steps) in enumerate(data.items()):
        vals = []
        for _, start, direction, key in params:
            g = [s for s in steps if s['start'] == start and (direction is None or s['dir'] == direction)]
            vals.append(med(g, key))
        print(f"{label:24s}" + ''.join(f"{v:26.2f}" for v in vals))
        st = STYLE[label]
        bars = ax.bar(x + (k - 1) * w, vals, w - 0.02, color=st['color'], label=label,
                      hatch='//' if st['ls'] == '--' else None, edgecolor=SURF, linewidth=0)
        for b, v in zip(bars, vals):
            if np.isfinite(v):
                ax.annotate(f'{v:.2f}', (b.get_x() + b.get_width() / 2, v), xytext=(0, 3),
                            textcoords='offset points', ha='center', color=INK2, fontsize=10)
    ax.set_xticks(x, [p[0] for p in params])
    ax.set_ylabel('[s]')
    ax.set_title('Fitted with step_fit.py on the same step programs')
    ax.set_ylim(0, 0.46)
    ax.legend(loc='upper center', ncol=3)
    ax.grid(axis='x', visible=False)
    save(fig, 'fig3_parameters.png')


if __name__ == '__main__':
    main()

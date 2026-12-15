#!/usr/bin/env python3
"""Figures for the step response / model identification note.

    python3 make_figures.py            (from this folder; bags in src/my_examples/analysis/bags)

Uses the functions of src/my_examples/analysis/step_fit.py.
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
HIGH = ['step_small_steps_real_01', 'step_low_map_real_02', 'step_brake_real_02']   # battery about 11.8 V
LOW = ['step_small_steps_real_02', 'step_break_neg_real_01']                       # battery about 11.35 V

# palette (light chart surface) and chrome
BLUE, ORANGE, AQUA, RED = '#2a78d6', '#eb6834', '#1baf7a', '#e34948'
INK, INK2, MUTED, GRID, AXIS, SURF = '#0b0b0b', '#52514e', '#898781', '#e1e0d9', '#c3c2b7', '#fcfcfb'
plt.rcParams.update({
    'figure.facecolor': SURF, 'axes.facecolor': SURF, 'savefig.facecolor': SURF,
    'axes.edgecolor': AXIS, 'axes.labelcolor': INK2, 'xtick.color': MUTED, 'ytick.color': MUTED,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.spines.top': False,
    'axes.spines.right': False, 'font.size': 11, 'axes.titlesize': 13, 'axes.titleweight': 'bold',
    'axes.titlecolor': INK, 'legend.frameon': False, 'legend.labelcolor': INK2, 'lines.linewidth': 2,
})


def grid_of(name):
    d = sf.read_bag(os.path.join(BAGS, name))
    t = np.arange(d['vw'][0, 0], d['vw'][-1, 0], sf.DT)
    u = sf.hold(d['cmd'], t)
    u[t < d['cmd'][0, 0]] = 0.0
    return t, u, sf.resample(d['vw'], t)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, name), dpi=130)
    plt.close(fig)
    print('written', name)


def main():
    results = {n: sf.analyse_bag(os.path.join(BAGS, n)) for n in HIGH + LOW}
    steps = [s for n in results for s in results[n][1]]
    keys = [('up', 'still'), ('up', 'moving'), ('down', 'moving')]
    th = {k: float(np.median([s['theta'] for s in steps if (s['dir'], s['start']) == k and s['theta'] is not None]))
          for k in keys}
    ta = {k: float(np.median([s['tau'] for s in steps if (s['dir'], s['start']) == k and s['tau'] is not None]))
          for k in keys}
    tau = float(np.median([s['tau'] for s in steps if s['tau'] is not None and s['start'] == 'moving'
                           and s['dir'] in ('up', 'down')]))
    long_steps = [s for s in steps if s['hold'] >= 2.5 and s['dir'] != 'neg']
    us = sorted({round(s['u1'], 2) for s in long_steps})
    kmap = np.array([(u, np.median([s['v_ss'] for s in long_steps if round(s['u1'], 2) == u])) for u in us])
    K = lambda u: np.interp(u, kmap[:, 0], kmap[:, 1]) * (u > 0)
    print(f"theta = {th}\ntau = {ta}\ntau moving = {tau:.2f} s")

    # ---- fig 1: one step, read off theta and tau
    t, u, v = grid_of('step_small_steps_real_02')
    s = next(x for x in results['step_small_steps_real_02'][1] if abs(x['u0'] - 0.3) < .01 and abs(x['u1'] - 0.6) < .01)
    i0 = int(round(s['t'] / sf.DT))
    sl = slice(i0 - 100, i0 + 300)
    tt = (np.arange(sl.stop - sl.start) - 100) * sf.DT
    fig, ax = plt.subplots(figsize=(9, 4.6))
    ax.step(tt, u[sl], where='post', color=MUTED, lw=1.5, label='command u')
    ax.plot(tt, v[sl], color=BLUE, lw=1.4, label='measured speed v (wheel encoders)')
    vm = sf.simulate(np.full(300, s['v_ss']), s['v0'], s['theta'], s['tau'], before=s['v0'])
    ax.plot(tt[100:], vm, color=ORANGE, label=f"model: theta = {s['theta']:.2f} s, tau = {s['tau']:.2f} s")
    v63 = s['v0'] + 0.632 * (s['v_ss'] - s['v0'])
    ax.axvline(s['theta'], color=INK2, lw=1, ls=':')
    ax.axvline(s['theta'] + s['tau'], color=INK2, lw=1, ls=':')
    ax.axhline(v63, color=INK2, lw=1, ls=':')
    ax.annotate('theta', (s['theta'], 0.2), xytext=(-4, 0), textcoords='offset points', color=INK2, ha='right')
    ax.annotate('theta + tau', (s['theta'] + s['tau'], 0.2), xytext=(4, 0), textcoords='offset points', color=INK2)
    ax.annotate('63% of the change', (2.9, v63), xytext=(0, -14), textcoords='offset points', color=INK2, ha='right')
    ax.set_xlim(-1, 3); ax.set_ylim(0, 1.25)
    ax.set_xlabel('time from the command change [s]'); ax.set_ylabel('speed [m/s]')
    ax.set_title('One step, command 0.3 -> 0.6: dead time, then a first-order rise')
    ax.legend(loc='upper left', bbox_to_anchor=(0.0, 0.98))
    save(fig, 'fig1_one_step.png')

    # ---- fig 2: every step while moving, normalised, against the model
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.4), sharey=True)
    for ax, key, title in [(axs[0], ('up', 'moving'), 'Speed up while moving'),
                           (axs[1], ('down', 'moving'), 'Slow down (command >= 0)')]:
        n = 0
        for name in HIGH + LOW:
            t, u, v = grid_of(name)
            for x in results[name][1]:
                if (x['dir'], x['start']) != key or x['theta'] is None:
                    continue
                i0 = int(round(x['t'] / sf.DT))
                seg = v[i0 - 50:i0 + 250]
                if len(seg) < 300:
                    continue
                ax.plot((np.arange(300) - 50) * sf.DT, (seg - x['v0']) / (x['v_ss'] - x['v0']),
                        color=BLUE, lw=0.8, alpha=0.35)
                n += 1
        tm = np.arange(-0.5, 2.5, sf.DT)
        ym = np.where(tm < th[key], 0, 1 - np.exp(-(tm - th[key]) / ta[key]))
        ax.plot([], [], color=BLUE, lw=1.2, label=f'measured, {n} steps')
        ax.plot(tm, ym, color=ORANGE, label=f'model, theta = {th[key]:.2f} s, tau = {ta[key]:.2f} s')
        ax.set_title(title); ax.set_xlabel('time from the command change [s]')
        ax.legend(loc='lower right'); ax.set_ylim(-0.2, 1.25)
    axs[0].set_ylabel('normalised speed (v - v0) / (v_ss - v0)')
    save(fig, 'fig2_all_steps.png')

    # ---- fig 3: static map, two battery levels
    fig, ax = plt.subplots(figsize=(7.5, 4.8))
    for names, c, lab in [(HIGH, BLUE, 'battery about 11.8 V'), (LOW, ORANGE, 'battery about 11.35 V')]:
        pts = [(s['u1'], s['v_ss']) for s in long_steps if s['bag'] in names]
        uu = sorted({round(p[0], 2) for p in pts})
        vv = [np.median([p[1] for p in pts if round(p[0], 2) == x]) for x in uu]
        ax.plot(uu, vv, 'o-', color=c, ms=7, label=lab)
    ax.plot([0, 0.75], [0, 0.75], '--', color=MUTED, lw=1.2, label='v = u (ideal)')
    ax.axvspan(0, 0.15, color=GRID, alpha=0.6, lw=0)
    ax.text(0.075, 0.95, 'dead\nzone', ha='center', va='top', color=INK2)
    ax.set_xlabel('command u [m/s]'); ax.set_ylabel('steady-state speed v_ss [m/s]')
    ax.set_title('Static map: gain about 1.5, minus 6-11% on a lower battery')
    ax.legend(loc='upper left', bbox_to_anchor=(0.2, 1.0))
    save(fig, 'fig3_static_map.png')

    # ---- fig 4: max acceleration against step size
    fig, ax = plt.subplots(figsize=(7.5, 4.8))
    for sel, c, lab in [(lambda x: x['dir'] == 'up', BLUE, 'speed up'),
                        (lambda x: x['dir'] == 'down', AQUA, 'slow down, command >= 0'),
                        (lambda x: x['dir'] == 'neg', RED, 'slow down, command -0.3')]:
        ss = [x for x in steps if sel(x) and x['a_max'] is not None]
        ax.scatter([abs(x['v_ss'] - x['v0']) for x in ss], [x['a_max'] for x in ss], s=40, color=c,
                   edgecolor=SURF, linewidth=1.5, label=lab, zorder=3)
    ok = [x for x in steps if x['dir'] in ('up', 'down') and x['a_max'] is not None]
    dvs = np.array([abs(x['v_ss'] - x['v0']) for x in ok]); ams = np.array([x['a_max'] for x in ok])
    c = float(dvs @ ams / (dvs @ dvs))                      # least squares line through the origin
    xx = np.linspace(0, 1.2, 10)
    ax.plot(xx, c * xx, '--', color=INK2, lw=1.2, label=f'straight line: a_max = {c:.1f} |dv|')
    print(f'a_max / |dv| line: {c:.2f} 1/s')
    ax.set_xlabel('speed change of the step |dv| [m/s]'); ax.set_ylabel('largest |acceleration| [m/s²]')
    ax.set_title('Acceleration grows with the step: no saturation up to 2.2 m/s²')
    ax.legend(loc='upper left')
    save(fig, 'fig4_acceleration.png')

    # ---- fig 5: whole run, model against data
    t, u, v = grid_of('step_small_steps_real_02')
    on = np.flatnonzero(u > 0)
    sl = slice(on[0] - 100, on[-1] + 300)
    vm = sf.simulate(K(u[sl]), v[sl][0], th[('up', 'moving')], tau)
    rms = float(np.sqrt(np.mean((vm - v[sl]) ** 2)))
    tt = t[sl] - t[sl][0]
    fig, ax = plt.subplots(figsize=(12, 4.4))
    ax.step(tt, u[sl], where='post', color=MUTED, lw=1.5, label='command u')
    ax.plot(tt, v[sl], color=BLUE, lw=1.2, label='measured speed')
    ax.plot(tt, vm, color=ORANGE, lw=1.6, label='model')
    ax.set_xlabel('time [s]'); ax.set_ylabel('speed [m/s]')
    ax.set_title(f'Whole run (small_steps, 3 cycles): model error {rms:.3f} m/s RMS')
    ax.set_ylim(-0.1, 1.3)
    ax.legend(loc='upper right', ncol=3)
    save(fig, 'fig5_validation.png')
    print(f'validation RMS {rms:.3f} m/s')


if __name__ == '__main__':
    main()

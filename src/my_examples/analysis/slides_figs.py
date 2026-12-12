#!/usr/bin/env python3
"""Figures of the final presentation (slides), wide and uncrowded. No ROS.

    python3 slides_figs.py --sim bags --lab <full06 host bag> --lab-summary <summary.csv> --out <dir>

--sim       folder with the bags of ring_vs_idm_batch.sh (vs_<scenario>_a<a>_T<T>, 7 sim cars)
--lab       host bag of the lab run full06 (ring_full, 4 simulated + 4 real SVEAs)
--lab-summary  summary.csv of lab_present.py (full06, full03 and the simulation sim8)

Every figure is 16.64 x 5 in (the figure area of a 1920 x 1080 slide) at 150 dpi, with no
title: the slide carries the claim. Speeds of every car vs time, one short window per test.
"""
import argparse
import csv
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

import ring_metrics as rm
import lab_present as lp

PAPER = '#F7F6F2'
INK, INK2, MUTED, GRID = '#14213D', '#4A5568', '#6B7385', '#DDE1E8'
MPC = '#2F6FDB'        # cars driven by the MPC
IDM = '#9AA3B5'        # cars driven by the IDM
HIT = '#E0702F'        # the car that brakes
SHADE = '#F6DCCB'      # the 3 s stop
RED_BG, GREEN_BG = '#F7DEDA', '#DCEFE0'
W, H = 16.64, 5.0

plt.rcParams.update({
    'figure.facecolor': PAPER, 'axes.facecolor': PAPER, 'savefig.facecolor': PAPER,
    'font.size': 17, 'axes.labelsize': 18, 'xtick.labelsize': 16, 'ytick.labelsize': 16,
    'axes.edgecolor': GRID, 'axes.labelcolor': INK2, 'xtick.color': MUTED, 'ytick.color': MUTED,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.titlesize': 19,
    'axes.titleweight': 'bold', 'axes.titlecolor': INK, 'axes.titlelocation': 'left',
    'axes.titlepad': 12, 'legend.frameon': False, 'legend.fontsize': 16,
    'legend.labelcolor': INK2,
})


def grid(ax):
    ax.grid(axis='y', color=GRID, lw=1.0)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, pad=6)


def save(fig, out, name):
    fig.savefig(os.path.join(out, name + '.png'), dpi=150)
    plt.close(fig)
    print('  ', name)


def smooth(v, k=5):
    """Moving average that keeps the ends (no drop to zero at the window edges)."""
    p = np.pad(v, (k // 2, k - 1 - k // 2), mode='edge')
    return np.convolve(p, np.ones(k) / k, mode='valid')


# ------------------------------------------------------------------------- simulation
SIM_CTRL = {'idm': [], 'mpc': list('abcdefg'), 'mpc_pf': list('abcdefg'),
            'mpc_3of7': ['a', 'd', 'f'], 'mpc_1of7': ['d']}
PARAMS = ((0.5, 1.0), (1.0, 0.8), (1.0, 1.5))


def sim_panel(ax, path, ctrl, t1=-5, t2=60):
    cars, _, caps = rm.read_bag(path)
    hit, td, te, _ = rm.disturbance(caps)
    tg = np.arange(td + t1, td + t2, 0.1)
    ax.axvspan(0, te - td, color=SHADE, lw=0)
    for c, d in sorted(cars.items()):
        v = smooth(np.interp(tg, d['t'], d['v']))
        if c == hit:
            kw = dict(color=HIT, lw=2.6, zorder=4)
        elif c[-1] in ctrl:
            kw = dict(color=MPC, lw=2.0, zorder=3)
        else:
            kw = dict(color=IDM, lw=1.8, zorder=2)
        ax.plot(tg - td, v, **kw)
    ax.set_xlim(t1, t2)
    ax.set_ylim(-0.05, 1.5)
    ax.set_yticks([0, 0.4, 0.8, 1.2])
    grid(ax)
    return rm.recovery_time(cars, td)


def fig_sim(scen, sim, out):
    fig, axes = plt.subplots(1, 3, figsize=(W, H), sharey=True)
    for ax, (a, T) in zip(axes, PARAMS):
        rec = sim_panel(ax, os.path.join(sim, f'vs_{scen}_a{a}_T{T}'), SIM_CTRL[scen])
        verdict = f'calm after {rec:.0f} s' if rec is not None else 'never calm again'
        ax.set_title(f'a = {a} m/s²,  T = {T} s')
        ax.text(0.98, 0.97, verdict, transform=ax.transAxes, ha='right', va='top', fontsize=18,
                fontweight='bold', color=HIT if rec is None or rec > 30 else MPC,
                bbox=dict(facecolor=PAPER, edgecolor='none', pad=3))
        ax.set_xlabel('time from the stop [s]')
    axes[0].set_ylabel('speed [m/s]')
    fig.tight_layout(w_pad=2.0)
    save(fig, out, f'sim_{scen}')


# ------------------------------------------------------------------------------- lab
def lab_style(r, i, hit, ctrl):
    name = r['names'][i]
    real = lp.is_real(name)
    if name == hit:
        return dict(color=HIT, lw=3.0 if real else 2.4, zorder=5)
    c = MPC if name in ctrl else IDM
    return dict(color=c, lw=2.8 if real else 1.5, zorder=4 if real else 3,
                ls='-' if real else (0, (4, 2)))


def lab_speeds(ax, r, t_ref, t1, t2, ctrl, hit=None, ctrl_after=None, t_switch=None):
    """Speed of every car; before t_switch (relative) the cars use ctrl, after it ctrl_after."""
    m = lp.window(r, t_ref + t1, t_ref + t2)
    tt = r['g'][m] - t_ref
    for i in range(r['n']):
        v = smooth(r['v'][i, m], 7)
        if t_switch is None:
            ax.plot(tt, v, **lab_style(r, i, hit, ctrl))
        else:
            a = tt <= t_switch
            ax.plot(tt[a], v[a], **lab_style(r, i, hit, ctrl))
            ax.plot(tt[~a], v[~a], **lab_style(r, i, hit, ctrl_after))
    ax.set_xlim(t1, t2)
    ax.set_ylim(-0.05, 1.35)
    grid(ax)


def lab_legend(fig, hit=True, idm=True, mpc=True, y=0.0, extra=()):
    h, lab = [], []
    if hit:
        h.append(Line2D([], [], color=HIT, lw=3))
        lab.append('car that stops for 3 s')
    if mpc:
        h.append(Line2D([], [], color=MPC, lw=3))
        lab.append('MPC')
    if idm:
        h.append(Line2D([], [], color=IDM, lw=3))
        lab.append('IDM')
    h += [Line2D([], [], color=INK2, lw=3), Line2D([], [], color=INK2, lw=1.5, ls=(0, (4, 2)))]
    lab += ['real SVEA', 'simulated car']
    for hh, ll in extra:
        h.append(hh)
        lab.append(ll)
    fig.legend(h, lab, loc='lower center', ncol=len(h), bbox_to_anchor=(0.5, y),
               handlelength=2.2, columnspacing=2.0)


def fig_lab_ghostjam(r, out):
    tb = r['ev']['idm_brake']
    hit = r['names'][1]
    fig, ax = plt.subplots(figsize=(W, H))
    ax.axvspan(0, 3, color=SHADE, lw=0)
    lab_speeds(ax, r, tb, -5, 58, [], hit)
    ax.set_xlabel('time from the stop [s]')
    ax.set_ylabel('speed [m/s]')
    lab_legend(fig, mpc=False)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    save(fig, out, 'lab_ghostjam')
    return lp.metrics(r, tb, tb + 40)


def fig_lab_rescue(r, out):
    t_on = r['ev']['mpc_rescue']
    t_jam = r['ev']['idm_jam'] - t_on
    hit = r['names'][1]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(W, H + 0.6), sharex=True,
                                 gridspec_kw=dict(height_ratios=[2.6, 1]))
    a1.axvspan(t_jam, t_jam + 3, color=SHADE, lw=0)
    lab_speeds(a1, r, t_on, -62, 50, [], hit, r['names'], 0.0)
    m = lp.window(r, t_on - 62, t_on + 50)
    tt = r['g'][m] - t_on
    sp = smooth(r['v'][:, m].std(0), 9)
    a2.plot(tt[tt <= 0], sp[tt <= 0], color=IDM, lw=2.4)
    a2.plot(tt[tt > 0], sp[tt > 0], color=MPC, lw=2.4)
    a2.set_ylim(0, 0.55)
    a2.set_yticks([0, 0.25, 0.5])
    grid(a2)
    for ax in (a1, a2):
        ax.axvline(0, color=INK, lw=1.6, ls='--')
    a1.set_ylim(-0.05, 1.55)
    a1.set_yticks([0, 0.5, 1.0])
    a1.text(1.2, 1.38, 'MPC switched on', color=MPC, fontsize=18, fontweight='bold')
    a1.text(t_jam + 4, 1.38, 'IDM: one car stops for 3 s, the wave never dies', color=INK2, fontsize=18,
            fontweight='bold')
    a1.set_ylabel('speed [m/s]')
    a2.set_ylabel('spread\n[m/s]')
    a2.set_xlabel('time from the MPC switch-on [s]')
    lab_legend(fig)
    fig.tight_layout(rect=(0, 0.07, 1, 1), h_pad=0.6)
    save(fig, out, 'lab_rescue')
    return lp.metrics(r, t_on - 50, t_on), lp.metrics(r, t_on + 10, t_on + 50)


def fig_lab_ss(r, out):
    hit = r['names'][1]
    fig, axes = plt.subplots(1, 3, figsize=(W, H), gridspec_kw=dict(width_ratios=[1, 1, 1.05]))
    res = {}
    for ax, (ev, name) in zip(axes[:2], (('mpc_brake', 'MPC'), ('mpc_ss_pf_brake',
                                                                'MPC + string-stability bound'))):
        tb = r['ev'][ev]
        ax.axvspan(0, 3, color=SHADE, lw=0)
        lab_speeds(ax, r, tb, -5, 30, r['names'], hit)
        mt = lp.metrics(r, tb, tb + 30)
        res[ev] = mt
        ax.set_title(name)
        ax.set_xlabel('time from the stop [s]')
    axes[1].set_yticklabels([])
    axes[0].set_ylabel('speed [m/s]')
    ax = axes[2]
    x = np.arange(r['n'])
    for ev, name, c, mk, ls in (('mpc_brake', 'MPC', MPC, 'o', '-'),
                                ('mpc_ss_pf_brake', 'MPC + bound', INK, 's', '--')):
        d = lp.string_dips(r, ev)
        res[ev + '_dips'] = d
        ax.plot(x, d, color=c, marker=mk, ms=10, lw=2.4, ls=ls, label=name)
    ax.set_xticks(x)
    ax.set_xticklabels(['stops'] + [str(k) for k in x[1:]])
    ax.set_ylim(0, 0.9)
    ax.set_title('Speed drop along the string')
    ax.set_xlabel('car behind the one that stops')
    ax.set_ylabel('largest drop [m/s]')
    ax.legend(loc='upper right')
    grid(ax)
    lab_legend(fig, idm=False)
    fig.tight_layout(rect=(0, 0.08, 1, 1), w_pad=2.0)
    save(fig, out, 'lab_ss')
    return res


FEW = ['yuhao_a', 'yuhao_c', 'svea7', 'svea2']


def fig_lab_few(r, out):
    hit = r['names'][1]
    fig, axes = plt.subplots(1, 2, figsize=(W, H), sharey=True)
    res = {}
    for ax, (ev, ctrl, name) in zip(axes, (('mpc_brake', r['names'], 'MPC on all 8 cars'),
                                           ('mpc_few_brake', FEW, 'MPC on 4 of 8, IDM on the rest'))):
        tb = r['ev'][ev]
        ax.axvspan(0, 3, color=SHADE, lw=0)
        lab_speeds(ax, r, tb, -5, 40, ctrl, hit)
        mt = lp.metrics(r, tb, tb + 40)
        res[ev] = mt
        ax.set_title(f'{name}  ·  spread {mt["spread"]:.2f} m/s')
        ax.set_xlabel('time from the stop [s]')
    axes[0].set_ylabel('speed [m/s]')
    lab_legend(fig)
    fig.tight_layout(rect=(0, 0.08, 1, 1), w_pad=2.5)
    save(fig, out, 'lab_few')
    return res


def fig_lab_steps(r, out):
    fig, axes = plt.subplots(1, 2, figsize=(W, H), sharey=True)
    res = {}
    for ax, (ev, ctrl, name) in zip(axes, (('mpc_step_04', r['names'], 'MPC'),
                                           ('idm_step_04', [], 'IDM'))):
        t0 = r['ev'][ev]
        lab_speeds(ax, r, t0, -8, 75, ctrl)
        ax.plot([0, 40, 40, 75], [0.4, 0.4, 0.6, 0.6], color=INK, lw=2.2,
                ls=(0, (2, 2)), zorder=6)
        m1 = lp.metrics(r, t0 + 20, t0 + 40)
        m2 = lp.metrics(r, t0 + 60, t0 + 80)
        res[ev] = (m1, m2)
        ax.set_title(f'{name}  ·  spread {m1["spread"]:.2f} / {m2["spread"]:.2f} m/s')
        ax.set_xlabel('time from the step to 0.4 m/s [s]')
    axes[0].set_ylabel('speed [m/s]')
    lab_legend(fig, hit=False, extra=[(Line2D([], [], color=INK, lw=2.2, ls=(0, (2, 2))),
                                       'reference speed')])
    fig.tight_layout(rect=(0, 0.08, 1, 1), w_pad=2.5)
    save(fig, out, 'lab_steps')
    return res


def fig_lab_light(r, out):
    cyc = {}
    for tr, tg in lp.greens(r):
        mo = lp.mode_at(r, tg - 1)
        cyc.setdefault(mo, (tr, tg))
    fig, axes = plt.subplots(1, 3, figsize=(W, H), gridspec_kw=dict(width_ratios=[1.25, 1.25, 1]))
    res = {}
    for ax, mode in zip(axes[:2], ('IDM', 'MPC')):
        tr, tg = cyc[mode]
        ax.axvspan(tr - tg, 0, color=RED_BG, lw=0)
        ax.axvspan(0, 10, color=GREEN_BG, lw=0)
        lab_speeds(ax, r, tg, tr - tg - 3, 14, r['names'] if mode == 'MPC' else [])
        q = lp.queue_startup(r, tg)
        res[mode] = q
        ax.set_title(f'{mode}: last car moves after {q[-1]:.1f} s')
        ax.set_xlabel('time from green [s]')
    axes[1].set_yticklabels([])
    axes[0].set_ylabel('speed [m/s]')
    ax = axes[2]
    for mode, c, mk in (('IDM', IDM, 'o'), ('MPC', MPC, 's')):
        first = True
        for tr, tg in lp.greens(r):
            if lp.mode_at(r, tg - 1) != mode:
                continue
            q = lp.queue_startup(r, tg)
            if len(q) < 2:
                continue
            ax.plot(np.arange(1, len(q) + 1), q, color=c, marker=mk, ms=10, lw=2.4,
                    label=mode if first else None)
            first = False
    ax.set_title('Every green, both runs')
    ax.set_xlabel('place in the queue')
    ax.set_ylabel('starts after green [s]')
    ax.legend(loc='upper left')
    grid(ax)
    lab_legend(fig, hit=False)
    fig.tight_layout(rect=(0, 0.08, 1, 1), w_pad=2.0)
    save(fig, out, 'lab_light')
    return res


def fig_sim_vs_lab(path, out):
    rows = list(csv.DictReader(open(path)))
    tests = (('brake', 'one car stops 3 s'), ('jam', 'jam, then MPC on'), ('green', 'traffic light'))
    fig, axes = plt.subplots(1, 2, figsize=(W, H))
    for ax, key, lab in ((axes[0], 'spread', 'speed spread [m/s]'),
                         (axes[1], 'stopped_pct', 'time stopped [%]')):
        x = np.arange(len(tests))
        for mode, base, c in (('IDM', -0.21, IDM), ('MPC', 0.21, MPC)):
            for src, dx, alpha, hatch in (('sim', -0.095, 0.45, '//'), ('lab', 0.095, 1.0, '')):
                vals = []
                for t, _ in tests:
                    v = [float(r_[key]) for r_ in rows if r_['test'] == t and r_['mode'] == mode
                         and (r_['run'].startswith('sim') == (src == 'sim'))]
                    vals.append(np.mean(v))
                    if src == 'lab':
                        ax.scatter([x[len(vals) - 1] + base + dx] * len(v), v, color=INK, s=22,
                                   zorder=5)
                ax.bar(x + base + dx, vals, 0.18, color=c, alpha=alpha, hatch=hatch,
                       edgecolor=PAPER, lw=2)
        ax.set_xticks(x)
        ax.set_xticklabels([t[1] for t in tests])
        ax.set_ylabel(lab)
        grid(ax)
    from matplotlib.patches import Patch
    h = [Patch(facecolor=IDM, alpha=0.45, hatch='//', edgecolor=PAPER), Patch(facecolor=IDM),
         Patch(facecolor=MPC, alpha=0.45, hatch='//', edgecolor=PAPER), Patch(facecolor=MPC),
         Line2D([], [], color=INK, marker='o', ls='', ms=6)]
    fig.legend(h, ['IDM, simulation', 'IDM, lab', 'MPC, simulation', 'MPC, lab',
                   'each lab run'], loc='lower center', ncol=5, bbox_to_anchor=(0.5, 0.0))
    fig.tight_layout(rect=(0, 0.08, 1, 1), w_pad=3.0)
    save(fig, out, 'sim_vs_lab')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--sim', required=True)
    ap.add_argument('--lab', required=True)
    ap.add_argument('--lab-summary', required=True)
    ap.add_argument('--out', default='slides')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    for scen in SIM_CTRL:
        fig_sim(scen, a.sim, a.out)
    r = lp.prepare(a.lab, 'yuhao_a,yuhao_b,yuhao_c,yuhao_d,svea7,svea1,svea2,svea4'.split(','))
    print('ghost jam', fig_lab_ghostjam(r, a.out))
    print('rescue', fig_lab_rescue(r, a.out))
    print('ss', fig_lab_ss(r, a.out))
    print('few', fig_lab_few(r, a.out))
    print('steps', fig_lab_steps(r, a.out))
    print('light', fig_lab_light(r, a.out))
    fig_sim_vs_lab(a.lab_summary, a.out)


if __name__ == '__main__':
    main()

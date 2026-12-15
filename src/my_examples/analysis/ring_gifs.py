#!/usr/bin/env python3
"""GIFs of the ring road for the README: top view of the cars, one ring per panel. No ROS.

    python3 ring_gifs.py [--only hero,lights,late,share,lab] [--lab-bag <full06_host dir>]
                         [--out ../../../team3_docs/media/gifs]

  hero    IDM vs MPC, the same 3 s slowdown of one car (vs_idm / vs_mpc, a 0.5 T 1.0)
  lights  red -> green at the ring light, IDM vs MPC (full_sim_8, ring_full schedule)
  late    IDM ghost jam, then the MPC switched on inside it (vs_mpc_late)
  share   MPC on 7, 3 and 1 of the 7 cars vs IDM, after the same slowdown (vs_mpc_3of7 ...)
  lab     lab 2026-12-09 (run full06, 4 real SVEAs + 4 simulated): IDM vs MPC, same brake

Bags: bags/<name> of ring_test.sh / ring_vs_idm_batch.sh / ring_experiment_sim.sh; the lab
host bag is in lab_bags/2026-12-09/yuhao_bags.tgz on branch nikita_lab_bags.
Each car is coloured by its speed (dark = stopped). MPC-controlled cars have a dark outline
when only some cars are controlled. Needs mcap, mcap-ros2-support, matplotlib and ffmpeg.
"""
import argparse
import glob
import math
import os
import subprocess
import tempfile

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker
from matplotlib.animation import FuncAnimation, FFMpegWriter
from matplotlib.colors import LinearSegmentedColormap, PowerNorm
from matplotlib.patches import Circle, FancyBboxPatch, Polygon

import ring_metrics as rm

HERE = os.path.dirname(os.path.abspath(__file__))
BAGS = os.path.join(HERE, 'bags')
CX, CY, R = rm.CX, rm.CY, rm.R
CAR_L, CAR_W = 0.586, 0.30
LIGHT_ANGLE = math.radians(20.0)          # floor2 ring_light_angle
RED, GREEN = '#d93b2b', '#2e9e4f'
NORM = PowerNorm(2.0, 0.0, 1.0)
FPS = 12
RENDER_DPI = 200      # frames drawn at 1600 px wide (8 in), then
GIF_WIDTH = 1200      # scaled down with lanczos: sharp text, shown at 800 px in the README


# ----------------------------------------------------------------------------- data
class Run:
    """Cars on a 0.1 s grid: names, g, th (unwrapped angle), v; plus events in run time."""

    def __init__(self, names, g, th, v, light=None):
        self.names, self.g, self.th, self.v, self.light = names, g, th, v, light or []

    def at(self, t):
        th = np.array([np.interp(t, self.g, x) for x in self.th])
        v = np.array([np.interp(t, self.g, x) for x in self.v])
        return th, v

    def light_at(self, t):
        s = None
        for tl, st in self.light:
            if tl > t:
                break
            s = st
        return s

    def mean_v(self, t1, t2):
        m = (self.g >= t1) & (self.g < t2)
        return float(self.v[:, m].mean())


def to_grid(t, ang, g):
    return np.interp(g, t, np.unwrap(ang))


def load_batch(name):
    """A ring_test.sh bag: odometry of every car, the slowdown, the first MPC message."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    path = glob.glob(os.path.join(BAGS, name, '*.mcap'))[0]
    od, mpc = {}, []
    fac, dec = DecoderFactory(), {}
    with open(path, 'rb') as f:
        for sch, ch, msg in make_reader(f).iter_messages():
            t = msg.log_time * 1e-9
            if ch.topic.endswith('odometry/local') or ch.topic == '/mpc/status':
                if ch.id not in dec:
                    dec[ch.id] = fac.decoder_for(ch.message_encoding, sch)
            if ch.topic.endswith('odometry/local'):
                m = dec[ch.id](msg.data)
                p = m.pose.pose.position
                od.setdefault(ch.topic.split('/')[1], []).append((t, p.x, p.y, m.twist.twist.linear.x))
            elif ch.topic == '/mpc/status':
                mpc.append(t)
    t0 = min(r[0][0] for r in od.values())
    names = sorted(od)
    t_end = min(r[-1][0] for r in od.values()) - t0
    g = np.arange(0.0, t_end, 0.1)
    th, v = [], []
    for c in names:
        a = np.array(sorted(od[c]))
        th.append(to_grid(a[:, 0] - t0, np.arctan2(a[:, 2] - CY, a[:, 1] - CX), g))
        v.append(np.interp(g, a[:, 0] - t0, a[:, 3]))
    run = Run(names, g, np.array(th), np.array(v))
    cars, _, caps = rm.read_bag(os.path.join(BAGS, name))
    run.car_d, run.td, run.te, _ = rm.disturbance(caps)
    run.t_mpc = (min(mpc) - t0) if mpc else None
    run.recovery = rm.recovery_time(cars, run.td)
    return run


def load_exp(path, names):
    """A host bag of experiment.py (ring_full): V2V states, /scenario/event, /light_a/state."""
    import lab_present as lp
    r = lp.prepare(path, names)
    run = Run(names, r['g'], np.unwrap(r['ang'], axis=1), r['v'],
              [(t, str(s)) for t, s in r['light']])
    run.ev = r['ev']
    return run


# ----------------------------------------------------------------------------- drawing
class Panel:
    """One ring. t_ref: time of the run at clock 0. phases: [(clock time, text)] shown in the
    middle; ctl: names of the MPC cars to outline; braking: (car, t1, t2) in clock time;
    mode: [(clock time, 'IDM' | 'MPC')]; done_at: clock time of 'back to uniform flow'."""

    def __init__(self, run, t_ref, title, phases=(), ctl=(), braking=None, mode=(),
                 light=False, real=(), done_at=None, labels=True, done_text=None):
        self.run, self.t_ref, self.title = run, t_ref, title
        self.phases, self.ctl, self.braking, self.mode = list(phases), set(ctl), braking, list(mode)
        self.light, self.real, self.done_at, self.labels = light, set(real), done_at, labels
        self.done_text = done_text


def pick(items, t, default=''):
    out = default
    for t0, x in items:
        if t >= t0:
            out = x
    return out


# ----------------------------------------------------------------------------- themes
def _cm(colors):
    return LinearSegmentedColormap.from_list('speed', colors)


THEMES = {
    # light, the README palette; speed as one blue ramp (dark = stopped)
    'clean': dict(
        bg='#fcfcfb', road='#e4e3dc', inner='#fcfcfb', lane=None, card=None,
        ink='#0b0b0b', ink2='#52514e', muted='#898781', alert='#eb6834',
        cmap=_cm(['#0d366b', '#184f95', '#256abf', '#3987e5', '#86b6ef', '#cde2fb']), gamma=2.0,
        brake='#eb6834', ctl='#0b0b0b', car_edge='#fcfcfb', idm='#eb6834', mpc='#2a78d6',
        round=0.07, glow=False, font='DejaVu Sans', title_font='DejaVu Sans'),
    # dark background, violet accents; stopped cars turn hot pink
    'violet': dict(
        bg='#0f0b1e', road='#221a3d', inner='#0f0b1e', lane='#3a2f63', card='#151029',
        ink='#f4f0ff', ink2='#b8aedb', muted='#7b70a6', alert='#ff5c8a',
        cmap=_cm(['#ff3d71', '#d63aa5', '#9b4dff', '#a98bff', '#d9ccff']), gamma=1.4,
        brake='#ffc94d', ctl='#f4f0ff', car_edge='#0f0b1e', idm='#ff5c8a', mpc='#a98bff',
        round=0.10, glow=True, font='DejaVu Sans', title_font='DejaVu Sans'),
    # asphalt road with lane marks, traffic-light speed scale (red = stopped, green = free flow)
    'traffic': dict(
        bg='#f3f4f6', road='#3b3f46', inner='#f3f4f6', lane='#e9ecef', card=None,
        ink='#111827', ink2='#4b5563', muted='#9ca3af', alert='#dc2626',
        cmap=_cm(['#d62828', '#f77f00', '#fcbf49', '#90be6d', '#2a9d55']), gamma=1.0,
        brake='#2563eb', ctl='#111827', car_edge='#ffffff', idm='#dc2626', mpc='#2563eb',
        round=0.08, glow=False, font='DejaVu Sans', title_font='DejaVu Sans'),
    # warm paper, ink-coloured cars, serif titles, sharp boxes
    'paper': dict(
        bg='#f6f1e7', road='#e3dac7', inner='#f6f1e7', lane=None, card=None,
        ink='#2b2925', ink2='#5d574c', muted='#9b9384', alert='#c0441a',
        cmap=_cm(['#c0441a', '#a5603f', '#7d6f5f', '#57524a', '#2f2c28']), gamma=1.2,
        brake='#c0441a', ctl='#2b2925', car_edge='#f6f1e7', idm='#c0441a', mpc='#1f3b73',
        round=0.0, glow=False, font='DejaVu Serif', title_font='DejaVu Serif'),
    # deep navy "control room", teal for flowing cars, amber for stopped ones
    'navy': dict(
        bg='#0a1a2a', road='#13314a', inner='#0a1a2a', lane='#21506f', card='#0e2236',
        ink='#e8f4ff', ink2='#9fc0d8', muted='#5f87a3', alert='#ffb020',
        cmap=_cm(['#ffb020', '#f2793a', '#1fb6a6', '#5fe0d0', '#c8fff6']), gamma=1.3,
        brake='#ff5d73', ctl='#e8f4ff', car_edge='#0a1a2a', idm='#ffb020', mpc='#2ee6c8',
        round=0.10, glow=True, font='DejaVu Sans Mono', title_font='DejaVu Sans'),
    # dark synthwave: deep purple, neon pink for stopped cars, cyan for free flow
    'synth': dict(
        bg='#120a24', road='#2a1650', inner='#120a24', lane='#5b2a86', card=None,
        ink='#fdf4ff', ink2='#d4b8f0', muted='#8f6fb8', alert='#ff2e88',
        cmap=_cm(['#ff2e88', '#c13cf0', '#7a5cff', '#3fb6ff', '#7ff6ff']), gamma=1.3,
        brake='#ffe14d', ctl='#fdf4ff', car_edge='#120a24', idm='#ff2e88', mpc='#3fd8ff',
        round=0.12, glow=True, font='DejaVu Sans', title_font='DejaVu Sans'),
    # light lavender: white page, violet accents, stopped cars deep plum
    'lavender': dict(
        bg='#fbfaff', road='#ebe6fb', inner='#fbfaff', lane=None, card=None,
        ink='#1e1537', ink2='#5b5277', muted='#9d95b8', alert='#b5179e',
        cmap=_cm(['#3c0d66', '#5b21b6', '#7c3aed', '#9f7aea', '#b79cf5']), gamma=1.6,
        brake='#f59e0b', ctl='#1e1537', car_edge='#fbfaff', idm='#b5179e', mpc='#7c3aed',
        round=0.10, glow=False, font='DejaVu Sans', title_font='DejaVu Sans'),
    # graphite: near-black, grey cars, one red accent for stopped ones
    'graphite': dict(
        bg='#111214', road='#24262a', inner='#111214', lane=None, card='#17181b',
        ink='#f2f2f2', ink2='#a9abb0', muted='#6b6e75', alert='#ff4d4d',
        cmap=_cm(['#ff4d4d', '#b4545a', '#6f7178', '#a4a7ad', '#e6e7ea']), gamma=1.3,
        brake='#ffc247', ctl='#f2f2f2', car_edge='#111214', idm='#ff4d4d', mpc='#e6e7ea',
        round=0.06, glow=False, font='DejaVu Sans', title_font='DejaVu Sans'),
    # nord: cool slate, frost blues, aurora red/yellow
    'nord': dict(
        bg='#2e3440', road='#3b4252', inner='#2e3440', lane='#4c566a', card=None,
        ink='#eceff4', ink2='#d8dee9', muted='#8a93a6', alert='#bf616a',
        cmap=_cm(['#bf616a', '#d08770', '#ebcb8b', '#88c0d0', '#8fbcbb']), gamma=1.1,
        brake='#ebcb8b', ctl='#eceff4', car_edge='#2e3440', idm='#d08770', mpc='#88c0d0',
        round=0.08, glow=False, font='DejaVu Sans', title_font='DejaVu Sans'),
    # forest: dark green, lime for free flow, amber for stopped
    'forest': dict(
        bg='#0d1a14', road='#1b3326', inner='#0d1a14', lane='#2c4d3a', card='#11231a',
        ink='#eef8f0', ink2='#a9cdb4', muted='#6b9179', alert='#ffb347',
        cmap=_cm(['#ffb347', '#e9893a', '#5fae5a', '#9be15d', '#d8ffb0']), gamma=1.3,
        brake='#ff6b6b', ctl='#eef8f0', car_edge='#0d1a14', idm='#ffb347', mpc='#9be15d',
        round=0.10, glow=True, font='DejaVu Sans', title_font='DejaVu Sans'),
}
# graphite variants: same near-black base and grey cars, different accents and details
_G = THEMES['graphite']
THEMES.update({
    # red for stopped cars, electric blue for the MPC, lane marks
    'graphite_blue': dict(_G, lane='#33363c', mpc='#4da3ff', ctl='#4da3ff',
                          cmap=_cm(['#ff4d4d', '#a8565c', '#6f7178', '#a4a7ad', '#e6e7ea'])),
    # amber for stopped cars and the IDM, red outline for the braking car, no cards, sharper boxes
    'graphite_amber': dict(_G, card=None, alert='#ffb000', idm='#ffb000', brake='#ff4d4d', round=0.03,
                           cmap=_cm(['#ffb000', '#b9873a', '#6f7178', '#a4a7ad', '#e6e7ea'])),
    # violet accent for the MPC, pink-red for stopped cars, lane marks
    'graphite_violet': dict(_G, lane='#33363c', alert='#ff4d6d', idm='#ff4d6d', mpc='#a78bfa', ctl='#a78bfa',
                            cmap=_cm(['#ff4d6d', '#a9566a', '#6f7178', '#a4a7ad', '#e6e7ea'])),
    # the base with a soft glow around the cars and lane marks
    'graphite_glow': dict(_G, glow=True, lane='#2e3035', round=0.10),
    # monochrome: free-flowing cars dim, stopped cars bright white (the jam lights up)
    'graphite_mono': dict(_G, card=None, alert='#ffffff', idm='#ffffff', mpc='#a9abb0', brake='#ffffff',
                          ctl='#ffffff', round=0.04,
                          cmap=_cm(['#ffffff', '#c9cacd', '#8d9096', '#5d6066', '#45474c'])),
})
TH = THEMES['clean']


def set_theme(name):
    global TH, NORM
    TH = THEMES[name]
    NORM = PowerNorm(TH['gamma'], 0.0, 1.0)
    plt.rcParams['font.family'] = TH['font']


def car_outline(pos, u, n, rr):
    """Rectangle CAR_L x CAR_W at pos (u forward, n left), corners rounded with radius rr."""
    hl, hw = CAR_L / 2, CAR_W / 2
    if rr <= 0:
        return [pos + u * hl + n * hw, pos - u * hl + n * hw, pos - u * hl - n * hw, pos + u * hl - n * hw]
    pts = []
    for cx_, cy_, a0 in ((hl - rr, hw - rr, 0), (-hl + rr, hw - rr, 90), (-hl + rr, -hw + rr, 180), (hl - rr, -hw + rr, 270)):
        for a in np.radians(np.linspace(a0, a0 + 90, 5)):
            x, y = cx_ + rr * math.cos(a), cy_ + rr * math.sin(a)
            pts.append(pos + u * x + n * y)
    return pts


def draw_panel(fig, rect, p, v_full):
    T = TH
    ax = fig.add_axes(rect)
    ax.set_aspect('equal')
    ax.axis('off')
    pad = 1.05
    ax.set_xlim(CX - R - pad, CX + R + pad)
    ax.set_ylim(CY - R - pad, CY + R + pad)
    if T['card']:
        ax.add_patch(FancyBboxPatch((CX - R - 0.95, CY - R - 0.95), 2 * R + 1.9, 2 * R + 1.9,
                                    boxstyle='round,pad=0,rounding_size=0.5', fc=T['card'], ec='none'))
    ax.add_patch(Circle((CX, CY), R + 0.30, color=T['road'], lw=0))
    ax.add_patch(Circle((CX, CY), R - 0.30, color=T['inner'] if not T['card'] else T['card'], lw=0))
    if T['lane']:
        ax.add_patch(Circle((CX, CY), R, fill=False, ec=T['lane'], lw=1.2, ls=(0, (6, 6))))
    ax.set_title(p.title, fontsize=12, fontweight='bold', color=T['ink'], loc='center', pad=2,
                 fontfamily=T['title_font'])
    h = {}
    if p.light:
        u = np.array([math.cos(LIGHT_ANGLE), math.sin(LIGHT_ANGLE)])
        c = np.array([CX, CY])
        h['stop'], = ax.plot(*zip(c + u * (R - 0.32), c + u * (R + 0.32)), lw=4, solid_capstyle='butt')
        if T['glow']:
            h['halo'] = ax.add_patch(Circle(c + u * (R + 0.62), 0.36, lw=0, alpha=0.3))
        h['lamp'] = ax.add_patch(Circle(c + u * (R + 0.62), 0.22, lw=1.2, ec=T['ink2']))
    n = len(p.run.names)
    if T['glow']:
        h['glow'] = [ax.add_patch(Polygon(np.zeros((4, 2)), closed=True, lw=6, alpha=0.28, fill=False))
                     for _ in range(n)]
    CTL_HI = T.get('ctl_hi', '#7c3aed')
    h['ctl_halo'] = [ax.add_patch(Polygon(np.zeros((4, 2)), closed=True, lw=9, alpha=0.35, fill=False,
                                          ec=CTL_HI, joinstyle='round', visible=False))
                     for _ in range(n)]
    h['cars'] = [ax.add_patch(Polygon(np.zeros((4, 2)), closed=True)) for _ in range(n)]
    h['lab'] = [ax.text(0, 0, '', ha='center', va='center', fontsize=8, color=T['ink2'],
                        fontweight='bold') for _ in range(n)]
    h['mode'] = ax.text(CX, CY + 0.75, '', ha='center', va='center', fontsize=13, fontweight='bold',
                        fontfamily=T['title_font'])
    h['phase'] = ax.text(CX, CY + 0.05, '', ha='center', va='center', fontsize=10.5, color=T['ink'],
                         linespacing=1.3)
    h['stopped'] = ax.text(CX, CY - 0.85, '', ha='center', va='center', fontsize=10)

    def update(clock):
        run, t = p.run, p.t_ref + clock
        th, v = run.at(t)
        stopped = 0
        for i, c in enumerate(run.names):
            a = th[i]
            pos = np.array([CX + R * math.cos(a), CY + R * math.sin(a)])
            hd = a + math.pi / 2
            u = np.array([math.cos(hd), math.sin(hd)])
            nn = np.array([-u[1], u[0]])
            box = car_outline(pos, u, nn, T['round'])
            col = T['cmap'](NORM(np.clip(v[i] / v_full, 0, 1)))
            car = h['cars'][i]
            car.set_xy(box)
            car.set_facecolor(col)
            if T['glow']:
                h['glow'][i].set_xy(box)
                h['glow'][i].set_edgecolor(col)
            brk = p.braking and c == p.braking[0] and p.braking[1] <= clock <= p.braking[2]
            if brk:
                car.set_edgecolor(T['brake']); car.set_linewidth(3.0)
            elif c in p.ctl:
                car.set_edgecolor(CTL_HI); car.set_linewidth(2.6)
            else:
                car.set_edgecolor(T['car_edge']); car.set_linewidth(1.0)
            halo = h['ctl_halo'][i]
            halo.set_visible(c in p.ctl and not brk)
            halo.set_xy(box)
            lab = h['lab'][i]
            txt = ''
            if c in p.real:
                txt = c
            elif p.labels:
                txt = c.split('_')[-1]
            if c in p.ctl and txt:
                txt += ' · MPC'
            lab.set_text(txt)
            lab.set_color(T['brake'] if brk else CTL_HI if c in p.ctl
                          else (T['ink'] if c in p.real else T['ink2']))
            lab.set_fontsize(9.5 if c in p.ctl else 8)
            lab.set_position(pos + (pos - [CX, CY]) / R * (0.62 if c in p.real else 0.85 if c in p.ctl else 0.5))
            stopped += v[i] < 0.05
        md = pick(p.mode, clock)
        h['mode'].set_text(md)
        h['mode'].set_color(T['mpc'] if md.startswith('MPC') else T['idm'])
        ph = pick(p.phases, clock)
        if p.done_at is not None and clock >= p.done_at:
            ph = p.done_text or f'uniform flow again\nafter {p.done_at:.0f} s'
        h['phase'].set_text(ph)
        h['stopped'].set_text(f'cars stopped: {stopped} / {len(run.names)}')
        h['stopped'].set_color(T['alert'] if stopped else T['muted'])
        h['stopped'].set_fontweight('bold' if stopped else 'normal')
        if p.light:
            s = run.light_at(t) or ''
            col = RED if s.startswith('R') else (GREEN if s.startswith('G') else '#e8a317')
            h['stop'].set_color(col)
            h['lamp'].set_facecolor(col)
            if 'halo' in h:
                h['halo'].set_facecolor(col)
        return []

    return update


def render(out, panels, t1, t2, speedup, title, subtitle, grid=(1, 2), size=(8.0, 4.6),
           legend_ctl=False, legend_real=False, v_full=None, legend_brake=True,
           width=GIF_WIDTH, title_size=14):
    T = TH
    rows, cols = grid
    fig = plt.figure(figsize=size, dpi=100, facecolor=T['bg'])
    head = 1.05 / size[1]                        # inches at the top for the titles
    foot = 0.42 / size[1]
    fig.text(0.02, 1 - 0.30 / size[1], title, fontsize=title_size, fontweight='bold', color=T['ink'], va='center',
             fontfamily=T['title_font'])
    fig.text(0.02, 1 - 0.60 / size[1], subtitle, fontsize=10, color=T['ink2'], va='center')
    clock = fig.text(0.98, 1 - 0.30 / size[1], '', fontsize=11, color=T['ink'], ha='right',
                     va='center', family='monospace')
    fig.text(0.98, 1 - 0.60 / size[1], f'{speedup:g}× speed', fontsize=9.5, color=T['muted'],
             ha='right', va='center')
    if v_full is None:
        v_full = max(pp.run.mean_v(pp.t_ref + t1 - 10, pp.t_ref + min(0.0, t1 + 3)) for pp in panels)
    ups = []
    pw, ph = 1.0 / cols, (1 - head - foot) / rows
    for k, p in enumerate(panels):
        r_, c_ = divmod(k, cols)
        ups.append(draw_panel(fig, [c_ * pw, 1 - head - (r_ + 1) * ph, pw, ph], p, v_full))
    # legend: speed colours (+ outlines)
    cl = fig.add_axes([0.10, 0.30 * foot, 0.14, 0.32 * foot])
    cl.imshow(np.linspace(0, 1, 256)[None, :], aspect='auto', cmap=T['cmap'], norm=NORM)
    cl.set_xticks([]); cl.set_yticks([])
    for s in cl.spines.values():
        s.set_visible(False)
    fig.text(0.095, 0.47 * foot, 'stopped', ha='right', va='center', fontsize=9, color=T['ink2'])
    fig.text(0.245, 0.47 * foot, f'{v_full:.1f} m/s', ha='left', va='center', fontsize=9, color=T['ink2'])
    items = [(T['brake'], 'braking car')] if legend_brake else []
    if legend_ctl:
        items.append((T.get('ctl_hi', '#7c3aed'), 'MPC car (others: IDM)'))
    x = 0.40
    for col, txt in items:
        fig.patches.append(matplotlib.patches.Rectangle((x, 0.30 * foot), 0.022, 0.34 * foot,
                           transform=fig.transFigure, fc=T['cmap'](0.8), ec=col, lw=2.2))
        fig.text(x + 0.03, 0.47 * foot, txt, va='center', fontsize=9, color=T['ink2'])
        x += 0.07 + 0.0105 * len(txt)
    if legend_real:
        fig.text(x, 0.47 * foot, 'named cars are real, the others simulated',
                 va='center', fontsize=9, color=T['ink2'])

    times = np.arange(t1, t2, speedup / FPS)

    def update(k):
        for u in ups:
            u(times[k])
        clock.set_text(f't = {times[k]:+5.1f} s')
        return []

    with tempfile.TemporaryDirectory() as tmp:
        for k in range(len(times)):                 # lossless frames, no lossy video in between
            update(k)
            fig.savefig(os.path.join(tmp, f'f{k:04d}.png'), dpi=RENDER_DPI, facecolor=T['bg'])
        plt.close(fig)
        frames = os.path.join(tmp, 'f%04d.png')
        scale = f'scale={width}:-1:flags=lanczos'
        pal = os.path.join(tmp, 'pal.png')
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-framerate', str(FPS), '-i', frames, '-vf',
                        f'{scale},palettegen=max_colors=256:stats_mode=full', pal], check=True)
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-framerate', str(FPS), '-i', frames, '-i', pal,
                        '-lavfi', f'[0:v]{scale}[x];[x][1:v]paletteuse=dither=none:diff_mode=rectangle',
                        '-loop', '0', out], check=True)
    print(f'written {out}: {len(times) / FPS:.0f} s, {os.path.getsize(out) / 1e6:.1f} MB')


# ----------------------------------------------------------------------------- the GIFs
def brake_phases(run, after):
    dur = run.te - run.td
    c = run.car_d.split('_')[-1]
    return [(-99, 'uniform flow'), (0, f'car {c} brakes\nfor {dur:.0f} s')] + after


def gif_hero(out):
    idm, mpc = load_batch('vs_idm_a0.5_T1.0'), load_batch('vs_mpc_a0.5_T1.0')
    d = lambda r: (r.car_d, 0, r.te - r.td)
    pan = [Panel(idm, idm.td, 'IDM (human-like car following)', braking=d(idm), mode=[(-99, 'IDM')],
                 phases=brake_phases(idm, [(4, 'the slowdown travels\nbackwards'),
                                          (14, 'ghost jam:\nstop-and-go')])),
           Panel(mpc, mpc.td, 'Centralized MPC (all 7 cars)', braking=d(mpc), mode=[(-99, 'MPC')],
                 phases=brake_phases(mpc, [(4, 'the others slow down\nsmoothly')]),
                 done_at=mpc.recovery)]
    render(out, pan, -3, 42, 3, 'Ghost jam on a ring road: IDM vs MPC',
           '7 simulated SVEAs, one car brakes to 0.2 m/s for 3 s (IDM a = 0.5, T = 1.0 s)')


def gif_share(out):
    runs = [('IDM only (0 of 7)', 'vs_idm_a0.5_T1.0', ()),
            ('MPC on all 7 cars', 'vs_mpc_a0.5_T1.0', ()),
            ('MPC on 3 of 7 (a, d, f)', 'vs_mpc_3of7_a0.5_T1.0', ('svea_a', 'svea_d', 'svea_f')),
            ('MPC on 1 of 7 (d)', 'vs_mpc_1of7_a0.5_T1.0', ('svea_d',))]
    pan = []
    for title, b, ctl in runs:
        r = load_batch(b)
        pan.append(Panel(r, r.td, title, braking=(r.car_d, 0, r.te - r.td), ctl=ctl,
                         phases=brake_phases(r, [(4, 'after the slowdown')]),
                         done_at=r.recovery))
    render(out, pan, -3, 70, 5, 'How many cars need the MPC?',
           'Same 3 s slowdown of car c; the other cars run the IDM (a = 0.5, T = 1.0 s)',
           grid=(2, 2), size=(8.0, 8.4), legend_ctl=True, width=1000)


def gif_late(out):
    r = load_batch('vs_mpc_late_a0.5_T1.0')
    on = r.t_mpc - r.td
    p = Panel(r, r.td, '', braking=(r.car_d, 0, r.te - r.td), mode=[(-99, 'IDM'), (on, 'MPC ON')],
              phases=brake_phases(r, [(4, 'the slowdown travels\nbackwards'), (14, 'ghost jam:\nstop-and-go'),
                                      (on, 'the MPC takes over\nall 7 cars')]),
              done_at=r.recovery,
              done_text=f'uniform flow again\n{r.recovery - on:.0f} s after\nthe MPC switched on')
    render(out, [p], -3, on + 30, 5, 'Switching the MPC on inside a ghost jam',
           f'7 simulated SVEAs on the IDM; {on:.0f} s after the slowdown the MPC takes over',
           grid=(1, 1), size=(6.4, 6.8))


def gif_lights(out):
    names = [f'svea_{c}' for c in 'abcdefgh']
    r = load_exp(os.path.join(BAGS, 'full_sim_8'), names)
    pan = []
    for ctrl, label in (('idm', 'IDM'), ('mpc', 'MPC')):
        t_red, t_green = r.ev[f'{ctrl}_red_1'], r.ev[f'{ctrl}_green_1']
        g = t_green - t_red
        pan.append(Panel(r, t_red, 'IDM (human-like car following)' if ctrl == 'idm'
                         else 'Centralized MPC (all 8 cars)', light=True, mode=[(-99, label)],
                         phases=[(-99, 'green'), (0, 'red: the queue\nforms'),
                                 (g, 'green: the queue\nstarts')]))
    render(out, pan, -3, t_green - t_red + 9.5, 2.5, 'Red → green at a traffic light on the ring',
           '8 simulated SVEAs, 25 s red then 10 s green', legend_brake=False)


def gif_lab(out, bag):
    names = 'yuhao_a,yuhao_b,yuhao_c,yuhao_d,svea7,svea1,svea2,svea4'.split(',')
    real = names[4:]
    r = load_exp(bag, names)
    pan = []
    for ev, title, md in (('idm_brake', 'IDM', 'IDM'), ('mpc_brake', 'Centralized MPC', 'MPC')):
        t0 = r.ev[ev]
        dur = r.ev[ev + '_release'] - t0
        pan.append(Panel(r, t0, title, braking=(names[1], 0, dur), real=real, mode=[(-99, md)],
                         labels=False,
                         phases=[(-99, 'cruising'), (0, f'one car brakes\nfor {dur:.0f} s'),
                                 (dur + 1, 'after the brake')]))
    render(out, pan, -3, 40, 3, 'In the lab: 4 real SVEAs + 4 simulated cars',
           'KTH lab, 2026-12-09: the same brake of a simulated car, IDM vs MPC',
           legend_real=True, title_size=11.5)


SPLIT_SIZE = (6.4, 6.8)      # one ring per GIF, same frame as late.gif
SPLIT_WIDTH = 800


def gif_share_split(out):
    """share.gif as four single-ring GIFs, share_<key>.gif, same time window (they play in sync)."""
    d = os.path.dirname(out)
    runs = [('idm', 'IDM only (0 of 7)', 'vs_idm_a0.5_T1.0', ()),
            ('all', 'MPC on all 7 cars', 'vs_mpc_a0.5_T1.0', ()),
            ('3of7', 'MPC on 3 of 7 (a, d, f)', 'vs_mpc_3of7_a0.5_T1.0', ('svea_a', 'svea_d', 'svea_f')),
            ('1of7', 'MPC on 1 of 7 (d)', 'vs_mpc_1of7_a0.5_T1.0', ('svea_d',))]
    pans = []
    for key, title, b, ctl in runs:
        r = load_batch(b)
        pans.append((key, title, ctl, Panel(r, r.td, '', braking=(r.car_d, 0, r.te - r.td), ctl=ctl,
                     phases=brake_phases(r, [(4, 'after the slowdown')]), done_at=r.recovery)))
    # one colour scale for the four GIFs, as in share.gif
    v_full = max(p.run.mean_v(p.t_ref - 13, p.t_ref) for *_, p in pans)
    for key, title, ctl, p in pans:
        render(os.path.join(d, f'share_{key}.gif'), [p], -3, 70, 5, title,
               '3 s slowdown of car c, IDM a = 0.5, T = 1.0 s', grid=(1, 1), size=SPLIT_SIZE,
               legend_ctl=bool(ctl), width=SPLIT_WIDTH, v_full=v_full)


def gif_lights_split(out):
    """lights.gif as two single-ring GIFs, lights_idm.gif and lights_mpc.gif."""
    d = os.path.dirname(out)
    names = [f'svea_{c}' for c in 'abcdefgh']
    r = load_exp(os.path.join(BAGS, 'full_sim_8'), names)
    for ctrl, label, title in (('idm', 'IDM', 'IDM (human-like car following)'),
                               ('mpc', 'MPC', 'Centralized MPC (all 8 cars)')):
        t_red, t_green = r.ev[f'{ctrl}_red_1'], r.ev[f'{ctrl}_green_1']
        g = t_green - t_red
        p = Panel(r, t_red, '', light=True, mode=[(-99, label)],
                  phases=[(-99, 'green'), (0, 'red: the queue\nforms'), (g, 'green: the queue\nstarts')])
        render(os.path.join(d, f'lights_{ctrl}.gif'), [p], -3, g + 9.5, 2.5, title,
               '8 simulated SVEAs, 25 s red then 10 s green', grid=(1, 1), size=SPLIT_SIZE,
               legend_brake=False, width=SPLIT_WIDTH)


def plot_late(out):
    """Speeds next to late.gif: IDM jam, then the MPC switched on (late_speeds.png)."""
    r = load_batch('vs_mpc_late_a0.5_T1.0')
    on = r.t_mpc - r.td
    t = r.g - r.td
    k = r.names.index(r.car_d)
    win = (t >= -5) & (t <= on + 35)
    fig, a1 = plt.subplots(figsize=(12.0, SPLIT_SIZE[1]))   # wider than the GIF, same height
    a1.axvspan(0, r.te - r.td, color=rm.ORANGE, alpha=0.15, lw=0)
    a1.axvspan(on, t[win][-1], color=GREEN_BG, lw=0, zorder=0)
    a1.axvline(on, color=GREEN, ls='--', lw=1.2)
    for i in range(len(r.names)):
        if i != k:
            a1.plot(t[win], r.v[i, win], color=rm.BLUE, lw=0.8, alpha=0.75)
    a1.plot(t[win], r.v[k, win], color=rm.ORANGE, lw=1.8)
    a1.text(on + 1.0, 1.36, 'MPC on', color=GREEN, fontsize=10, fontweight='bold')
    a1.text(on - 1.0, 1.36, 'IDM', color=rm.INK2, fontsize=10, fontweight='bold', ha='right')
    if r.recovery is not None:
        a1.axvline(r.recovery, color=rm.MUTED, ls=':', lw=1.2)
        a1.text(r.recovery + 1.0, 0.55, f'uniform\n{r.recovery - on:.0f} s after\nswitch-on',
                fontsize=9, color=rm.INK2, va='top')
    a1.set_ylim(-0.03, 1.45)
    a1.set_xlim(-5, on + 35)
    a1.xaxis.set_major_locator(matplotlib.ticker.MultipleLocator(5))
    a1.xaxis.set_minor_locator(matplotlib.ticker.MultipleLocator(1))
    a1.grid(axis='x', which='major', color=rm.GRID, lw=0.8)
    a1.set_ylabel('speed [m/s]')
    a1.set_xlabel('time from the slowdown [s]')
    a1.set_title('Speed of every car', loc='left')
    from matplotlib.lines import Line2D
    a1.legend([Line2D([], [], color=rm.BLUE, lw=1), Line2D([], [], color=rm.ORANGE, lw=1.8)],
              ['the other 6 cars', f'{r.car_d} (slowed down)'], loc='lower right', fontsize=9,
              frameon=True, framealpha=0.95, facecolor=rm.SURF, edgecolor='none')
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    print('written', out)


GREEN, GREEN_BG = '#2f9e5b', '#e3f3e6'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--only', default='hero,lights,late,share,lab')
    ap.add_argument('--lab-bag', default='')
    ap.add_argument('--theme', default='clean', choices=sorted(THEMES))
    ap.add_argument('--themes', default='', help='with --variants: only these themes, comma separated')
    ap.add_argument('--variants', action='store_true',
                    help='the GIFs of --only once per theme, as <name>_<theme>.gif in <out>/variants')
    ap.add_argument('--out', default=os.path.join(HERE, '..', '..', '..', 'team3_docs', 'media', 'gifs'))
    a = ap.parse_args()
    todo = a.only.split(',')
    jobs = dict(hero=gif_hero, lights=gif_lights, late=gif_late, share=gif_share,
                share_split=gif_share_split, lights_split=gif_lights_split)
    if a.lab_bag:
        jobs['lab'] = lambda out: gif_lab(out, a.lab_bag)
    elif 'lab' in todo:
        print('lab: no --lab-bag (full06_host from yuhao_bags.tgz, branch nikita_lab_bags)')
    themes = ([t for t in a.themes.split(',') if t] or sorted(THEMES)) if a.variants else [a.theme]
    out_dir = os.path.join(a.out, 'variants') if a.variants else a.out
    os.makedirs(out_dir, exist_ok=True)
    for th in themes:
        set_theme(th)
        for k in todo:
            if k == 'late_plot':
                plot_late(os.path.join(out_dir, 'late_speeds.png'))
            elif k in jobs:
                jobs[k](os.path.join(out_dir, f'{k}_{th}.gif' if a.variants else f'{k}.gif'))


if __name__ == '__main__':
    main()

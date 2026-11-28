#!/usr/bin/env python3
"""Top-view video of the ring road from a ring_test.sh bag (for slides).

    python3 ring_animation.py bags/ring_jam_r1 --out ring_jam.mp4 [--before 5 --after 55 --speedup 2]

Each car is a box coloured by its speed relative to the uniform flow before the
slowdown (same colours as the space-time diagram of ring_metrics.py: dark = stopped).
Shows the clock, the slowdown of the disturbed car and how many cars are standing still.
Needs ffmpeg (system, or `pip install imageio-ffmpeg`).
"""
import argparse

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
from matplotlib.patches import Polygon, Circle

import ring_metrics as rm

CAR_L, CAR_W = 0.586, 0.30


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out', default='ring.mp4')
    ap.add_argument('--before', type=float, default=5.0, help='[s] shown before the slowdown')
    ap.add_argument('--after', type=float, default=55.0, help='[s] shown after the slowdown')
    ap.add_argument('--speedup', type=float, default=2.0)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--title', default='7 simulated SVEAs, IDM car following (a = 0.5, T = 1.0 s)')
    a = ap.parse_args()
    try:
        import imageio_ffmpeg
        plt.rcParams['animation.ffmpeg_path'] = imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        pass

    cars, _, caps = rm.read_bag(a.bag)
    car_d, td, te, cap = rm.disturbance(caps)
    v_ref = np.mean([d['v'][(d['t'] > td - 15) & (d['t'] < td)].mean() for d in cars.values()])
    names = sorted(cars)
    dt_frame = a.speedup / a.fps
    times = np.arange(td - a.before, td + a.after, dt_frame)

    fig = plt.figure(figsize=(12.8, 7.2))                       # 16:9
    ax = fig.add_axes([0.01, 0.09, 0.47, 0.72])
    ax.set_aspect('equal')
    ax.axis('off')
    pad = 0.9
    ax.set_xlim(rm.CX - rm.R - pad, rm.CX + rm.R + pad)
    ax.set_ylim(rm.CY - rm.R - pad, rm.CY + rm.R + pad)
    ax.add_patch(Circle((rm.CX, rm.CY), rm.R + 0.32, color=rm.GRID, lw=0))
    ax.add_patch(Circle((rm.CX, rm.CY), rm.R - 0.32, color=rm.SURF, lw=0))
    ax.annotate('', xy=(rm.CX - 0.6, rm.CY + rm.R - 0.75), xytext=(rm.CX + 0.6, rm.CY + rm.R - 0.75),
                arrowprops=dict(arrowstyle='->', color=rm.MUTED, lw=1.5))
    ax.text(rm.CX, rm.CY + rm.R - 1.0, 'driving direction', ha='center', va='top', color=rm.MUTED, fontsize=10)

    fig.text(0.03, 0.935, 'Ghost jam on a ring road (simulation)', fontsize=20, fontweight='bold', color=rm.INK)
    fig.text(0.03, 0.89, a.title, fontsize=12, color=rm.INK2)
    clock = fig.text(0.03, 0.83, '', fontsize=14, color=rm.INK, family='monospace')
    status = fig.text(0.47, 0.83, '', fontsize=14, color=rm.INK, ha='right', fontweight='bold')

    # right: speed of every car, drawn while the video runs
    sp = fig.add_axes([0.56, 0.17, 0.41, 0.62])
    sp.set_xlim(-a.before, a.after)
    sp.set_ylim(-0.05, 1.55 * v_ref)
    sp.set_xlabel('time from the slowdown [s]')
    sp.set_ylabel('speed [m/s]')
    sp.set_title('speed of each car', loc='left')
    sp.grid(axis='y', color=rm.GRID, lw=0.8)
    sp.axvspan(0, te - td, color=rm.ORANGE, alpha=0.15, lw=0)
    lines = {c: sp.plot([], [], color=(rm.ORANGE if c == car_d else rm.BLUE),
                        lw=(2.4 if c == car_d else 1.3), alpha=(1 if c == car_d else 0.75))[0] for c in names}
    sp.plot([], [], color=rm.ORANGE, lw=2.4, label=f'{car_d} (slowed down)')
    sp.plot([], [], color=rm.BLUE, lw=1.3, label='the other 6 cars')
    sp.legend(loc='upper right', ncol=2, fontsize=10)

    # colour legend of the cars
    cl = fig.add_axes([0.06, 0.045, 0.18, 0.022])
    cl.imshow(np.linspace(0, 1, 256)[None, :], aspect='auto', cmap=rm.SPEED_CMAP,
              norm=plt.matplotlib.colors.PowerNorm(2.0, 0.0, 1.0))
    cl.set_xticks([0, 255], ['stopped', 'normal speed'])
    cl.set_yticks([])
    for sp_ in cl.spines.values():
        sp_.set_visible(False)
    cl.tick_params(length=0, labelsize=10, labelcolor=rm.INK2)
    center = ax.text(rm.CX, rm.CY + 0.2, '', ha='center', va='center', fontsize=15, color=rm.INK, fontweight='bold')
    center2 = ax.text(rm.CX, rm.CY - 0.35, '', ha='center', va='center', fontsize=12, color=rm.INK2)
    fig.text(0.97, 0.03, f'{a.speedup:g}× speed', ha='right', color=rm.MUTED, fontsize=11)

    norm = plt.matplotlib.colors.PowerNorm(2.0, 0.0, 1.0)
    patches, labels = {}, {}
    for c in names:
        patches[c] = ax.add_patch(Polygon(np.zeros((4, 2)), closed=True, lw=1.5))
        labels[c] = ax.text(0, 0, c.replace('svea_', ''), ha='center', va='center', fontsize=10,
                            color=rm.INK2, fontweight='bold')

    def state(c, t):
        d = cars[c]
        x, y, v = (np.interp(t, d['t'], d[k]) for k in ('x', 'y', 'v'))
        return x, y, v

    def update(k):
        t = times[k]
        stopped = 0
        for c in names:
            x, y, v = state(c, t)
            ang = np.arctan2(y - rm.CY, x - rm.CX)
            h = ang + np.pi / 2                                  # ccw tangent
            u, n = np.array([np.cos(h), np.sin(h)]), np.array([-np.sin(h), np.cos(h)])
            p = np.array([x, y])
            box = [p + u * CAR_L / 2 + n * CAR_W / 2, p - u * CAR_L / 2 + n * CAR_W / 2,
                   p - u * CAR_L / 2 - n * CAR_W / 2, p + u * CAR_L / 2 - n * CAR_W / 2]
            col = rm.SPEED_CMAP(norm(np.clip(v / v_ref, 0, 1)))
            patches[c].set_xy(box)
            patches[c].set_facecolor(col)
            patches[c].set_edgecolor(rm.ORANGE if (c == car_d and td <= t <= te) else rm.SURF)
            labels[c].set_position(p + (p - [rm.CX, rm.CY]) / rm.R * 0.55)
            stopped += v < 0.08
            d = cars[c]; m = (d['t'] >= td - a.before) & (d['t'] <= t)
            lines[c].set_data(d['t'][m] - td, d['v'][m])
        clock.set_text(f't = {t - td:+5.1f} s from the slowdown')
        status.set_text(f'cars stopped: {stopped} / {len(names)}')
        status.set_color(rm.ORANGE if stopped else rm.INK2)
        if t < td:
            center.set_text('uniform flow'); center2.set_text(f'all cars at {v_ref:.2f} m/s')
        elif t <= te:
            center.set_text(f'{car_d} slows down'); center2.set_text(f'to {cap:.1f} m/s for {te - td:.0f} s')
        elif t <= te + 12:
            center.set_text('the slowdown'); center2.set_text('travels backwards,\neach car brakes harder')
        else:
            center.set_text('ghost jam'); center2.set_text(f'{car_d} is back to normal,\nbut the stop-and-go wave stays')
        return list(patches.values()) + list(labels.values()) + list(lines.values()) + [clock, status, center, center2]

    anim = FuncAnimation(fig, update, frames=len(times), blit=False)
    anim.save(a.out, writer=FFMpegWriter(fps=a.fps, bitrate=3000), dpi=120)
    print('written', a.out, f'({len(times) / a.fps:.0f} s)')


if __name__ == '__main__':
    main()

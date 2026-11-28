#!/usr/bin/env python3
"""When does the ghost jam last? Offline scan of the ring (ring_scan.py model, no ROS).

    python3 ring_regimes.py [--out DIR]

For every IDM (a, T) on a grid, 7 cars, v0 = 1.2 m/s, two disturbances of svea_c for 3 s:
  strong   capped at 0.2 m/s (the ROS test)  -> recovery time, or 'never' (jam still there 200 s later)
  small    capped at v_eq - 0.1 m/s           -> string stability: how the speed dip changes
                                                 from car to car (growth factor per car g;
                                                 g < 1: the wave shrinks, string stable)
Figures:
  ring_map.png        recovery time after the strong slowdown over (T, a); 'jam' = never
  ring_string.png     lowest speed of each car behind svea_c: small vs strong slowdown
Data: ring_regimes.json
"""
import argparse
import json
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

import ring_scan as rs

DT, TD, N, V0 = rs.DT, 20.0, 7, 1.2
A_GRID = [1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3]
T_GRID = [0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5]
ROS_RUNS = {(1.0, 1.5): 'fades\n41 s', (1.0, 0.8): 'fades\n49 s', (0.5, 1.0): 'never'}

BLUE, ORANGE = '#2a78d6', '#eb6834'
INK, INK2, MUTED, AXIS, SURF = '#0b0b0b', '#52514e', '#898781', '#c3c2b7', '#fcfcfb'
RAMP = LinearSegmentedColormap.from_list('t', ['#cde2fb', '#86b6ef', '#3987e5', '#256abf', '#184f95'])
plt.rcParams.update({
    'figure.facecolor': SURF, 'axes.facecolor': SURF, 'savefig.facecolor': SURF,
    'axes.edgecolor': AXIS, 'axes.labelcolor': INK2, 'xtick.color': MUTED, 'ytick.color': MUTED,
    'axes.spines.top': False, 'axes.spines.right': False, 'font.size': 13,
    'axes.titlesize': 14, 'axes.titleweight': 'bold', 'axes.titlecolor': INK, 'legend.frameon': False,
})


def lowest(x, veq):
    """Lowest speed of each car behind svea_c (1..6) during the first pass of the wave."""
    w = x[int(TD / DT):int((TD + 25) / DT)]
    return [float(w[:, (2 + k) % N].min()) for k in range(1, N)]


def recovery(x, hold=10.0, tol=0.05):
    """Seconds from the slowdown until all cars are within tol m/s of each other for hold s."""
    spread = x.max(axis=1) - x.min(axis=1)
    ok = spread < tol
    k_hold, start = int(hold / DT), int(TD / DT)
    run = 0
    for k in range(start, len(ok)):
        run = run + 1 if ok[k] else 0
        if run >= k_hold:
            return (k - k_hold + 1) * DT - TD
    return None


def scan():
    res = []
    for a in A_GRID:
        for T in T_GRID:
            x = rs.run(n=N, v0=V0, T=T, a=a, cap=(0.2, 3.0), t_dist=TD, t_end=TD + 200)
            veq = float(x[int((TD - 3) / DT)].mean())
            y = rs.run(n=N, v0=V0, T=T, a=a, cap=(veq - 0.1, 3.0), t_dist=TD, t_end=TD + 60)
            small = lowest(y, veq)
            dips = [veq - m for m in small]
            res.append(dict(a=a, T=T, v_eq=veq, recovery=recovery(x),
                            jam_std=float(x[-int(30 / DT):].std()),
                            low_strong=lowest(x, veq), low_small=small,
                            g=float((dips[-1] / dips[0]) ** (1 / (len(dips) - 1)))))
            rec = res[-1]['recovery']
            print(f"a={a:.1f} T={T:.1f}  v_eq {veq:.2f}  recovery {'never' if rec is None else f'{rec:.0f} s'}"
                  f"  g {res[-1]['g']:.2f}")
    return res


def fig_map(res, out):
    """Two regimes over (T, a): the jam fades (blue) or lasts (orange). The ROS runs are framed."""
    fig, ax = plt.subplots(figsize=(11, 6.0))
    jam = np.zeros((len(A_GRID), len(T_GRID)))
    for r in res:
        jam[A_GRID.index(r['a']), T_GRID.index(r['T'])] = r['recovery'] is None
    ax.imshow(jam, cmap=LinearSegmentedColormap.from_list('j', ['#86b6ef', ORANGE]), vmin=0, vmax=1,
              aspect='auto')
    for x in np.arange(-0.5, len(T_GRID)):
        ax.axvline(x, color=SURF, lw=2)
    for y in np.arange(-0.5, len(A_GRID)):
        ax.axhline(y, color=SURF, lw=2)
    for (a, T), lab in ROS_RUNS.items():
        i, j = A_GRID.index(a), T_GRID.index(T)
        ax.add_patch(plt.Rectangle((j - 0.47, i - 0.47), 0.94, 0.94, fill=False, ec=INK, lw=3))
        ax.text(j, i, lab, ha='center', va='center', fontsize=11, linespacing=1.1, fontweight='bold',
                color='white' if lab == 'never' else INK)
    ax.text(6.0, 1.5, 'the wave fades', ha='center', va='center', fontsize=17,
            fontweight='bold', color='#0d366b')
    ax.text(2.0, len(A_GRID) - 2.0, 'the jam lasts', ha='center', va='center', fontsize=17,
            fontweight='bold', color='white')
    ax.set_xticks(range(len(T_GRID)), [f'{t:.1f}' for t in T_GRID])
    ax.set_yticks(range(len(A_GRID)), [f'{a:.1f}' for a in A_GRID])
    ax.set_xlabel('T, desired time gap [s]   (short = aggressive)')
    ax.set_ylabel('a, max acceleration [m/s²]\n(low = slow to restart)')
    for s in ax.spines.values():
        s.set_visible(False)
    ax.tick_params(length=0)
    fig.tight_layout()
    fig.savefig(out, dpi=160, bbox_inches='tight')
    plt.close(fig)
    print('written', out)


def fig_string(res, out):
    """String stability: lowest speed of each car behind svea_c, relative to its speed before."""
    pick = {(r['a'], r['T']): r for r in res}
    jam, ok = pick[(0.5, 1.0)], pick[(1.0, 1.5)]
    rel = lambda r, key: 100 * np.array(r[key]) / r['v_eq']
    k = np.arange(1, N)
    fig, ax = plt.subplots(figsize=(10, 5.6))
    ax.axhline(100, color=AXIS, lw=1.2, ls='--', zorder=0)
    ax.plot(k, rel(jam, 'low_small'), 'o-', color=BLUE, lw=2.4, ms=9,
            label='a = 0.5, T = 1.0 s, small slowdown (−0.1 m/s): the dip shrinks')
    ax.plot(k, rel(ok, 'low_strong'), 'o--', color='#86b6ef', lw=2.2, ms=8,
            label='a = 1.0, T = 1.5 s, strong slowdown: the dip shrinks')
    ax.plot(k, rel(jam, 'low_strong'), 'o-', color=ORANGE, lw=2.4, ms=9,
            label='a = 0.5, T = 1.0 s, strong slowdown (to 0.2 m/s): every car stops')
    ax.set_xticks(k, [f'{i}' for i in k])
    ax.set_xlabel('car behind svea_c (1 = the next one)')
    ax.set_ylabel('lowest speed during the wave\n[% of the speed before]')
    ax.set_ylim(-5, 108)
    ax.set_xlim(0.7, 6.3)
    ax.legend(loc='lower right', bbox_to_anchor=(1.0, 0.05), fontsize=12)
    fig.tight_layout()
    fig.savefig(out, dpi=160, bbox_inches='tight')
    plt.close(fig)
    print('written', out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='.')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    res = scan()
    with open(os.path.join(a.out, 'ring_regimes.json'), 'w') as f:
        json.dump(res, f, indent=1)
    fig_map(res, os.path.join(a.out, 'ring_map.png'))
    fig_string(res, os.path.join(a.out, 'ring_string.png'))
    gs = [r['g'] for r in res]
    print(f"growth factor per car, small slowdown: {min(gs):.2f} .. {max(gs):.2f} (all < 1 = string stable)"
          if max(gs) < 1 else f"growth factor per car: {min(gs):.2f} .. {max(gs):.2f}")


if __name__ == '__main__':
    main()

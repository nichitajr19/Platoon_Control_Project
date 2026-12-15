"""Render the two lab metric tables as images so they can sit side by side in the README."""
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
INK, LINE, STRIPE, HEAD = '#1f2328', '#d1d9e0', '#f6f8fa', '#eaeef2'
MPC = '#1a7f37'

TABLES = {
    'metrics_jam.png': (['Ghost jam', 'IDM (jam)', 'MPC on'],
                        [['Speed spread', '0.33 m/s', '0.06 m/s'],
                         ['Time stopped', '6.5%', '0%']], [0.48, 0.26, 0.26]),
    'metrics_light.png': (['Traffic light (10 s green)', 'IDM', 'MPC'],
                          [['Last waiting car starts', '10.8 s', '1.1 s'],
                           ['Time stopped', '54%', '7%']], [0.62, 0.19, 0.19]),
}
W, ROW_H = 6.0, 0.62               # inches


def draw(name, header, rows, cols):
    n = len(rows) + 1
    fig = plt.figure(figsize=(W, ROW_H * n + 0.04), dpi=200)
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 1); ax.set_ylim(n, 0); ax.axis('off')
    xs = [0]
    for c in cols: xs.append(xs[-1] + c)
    for r in range(n):
        bg = HEAD if r == 0 else (STRIPE if r % 2 == 0 else 'white')
        ax.add_patch(plt.Rectangle((0, r), 1, 1, color=bg, lw=0))
        cells = header if r == 0 else rows[r - 1]
        for c, txt in enumerate(cells):
            if c == 0:
                x, ha = xs[c] + 0.03, 'left'
            else:
                x, ha = xs[c + 1] - 0.04, 'right'
            bold = r == 0 or c == 2
            color = MPC if (r > 0 and c == 2) else INK
            ax.text(x, r + 0.52, txt, ha=ha, va='center', fontsize=15,
                    fontweight='bold' if bold else 'normal', color=color)
    for r in range(n + 1):
        ax.plot([0, 1], [r, r], color=LINE, lw=1.2, solid_capstyle='butt')
    for x in xs:
        ax.plot([x, x], [0, n], color=LINE, lw=1.2)
    fig.savefig(os.path.join(HERE, name), dpi=200, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    for name, (h, rows, cols) in TABLES.items():
        draw(name, h, rows, cols)

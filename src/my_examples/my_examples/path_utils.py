import numpy as np


def fillet_path(waypoints, radius, step=0.1):
    """Percorso chiuso e denso (punti ogni `step` m) con angoli raccordati ad arco."""
    P = np.asarray(waypoints, dtype=float)
    n = len(P)
    corners = []
    for i in range(n):
        p0, p1, p2 = P[i - 1], P[i], P[(i + 1) % n]
        u1 = (p0 - p1) / np.linalg.norm(p0 - p1)
        u2 = (p2 - p1) / np.linalg.norm(p2 - p1)
        theta = np.arccos(np.clip(u1 @ u2, -1.0, 1.0))   # angolo interno
        d = radius / np.tan(theta / 2)                    # distanza di tangenza
        bis = (u1 + u2) / np.linalg.norm(u1 + u2)
        centre = p1 + bis * radius / np.sin(theta / 2)
        corners.append((p1 + u1 * d, p1 + u2 * d, centre, d))

    for i in range(n):  # i due archi che toccano il lato i -> i+1 devono starci
        side = np.linalg.norm(P[(i + 1) % n] - P[i])
        if corners[i][3] + corners[(i + 1) % n][3] > side:
            raise ValueError(f"raggio {radius} troppo grande per il lato {i}")

    pts = []
    for i in range(n):
        t1, t2, c, _ = corners[i]
        a1 = np.arctan2(*(t1 - c)[::-1])
        a2 = np.arctan2(*(t2 - c)[::-1])
        da = (a2 - a1 + np.pi) % (2 * np.pi) - np.pi      # arco corto
        m = max(2, int(abs(da) * radius / step))
        ang = np.linspace(a1, a1 + da, m)
        pts.extend(c + radius * np.stack([np.cos(ang), np.sin(ang)], axis=1))
        nxt = corners[(i + 1) % n][0]                     # rettilineo fino al prossimo arco
        m = max(2, int(np.linalg.norm(nxt - t2) / step))
        pts.extend(np.linspace(t2, nxt, m))
    return np.array(pts)


def circle_path(cx, cy, radius, step=0.1):
    """Closed circle (ring road), counter-clockwise, points every `step` m.

    Same format as fillet_path: the last point is not repeated.
    """
    n = max(8, int(round(2 * np.pi * radius / step)))
    ang = np.linspace(0.0, 2 * np.pi, n, endpoint=False)
    return np.stack([cx + radius * np.cos(ang), cy + radius * np.sin(ang)], axis=1)


def cross_track_error(path, x, y):
    """Distanza con segno [m] da (x, y) alla polilinea chiusa `path` (positivo = a sinistra)."""
    d = np.hypot(path[:, 0] - x, path[:, 1] - y)
    i = int(np.argmin(d))
    best = None
    for a, b in ((path[i - 1], path[i]), (path[i], path[(i + 1) % len(path)])):
        ab = b - a
        t = np.clip(((x - a[0]) * ab[0] + (y - a[1]) * ab[1]) / max(ab @ ab, 1e-12), 0.0, 1.0)
        p = a + t * ab
        dist = np.hypot(x - p[0], y - p[1])
        if best is None or dist < best[0]:
            side = ab[0] * (y - a[1]) - ab[1] * (x - a[0])
            best = (dist, 1.0 if side >= 0 else -1.0)
    return best[0] * best[1]


def distance_along_path(path, x, y, stop_x, stop_y):
    """Metri da percorrere lungo la polilinea chiusa `path`, in avanti, dalla
    posizione (x, y) al punto del percorso più vicino a (stop_x, stop_y)."""
    seg = np.hypot(*np.diff(path, axis=0, append=path[:1]).T)   # lunghezza di ogni segmento (anche quello che chiude il giro)
    s = np.concatenate(([0.0], np.cumsum(seg)))[:-1]            # metri dall'inizio del giro, per ogni punto
    total = seg.sum()                                           # lunghezza del giro
    i = int(np.argmin(np.hypot(path[:, 0] - x, path[:, 1] - y)))
    j = int(np.argmin(np.hypot(path[:, 0] - stop_x, path[:, 1] - stop_y)))
    return (s[j] - s[i]) % total


if __name__ == '__main__':
    wp = [[-2.3, -7.1], [10.5, 11.7], [5.7, 15.0], [-7.3, -4.3]]
    path = fillet_path(wp, 1.5)
    length = np.hypot(*np.diff(path, axis=0).T).sum()
    print(f"{len(path)} punti, lunghezza {length:.1f} m")
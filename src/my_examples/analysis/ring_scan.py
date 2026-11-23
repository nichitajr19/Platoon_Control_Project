#!/usr/bin/env python3
"""Offline ring road: N cars with the IDM of static_path_follower_yuhao.py and the
actuator of the simulator (svea_core/models/actuation.py). No ROS, a few seconds per run.

    python3 ring_scan.py

For each (N, v0, T) it prints the equilibrium speed and the lowest speed of each car
along the wave after svea_c (index 2) is capped at 0.2 m/s for 3 s. If the minimum keeps
dropping from car to car the platoon is string unstable (ghost jam).
Same as ROS: ring 15.7 m, car 0.586 m, IDM a = b = 1, s0 = 0.5, control 10 Hz,
V2V 10 Hz, sim step 0.025 s, IDM integrates its own desired speed.
It matched the ROS runs (e.g. 7 cars, v0 1.2, T 1.5: 0.70 vs 0.69 m/s).
"""
import importlib.util, os, numpy as np
spec = importlib.util.spec_from_file_location('act', os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '../../svea_core/svea_core/models/actuation.py'))
act = importlib.util.module_from_spec(spec); spec.loader.exec_module(act)
L_RING = 2*np.pi*2.5; CAR = 0.586; DT = 0.025; CTRL = 0.1

def run(n=7, v0=0.8, T=1.5, a=1.0, b=1.0, s0=0.5, cap=(0.2, 3.0), t_dist=20.0, t_end=90.0, model='real'):
    p = dict(act.IDENTIFIED) if model == 'real' else dict(theta=0, theta_still=0, tau=0.1)
    acts = [act.SpeedActuator(**p) for _ in range(n)]
    x = np.array([-(L_RING / n) * i for i in range(n)]) % L_RING  # car i behind i-1
    v = np.zeros(n); u = np.zeros(n); vlast = np.zeros(n)
    snap_x, snap_v = x.copy(), v.copy()
    rec = []; k_ctrl = int(round(CTRL/DT))
    for k in range(int(t_end/DT)):
        t = k*DT
        if k % 4 == 0:  # V2V 10 Hz snapshot
            snap_x, snap_v = x.copy(), v.copy()
        if k % k_ctrl == 0:
            for i in range(n):
                j = (i-1) % n
                gap = max((snap_x[j]-x[i]) % L_RING - CAR, 0)
                vl = vlast[i]
                ss = s0 + vl*T + vl*(vl-snap_v[j])/(2*np.sqrt(a*b))
                acc = a*(1-(vl/v0)**4) - (a*(ss/max(gap,1e-6))**2 if gap < 5 else 0)
                vd = max(0.0, min(vl + min(acc, a)*CTRL, v0))
                if i == 2 and t_dist <= t < t_dist+cap[1]:
                    vd = min(vd, cap[0])
                vlast[i] = vd; u[i] = vd
        for i in range(n):
            v[i] += acts[i].step(t, u[i], v[i])*DT
        x = (x + v*DT) % L_RING
        rec.append(v.copy())
    return np.array(rec)

def summary(r, n, t_dist=20.0):
    i0 = int(t_dist/DT)
    mins = [r[i0:i0+int(25/DT), (2+k) % n].min() for k in range(n)]
    tail = r[-int(20/DT):]
    return mins, tail.std(), tail.min()

if __name__ == '__main__':
  for n in [5, 7]:
    for v0 in [0.8, 1.0, 1.2]:
        for T in [1.5, 1.0, 0.9, 0.8, 0.7]:
            r = run(n=n, v0=v0, T=T)
            mins, sd, mn = summary(r, n)
            veq = r[int(15/DT)].mean()
            print(f"n={n} v0={v0} T={T}: v_eq {veq:.2f}  min speed along the wave c->...: {' '.join(f'{m:.2f}' for m in mins)} | last 20 s: std {sd:.3f} min {mn:.2f}")

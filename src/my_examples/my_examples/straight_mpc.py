"""Centralized open-lane longitudinal platooning MPC (no ROS dependencies).

The vehicle model and exact zero-order-hold discretization are shared with the
ring controller. Positions are absolute path progress: vehicle zero is the
leader and there is no wrap-around. Traffic lights are represented by linear
upper bounds on predicted progress. Gap and speed matching costs are removed
for any pair split by an active red/yellow stop line.

robust_stop (default False = the original behaviour) changes the stop lines:
  (a) the stop line is soft (heavy slack, rho_stop) and only for the steps j >= d+1:
      the first d steps are already fixed by the commands in the dead time;
  (b) dilemma zone on yellow (light going red): a car that cannot stop before the
      stop point any more, s0 + v*(theta+latency) + v^2/(2*a_dec) > bound, passes
      without the constraint, and keeps passing if the light turns red;
  (c) a car is held by a line while its front bumper is not past it
      (s0 + car_len/2 <= line); the bound is the stop point line - car_len/2 - stop_buffer;
  (d) if the solver fails with no previous plan, or more than max_fail times in a row,
      the result is not valid (valid=False): the node does not publish and the
      followers go back to their IDM after mpc_timeout.

ss_mode (default 'off'): string stability as in RingMPC (my_examples/ring_mpc.py), with
car 0 as the reference: e_i[j] = s_i[j] - s_0[j] + i (gap_ref + car_len), chain = cars 1..n-1.
Cars separated from car 0 by a stop line, and cars not controlled, have no bound.
"""
import time
from dataclasses import dataclass

import numpy as np
import osqp
import scipy.sparse as sp

from typing import Optional

from my_examples.ring_mpc import car_model


@dataclass
class StraightMPCConfig:
    dt: float = 0.1
    horizon: int = 40
    theta: float = 0.18
    latency: float = 0.0
    tau: float = 0.33
    a_acc: float = 1.0
    a_dec: float = 1.3
    v_max: float = 1.5
    v_ref: float = 1.2
    car_len: float = 0.586
    gap_ref: float = 1.0
    stop_buffer: float = 0.25
    d_min: float = 0.3
    h_safe: float = 0.4
    q_v: float = 1.0
    q_g: float = 0.5
    q_dv: float = 1.0
    r_du: float = 5.0
    w_term: float = 5.0
    rho1: float = 1000.0
    rho2: float = 1000.0
    robust_stop: bool = False   # soft stop lines, dilemma zone, no command on failure
    rho_stop: float = 1.0e4     # robust_stop: linear and quadratic weight of the stop slack
    max_fail: int = 5           # robust_stop: failed solves in a row before giving up
    ss_mode: str = 'off'        # string stability: off | paper | pf (as RingMPC)
    ss_gamma: Optional[float] = None  # None / <= 0: 0.45 paper, 0.9 pf
    ss_gamma_min: float = 0.15
    ss_eps: float = 0.8
    ss_rho: float = 100.0
    ss_floor: float = 0.05

    @property
    def d(self):
        return max(0, int(round((self.theta + self.latency) / self.dt)))

    @property
    def gamma(self):
        if self.ss_gamma is not None and self.ss_gamma > 0:
            return float(self.ss_gamma)
        return 0.9 if self.ss_mode == 'pf' else 0.45


@dataclass
class StraightMPCResult:
    u: np.ndarray
    ok: bool
    status: str
    solve_time: float
    iters: int
    max_slack: float
    s_plan: np.ndarray
    v_plan: np.ndarray
    g_plan: np.ndarray
    valid: bool = True    # False: do not publish u (robust_stop only)
    u_plan: Optional[np.ndarray] = None   # (H, n) planned commands
    e_plan: Optional[np.ndarray] = None   # (H+1, n) spacing errors to car 0 (ss_mode != off)
    ss_slack: float = 0.0


class StraightMPC:
    """Solve one centralized sparse QP for an ordered open platoon."""

    def __init__(self, n, cfg=None):
        if n < 1:
            raise ValueError('n must be positive')
        self.n = n
        self.cfg = cfg or StraightMPCConfig()
        self.d = self.cfg.d
        self.nx = 2 + self.d
        self.A1, self.B1 = car_model(self.cfg.dt, self.cfg.tau, self.d)
        self.z = None
        self.last_u = None
        self.prev_sol = None
        self.n_fail = 0             # failed solves in a row
        self.passing = {}           # robust_stop: car -> stop lines it passes on yellow
        self._blocks = []           # widths of the slack blocks after the inputs (H rows each)
        self.prev_e = None          # (H+1, n) error plan of the previous solve (ss_mode)
        assert self.cfg.ss_mode in ('off', 'paper', 'pf'), f'ss_mode {self.cfg.ss_mode!r}'

    def reset(self):
        self.z = self.last_u = self.prev_sol = self.prev_e = None
        self.n_fail = 0
        self.passing = {}

    def _ss_bounds(self, s0, free):
        """Bounds (lo, hi) on e_i = s_i - s_0 + i*spacing for j = d+1..H, shape (H, n);
        free[i] = no bound for car i. Rows j <= d stay unbounded."""
        c, n, H, d = self.cfg, self.n, self.cfg.horizon, self.d
        sp_ = c.gap_ref + c.car_len
        lo = np.full((H, n), -np.inf)
        hi = np.full((H, n), np.inf)
        if n < 2:
            return lo, hi
        e_now = s0 - s0[0] + np.arange(n) * sp_
        prev = self.prev_e
        m_of = lambda i: (np.abs(prev[:, i]).max() if prev is not None  # noqa: E731
                          else abs(e_now[i]))
        M1 = max(m_of(1), c.ss_floor)
        J = np.arange(d + 1, H + 1)
        for i in range(1, n):
            if free[i]:
                continue
            if c.ss_mode == 'paper':
                if prev is not None:
                    e_a = np.r_[prev[1:, i], prev[-1:, i]]
                    b = c.ss_eps ** i * M1
                    lo[J - 1, i], hi[J - 1, i] = e_a[J] - b, e_a[J] + b
                elif i >= 2:
                    f = (i - 2) / max(1, n - 3)
                    b = (c.gamma + f * (c.ss_gamma_min - c.gamma)) * M1
                    lo[J - 1, i], hi[J - 1, i] = -b, b
            elif c.ss_mode == 'pf' and i >= 2:
                b = c.gamma * max(m_of(i - 1), c.ss_floor)
                lo[J - 1, i], hi[J - 1, i] = -b, b
        return lo, hi

    def _stop_bounds(self, s0, v, stops):
        """robust_stop: bound on the progress of each car (None = free) from the stop
        lines stops = [(line, yellow)], with the dilemma zone on yellow."""
        c = self.cfg
        react = c.theta + c.latency
        bounds = []
        for i in range(self.n):
            front = s0[i] + c.car_len / 2
            passing = {p for p in self.passing.get(i, set()) if front <= p + 1e-6}
            held = []
            for p, yellow in stops:
                if front > p or round(p, 3) in passing:
                    continue                       # past the line, or passing it
                bound = p - c.car_len / 2 - c.stop_buffer
                stop_at = s0[i] + v[i] * react + v[i] ** 2 / (2 * c.a_dec)
                if yellow and stop_at > bound:
                    passing.add(round(p, 3))       # cannot stop any more: go through
                    continue
                held.append(bound)
            self.passing[i] = passing
            bounds.append(min(held) if held else None)
        return bounds

    def solve(self, positions, speeds, stop_lines=(), controlled=None, v_hold=None):
        c, n, H, d, nx = self.cfg, self.n, self.cfg.horizon, self.d, self.nx
        s0 = np.asarray(positions, float).reshape(n)
        v = np.maximum(0.0, np.asarray(speeds, float).reshape(n))
        # stop_lines: (line, active) or (line, active, yellow); yellow = going to red
        stops = [(float(sl[0]), bool(sl[2]) if len(sl) > 2 else False)
                 for sl in stop_lines if sl[1]]
        robust = bool(c.robust_stop)
        bounds = self._stop_bounds(s0, v, stops) if robust else None
        ctrl = np.ones(n, bool) if controlled is None else np.asarray(controlled, bool)
        hold = v.copy() if v_hold is None else np.asarray(v_hold, float).reshape(n)
        if self.z is None:
            self.z = np.tile(v[:, None], (1, d))
            self.last_u = v.copy()
        self.z[~ctrl] = hold[~ctrl, None]
        self.last_u[~ctrl] = hold[~ctrl]

        off_u = (H + 1) * n * nx
        # Slacks are allocated for every predicted follower gap. This keeps the
        # QP layout stable even as traffic lights split and rejoin the train.
        n_gap = H * max(0, n - 1)
        off_e = off_u + H * n
        # robust_stop: one stop slack per car and step (fixed layout, as the gap slacks)
        n_stop = H * n if robust else 0
        off_s = off_e + n_gap
        ss = c.ss_mode != 'off' and n > 1
        n_ss = H * (n - 1) if ss else 0
        off_ss = off_s + n_stop
        nz = off_ss + n_ss
        self._blocks = ([max(0, n - 1)] + ([n] if robust else [])
                        + ([n - 1] if ss else []))
        X = lambda j, i, k: j*n*nx + i*nx + k
        U = lambda j, i: off_u + j*n + i
        E = lambda j, i: off_e + (j-1)*(n-1) + (i-1)
        S = lambda j, i: off_s + (j-1)*n + i
        Q = lambda j, i: off_ss + (j-1)*(n-1) + (i-1)     # string-stability slack

        # Sparse quadratic objective, assembled from weighted least-squares rows.
        split_any = np.zeros(n, bool)    # car separated from car 0 by a stop line
        rr, cc, vv, weights, targets = [], [], [], [], []
        def residual(terms, weight, target=0.0):
            row = len(weights)
            for col, val in terms:
                rr.append(row); cc.append(col); vv.append(val)
            weights.append(weight)
            targets.append(target)

        for j in range(1, H + 1):
            wt = c.w_term if j == H else 1.0
            for i in range(n):
                residual([(X(j, i, 1), 1.0)], c.q_v * wt, c.v_ref)
            for i in range(1, n):
                # Split if any active stop line lies between follower and leader.
                if robust:
                    # split if the follower is held by a line its leader is not held by
                    split = bounds[i] is not None and (bounds[i-1] is None or
                                                       bounds[i-1] > bounds[i] + 1e-6)
                else:
                    split = any(s0[i] < p <= s0[i-1] for p, _ in stops)
                split_any[i] = split or split_any[i-1]
                if not split:
                    residual([(X(j, i-1, 0), 1.0), (X(j, i, 0), -1.0)],
                             c.q_g * wt, c.gap_ref + c.car_len)
                    residual([(X(j, i, 1), 1.0), (X(j, i-1, 1), -1.0)], c.q_dv * wt)
        for j in range(H):
            for i in range(n):
                if j == 0:
                    # Penalize the change from the command already being
                    # applied, not the absolute value of the first command.
                    residual([(U(j, i), 1.0)], c.r_du, self.last_u[i])
                else:
                    residual([(U(j, i), 1.0), (U(j-1, i), -1.0)], c.r_du)
        R = sp.csc_matrix((vv, (rr, cc)), shape=(len(weights), nz))
        w = np.asarray(weights)
        ne = off_s - off_e
        P = 2 * R.T @ sp.diags(w) @ R + sp.diags(np.r_[np.zeros(off_e), 2*c.rho2*np.ones(ne),
                                                       2*c.rho_stop*np.ones(n_stop),
                                                       2*c.ss_rho*np.ones(n_ss)])
        P = sp.triu(P).tocsc()
        q = np.r_[-2 * np.asarray(R.T @ (w * np.asarray(targets))).reshape(-1)[:off_e],
                  c.rho1*np.ones(ne), c.rho_stop*np.ones(n_stop), c.ss_rho*np.ones(n_ss)]

        ar, ac, av, lo, hi = [], [], [], [], []
        def constraint(terms, lower=-np.inf, upper=np.inf):
            row = len(lo)
            for col, val in terms:
                ar.append(row); ac.append(col); av.append(val)
            lo.append(lower); hi.append(upper)
        for i in range(n):
            for k in range(nx):
                constraint([(X(0, i, k), 1.0)], self.z[i, k-2] if k >= 2 else
                           (s0[i] if k == 0 else v[i]), self.z[i, k-2] if k >= 2 else
                           (s0[i] if k == 0 else v[i]))
        for j in range(H):
            for i in range(n):
                for k in range(nx):
                    terms = [(X(j+1, i, k), 1.0)] + [(X(j, i, m), -self.A1[k,m])
                        for m in range(nx) if self.A1[k,m] != 0.0]
                    if self.B1[k,0] != 0.0:
                        terms.append((U(j, i), -self.B1[k,0]))
                    constraint(terms, 0.0, 0.0)
        for j in range(1, H+1):
            for i in range(1, n):
                constraint([(X(j,i-1,0),1.0),(X(j,i,0),-1.0),
                            (X(j,i,1),-c.h_safe),(E(j,i),1.0)], c.d_min+c.car_len)
        for e in range(off_e, nz):
            constraint([(e, 1.0)], 0.0, np.inf)
        for j in range(H):
            for i in range(n):
                constraint([(U(j,i),1.0)], 0.0 if ctrl[i] else hold[i],
                           c.v_max if ctrl[i] else hold[i])
        for j in range(H):
            if j+d <= H:
                for i in range(n):
                    constraint([(U(j,i),1.0),(X(j+d,i,1),-1.0)],
                               -c.tau*c.a_dec if ctrl[i] else -np.inf,
                               c.tau*c.a_acc if ctrl[i] else np.inf)
        # A stop line is a persistent upper bound for cars still upstream at solve time.
        stop_rows = []
        if robust:
            for e in range(off_s, nz):
                constraint([(e, 1.0)], 0.0, np.inf)
            for i in range(n):
                if bounds[i] is None:
                    continue
                for j in range(d + 1, H + 1):     # s(j) for j <= d is fixed already
                    stop_rows.append((len(lo), i, j, bounds[i]))
                    constraint([(X(j, i, 0), 1.0), (S(j, i), -1.0)], upper=bounds[i])
        for i in range(n if not robust else 0):
            active = [p-c.car_len/2-c.stop_buffer for p, _ in stops if s0[i] <= p]
            if active:
                bound = min(active)
                for j in range(1, H+1):
                    stop_rows.append((len(lo), i, j, bound))
                    constraint([(X(j,i,0),1.0)], upper=bound)
        if ss:
            # lo <= e_i + Q  and  e_i - Q <= hi, e_i = s_i - s_0 + i*spacing
            sp_ = c.gap_ref + c.car_len
            ss_lo, ss_hi = self._ss_bounds(s0, split_any | ~ctrl)
            for e in range(off_ss, nz):
                constraint([(e, 1.0)], 0.0, np.inf)
            for j in range(1, H + 1):
                for i in range(1, n):
                    if np.isfinite(ss_lo[j-1, i]):
                        constraint([(X(j,i,0),1.0),(X(j,0,0),-1.0),(Q(j,i),1.0)],
                                   lower=ss_lo[j-1, i] - i*sp_)
                    if np.isfinite(ss_hi[j-1, i]):
                        constraint([(X(j,i,0),1.0),(X(j,0,0),-1.0),(Q(j,i),-1.0)],
                                   upper=ss_hi[j-1, i] - i*sp_)
        A = sp.csc_matrix((av,(ar,ac)),shape=(len(lo),nz))
        t0 = time.perf_counter()
        solver = osqp.OSQP()
        solver.setup(P=P, q=q, A=A, l=np.asarray(lo), u=np.asarray(hi), verbose=False,
                     warm_start=True, polish=False, eps_abs=1e-4, eps_rel=1e-4, max_iter=4000)
        if self.prev_sol is not None and len(self.prev_sol) == nz:
            solver.warm_start(x=self._shift(self.prev_sol))
        result = solver.solve()
        elapsed = time.perf_counter()-t0
        status = str(result.info.status)
        ok = status in ('solved','solved inaccurate') and result.x is not None and np.all(np.isfinite(result.x))
        self.n_fail = 0 if ok else self.n_fail + 1
        if ok:
            sol = result.x
            self.prev_sol = sol.copy()
        elif robust and self.n_fail > c.max_fail:
            sol = None                    # the old plan is too old: give up until a solve works
            self.prev_sol = None
        elif self.prev_sol is not None and len(self.prev_sol) == nz:
            sol = self._shift(self.prev_sol)
            self.prev_sol = sol.copy()
        else:
            sol = None
        valid = not (robust and sol is None)
        e_plan, ss_slack = None, 0.0
        if sol is None:
            u0 = v.copy(); splan = np.tile(s0,(H+1,1)); vplan=np.tile(v,(H+1,1)); slack=0.0
            uplan = np.tile(v,(H,1))
            self.prev_e = None
        else:
            uplan = sol[off_u:off_e].reshape(H,n)
            u0 = np.clip(uplan[0],0,c.v_max)
            states = sol[:off_u].reshape(H+1,n,nx)
            splan, vplan = states[:,:,0], states[:,:,1]
            slack = float(max(0.0, np.max(sol[off_e:off_ss]))) if off_ss > off_e else 0.0
            if ss:
                e_plan = splan - splan[:, :1] + np.arange(n)[None, :] * (c.gap_ref + c.car_len)
                ss_slack = float(max(0.0, np.max(sol[off_ss:])))
                self.prev_e = e_plan
        u0[~ctrl] = hold[~ctrl]
        if not valid:
            # nothing is published: the cars follow their IDM, so the commands in the dead
            # time are unknown; assume they hold their speed
            self.z = np.tile(v[:, None], (1, d))
        elif d:
            self.z = np.column_stack([u0,self.z[:,:-1]])
        self.last_u = u0.copy()
        gaps = np.column_stack([np.full(H+1,np.nan), splan[:,:-1]-splan[:,1:]-c.car_len])
        return StraightMPCResult(u0,ok,status,elapsed,int(result.info.iter),slack,splan,vplan,gaps,
                                 valid,uplan,e_plan,ss_slack)

    def _shift(self, sol):
        H,n,nx=self.cfg.horizon,self.n,self.nx
        out=sol.copy(); off_u=(H+1)*n*nx; off_e=off_u+H*n
        x=sol[:off_u].reshape(H+1,n*nx)
        out[:off_u]=np.vstack([x[1:],x[-1:]]).ravel()
        u=sol[off_u:off_e].reshape(H,n)
        out[off_u:off_e]=np.vstack([u[1:],u[-1:]]).ravel()
        start=off_e
        for width in self._blocks:          # slack blocks, H rows each
            if width and len(sol)>=start+H*width:
                e=sol[start:start+H*width].reshape(H,width)
                out[start:start+H*width]=np.vstack([e[1:],e[-1:]]).ravel()
            start+=H*width
        return out


def project_to_path(x, y, points):
    """Closest monotonic-route segment projection, returning progress and distance."""
    pts=np.asarray(points,float).reshape(-1,2)
    best=(float('inf'),0.0)
    acc=0.0
    for a,b in zip(pts[:-1],pts[1:]):
        delta=b-a; length=float(np.linalg.norm(delta))
        if length <= 1e-9: continue
        t=float(np.clip(np.dot(np.array([x,y])-a,delta)/(length*length),0,1))
        dist=float(np.linalg.norm(np.array([x,y])-(a+t*delta)))
        if dist<best[0]: best=(dist,acc+t*length)
        acc+=length
    return best[1],best[0]

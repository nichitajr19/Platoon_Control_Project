"""Centralized open-lane longitudinal platooning MPC (no ROS dependencies).

The vehicle model and exact zero-order-hold discretization are shared with the
ring controller. Positions are absolute path progress: vehicle zero is the
leader and there is no wrap-around. Traffic lights are represented by linear
upper bounds on predicted progress. Gap and speed matching costs are removed
for any pair split by an active red/yellow stop line.
"""
import time
from dataclasses import dataclass

import numpy as np
import osqp
import scipy.sparse as sp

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

    @property
    def d(self):
        return max(0, int(round((self.theta + self.latency) / self.dt)))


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

    def reset(self):
        self.z = self.last_u = self.prev_sol = None

    def solve(self, positions, speeds, stop_lines=(), controlled=None, v_hold=None):
        c, n, H, d, nx = self.cfg, self.n, self.cfg.horizon, self.d, self.nx
        s0 = np.asarray(positions, float).reshape(n)
        v = np.maximum(0.0, np.asarray(speeds, float).reshape(n))
        stops = [(float(pos), bool(active)) for pos, active in stop_lines if active]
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
        nz = off_e + n_gap
        X = lambda j, i, k: j*n*nx + i*nx + k
        U = lambda j, i: off_u + j*n + i
        E = lambda j, i: off_e + (j-1)*(n-1) + (i-1)

        # Sparse quadratic objective, assembled from weighted least-squares rows.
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
                split = any(s0[i] < p <= s0[i-1] for p, _ in stops)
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
        ne = nz - off_e
        P = 2 * R.T @ sp.diags(w) @ R + sp.diags(np.r_[np.zeros(off_e), 2*c.rho2*np.ones(ne)])
        P = sp.triu(P).tocsc()
        q = np.r_[-2 * np.asarray(R.T @ (w * np.asarray(targets))).reshape(-1)[:off_e],
                  c.rho1*np.ones(ne)]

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
        for i in range(n):
            active = [p-c.car_len/2-c.stop_buffer for p, _ in stops if s0[i] <= p]
            if active:
                bound = min(active)
                for j in range(1, H+1):
                    stop_rows.append((len(lo), i, j, bound))
                    constraint([(X(j,i,0),1.0)], upper=bound)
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
        if ok:
            sol = result.x
            self.prev_sol = sol.copy()
        elif self.prev_sol is not None and len(self.prev_sol) == nz:
            sol = self._shift(self.prev_sol)
            self.prev_sol = sol.copy()
        else:
            sol = None
        if sol is None:
            u0 = v.copy(); splan = np.tile(s0,(H+1,1)); vplan=np.tile(v,(H+1,1)); slack=0.0
        else:
            u0 = np.clip(sol[off_u:off_e].reshape(H,n)[0],0,c.v_max)
            states = sol[:off_u].reshape(H+1,n,nx)
            splan, vplan = states[:,:,0], states[:,:,1]
            slack = float(max(0.0, np.max(sol[off_e:]))) if ne else 0.0
        u0[~ctrl] = hold[~ctrl]
        if d:
            self.z = np.column_stack([u0,self.z[:,:-1]])
        self.last_u = u0.copy()
        gaps = np.column_stack([np.full(H+1,np.nan), splan[:,:-1]-splan[:,1:]-c.car_len])
        return StraightMPCResult(u0,ok,status,elapsed,int(result.info.iter),slack,splan,vplan,gaps)

    def _shift(self, sol):
        H,n,nx=self.cfg.horizon,self.n,self.nx
        out=sol.copy(); off_u=(H+1)*n*nx; off_e=off_u+H*n
        x=sol[:off_u].reshape(H+1,n*nx)
        out[:off_u]=np.vstack([x[1:],x[-1:]]).ravel()
        u=sol[off_u:off_e].reshape(H,n)
        out[off_u:off_e]=np.vstack([u[1:],u[-1:]]).ravel()
        if len(sol)>off_e:
            e=sol[off_e:].reshape(H,max(0,n-1))
            out[off_e:]=np.vstack([e[1:],e[-1:]]).ravel()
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

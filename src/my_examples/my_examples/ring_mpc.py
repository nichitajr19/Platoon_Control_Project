"""Centralized longitudinal MPC for N cars on a ring road (or an open lane).

No ROS here: the same class runs in the offline simulation (analysis/ring_mpc_sim.py)
and, later, inside a ROS 2 node. Solver: OSQP, sparse QP.

Model of one car (svea_core/models/actuation.py, identified on the real car), sampled
with a zero-order hold at dt:

    w[k]   = u[k - d]                              dead time, d = round((theta + latency) / dt)
    v[k+1] = alpha v[k] + (1 - alpha) w[k]         first-order lag, alpha = exp(-dt / tau)
    s[k+1] = s[k] + tau (1 - alpha) v[k] + (dt - tau (1 - alpha)) w[k]

State of one car x = [s, v, z1 .. zd], with z1 = u[k-1] ... zd = u[k-d]: the commands
already sent but not applied yet (the delay buffer). The cars do not push each other: the
dynamics are block diagonal, the cars are coupled only by the cost and the gap constraints.

Decision variables: states x[0..H], commands u[0..H-1], one slack per gap constraint.

    cost =  sum_{j=1..H} sum_i  q_v (v_i - v_ref)^2 + q_g (g_i - g_ref)^2 + q_dv (v_i - v_lead)^2
          + sum_{j=0..H-1} sum_i  r_du (u_i[j] - u_i[j-1])^2
          + sum  rho1 eps + rho2 eps^2
          (the state terms of the last step are weighted w_term times: terminal cost)

    x[0] = measured state,  x[j+1] = A x[j] + B u[j]
    0 <= u <= v_max
    -tau a_dec <= u[k] - v[k+d] <= tau a_acc     acceleration while u[k] acts (the lag never
                                                 saturates, so the linear model stays exact)
    g_i - h_safe v_i + eps >= d_min,  eps >= 0   soft: the QP is always feasible.
                                                 Only from step d+1: before it the gaps are
                                                 fixed by the commands already sent.

g_i is the bumper-to-bumper gap to the car in front, g_i = s_lead - s_i - car_len
(+ L_ring for car 0 on the ring, whose leader is the last car, one lap behind).

Differences from the first draft of the formulation:
  * gap target g_ref = measured mean gap on the ring (fixed by the geometry), not d0 + h v:
    otherwise the gap term and the speed term ask for two different equilibria
  * acceleration limit on (u - v) / tau, not on the change of u (u may jump, v follows)
  * soft gap constraint, active only after the dead time
  * positions re-anchored at every solve from the measured gaps: no lap counting, no modulo
  * uncontrolled cars (e.g. the disturbed one): command fixed to their measured speed
"""
import time
from dataclasses import dataclass
from typing import Optional

import numpy as np
import osqp
import scipy.sparse as sp

__all__ = ['MPCConfig', 'MPCResult', 'RingMPC', 'car_model', 'ring_gaps_from_xy']


@dataclass
class MPCConfig:
    dt: float = 0.1          # [s] sampling time of the MPC (10 Hz, as the V2V)
    horizon: int = 40        # [steps] prediction horizon H (4 s)
    theta: float = 0.18      # [s] actuation dead time while moving (actuation.IDENTIFIED)
    latency: float = 0.0     # [s] extra delay in the loop (V2V, solve, command transport)
    tau: float = 0.33        # [s] time constant of the speed response
    a_acc: float = 1.0       # [m/s^2] acceleration limit (comfort; the sim allows 2.0)
    a_dec: float = 1.3       # [m/s^2] braking limit of the real car
    v_max: float = 1.5       # [m/s]
    v_ref: float = 1.2       # [m/s] cruise speed (same as the IDM desired speed v0)
    car_len: float = 0.586   # [m] bumper to bumper
    d_min: float = 0.3       # [m] minimum gap (soft constraint)
    h_safe: float = 0.4      # [s] extra gap per m/s of own speed in the safety constraint
    ring: bool = True        # True: car 0 follows the last car. False: car 0 leads
    gap_ref: Optional[float] = None  # [m] gap target; None = mean measured gap (ring)
    q_v: float = 1.0         # weight speed - v_ref
    q_g: float = 0.5         # weight gap - gap target
    q_dv: float = 1.0        # weight speed - speed of the car in front
    r_du: float = 5.0        # weight change of command between steps
    w_term: float = 5.0      # multiplier of the state weights at the last step
    rho1: float = 1e3        # linear penalty of the gap slack (exact penalty)
    rho2: float = 1e3        # quadratic penalty of the gap slack

    @property
    def d(self) -> int:
        """Dead time in steps (length of the command buffer)."""
        return max(0, int(round((self.theta + self.latency) / self.dt)))


@dataclass
class MPCResult:
    u: np.ndarray            # (n,) command to send now [m/s]
    ok: bool                 # False: solver failed, u is the fallback
    status: str
    solve_time: float        # [s] update + solve
    iters: int
    max_slack: float         # [m] largest violation of the gap constraint in the plan
    v_plan: np.ndarray       # (H+1, n) predicted speeds
    g_plan: np.ndarray       # (H+1, n) predicted gaps
    u_plan: np.ndarray       # (H, n) planned commands


def car_model(dt, tau, d):
    """Discrete model of one car, state [s, v, z1..zd], input u (ZOH, exact for the lag)."""
    alpha = np.exp(-dt / tau)
    bs_v = tau * (1.0 - alpha)       # how much v[k] moves s during the step
    bs_w = dt - bs_v                 # how much the applied command moves s during the step
    nx = 2 + d
    A = np.zeros((nx, nx))
    B = np.zeros((nx, 1))
    A[0, 0], A[0, 1], A[1, 1] = 1.0, bs_v, alpha
    if d == 0:                       # no dead time: the command acts at once
        B[0, 0], B[1, 0] = bs_w, 1.0 - alpha
    else:
        A[0, 1 + d], A[1, 1 + d] = bs_w, 1.0 - alpha   # zd = u[k-d] is the applied command
        B[2, 0] = 1.0                                  # z1[k+1] = u[k]
        for m in range(1, d):                          # z_{m+1}[k+1] = z_m[k]
            A[2 + m, 1 + m] = 1.0
    return A, B


def ring_gaps_from_xy(xs, ys, center, radius, car_len):
    """Bumper-to-bumper gaps on a circular ring from the positions of the cars.

    Cars in driving order, car i follows car i-1 and car 0 follows the last one.
    Arc length along the nominal circle; the cars drive counterclockwise (as on the ring
    of floor2.launch.py). Returns (gaps, ring_length).
    """
    ang = np.arctan2(np.asarray(ys) - center[1], np.asarray(xs) - center[0])
    dang = (np.roll(ang, 1) - ang) % (2 * np.pi)       # angle to the car in front, [0, 2pi)
    return dang * radius - car_len, 2 * np.pi * radius


class RingMPC:
    """Centralized MPC: gaps and speeds of all cars in, speed commands of all cars out.

    Call solve() once per control step (every cfg.dt). The class remembers the commands it
    returned: they are the delay buffer z of the next solve.
    """

    def __init__(self, n, cfg: Optional[MPCConfig] = None):
        assert n >= 2
        self.n = n
        self.cfg = cfg or MPCConfig()
        self.d = self.cfg.d
        self.nx = 2 + self.d
        self.A1, self.B1 = car_model(self.cfg.dt, self.cfg.tau, self.d)
        self.z = None             # (n, d) commands sent, column 0 the newest
        self.last_u = None        # (n,) last command sent
        self.prev_sol = None      # previous QP solution (warm start, fallback)
        self._build()

    # ---------------------------------------------------------------- indices
    def _X(self, j, i, k):
        return j * self.n * self.nx + i * self.nx + k

    def _U(self, j, i):
        return self.off_u + j * self.n + i

    def _E(self, j, i):          # slack of the gap constraint, j = d+1 .. H
        return self.off_e + (j - self.d - 1) * self.n + i

    # ---------------------------------------------------------------- build once
    def _build(self):
        c, n, H, d, nx = self.cfg, self.n, self.cfg.horizon, self.d, self.nx
        self.off_u = (H + 1) * n * nx
        self.off_e = self.off_u + H * n
        self.j_gap = list(range(d + 1, H + 1))           # steps with a gap constraint
        self.nz = self.off_e + len(self.j_gap) * n
        self.lead = [(i - 1) % n for i in range(n)]
        self.has_lead = np.array([c.ring or i > 0 for i in range(n)])
        self.wrap = np.array([1.0 if (c.ring and i == 0) else 0.0 for i in range(n)])

        # ---- cost: sum w_r (R z + c_r)^2, c_r = linear in (v_ref, g_ref, L_ring, u_prev)
        rr, rc, rv = [], [], []
        w, k_vref, k_gref, k_L, k_const, k_up = [], [], [], [], [], []

        def res(entries, weight, vref=0.0, gref=0.0, L=0.0, const=0.0, up=-1):
            r = len(w)
            for col, val in entries:
                rr.append(r)
                rc.append(col)
                rv.append(val)
            w.append(weight)
            k_vref.append(vref)
            k_gref.append(gref)
            k_L.append(L)
            k_const.append(const)
            k_up.append(up)

        X, U = self._X, self._U
        for j in range(1, H + 1):
            wt = c.w_term if j == H else 1.0
            for i in range(n):
                res([(X(j, i, 1), 1.0)], c.q_v * wt, vref=-1.0)
                if self.has_lead[i]:
                    ld = self.lead[i]
                    res([(X(j, ld, 0), 1.0), (X(j, i, 0), -1.0)], c.q_g * wt,
                        gref=-1.0, L=self.wrap[i], const=-c.car_len)
                    res([(X(j, i, 1), 1.0), (X(j, ld, 1), -1.0)], c.q_dv * wt)
        for j in range(H):
            for i in range(n):
                if j == 0:
                    res([(U(0, i), 1.0)], c.r_du, up=i)
                else:
                    res([(U(j, i), 1.0), (U(j - 1, i), -1.0)], c.r_du)

        nr = len(w)
        self.R = sp.csc_matrix((rv, (rr, rc)), shape=(nr, self.nz))
        self.w = np.array(w)
        self.k_vref, self.k_gref = np.array(k_vref), np.array(k_gref)
        self.k_L, self.k_const = np.array(k_L), np.array(k_const)
        self.k_up = np.array(k_up)
        ne = self.nz - self.off_e
        P = 2 * self.R.T @ sp.diags(self.w) @ self.R
        P = P + sp.diags(np.r_[np.zeros(self.off_e), 2 * c.rho2 * np.ones(ne)])
        self.P = sp.triu(P).tocsc()
        self.q_slack = np.r_[np.zeros(self.off_e), c.rho1 * np.ones(ne)]

        # ---- constraints l <= A z <= u
        ar, ac, av = [], [], []
        row = [0]

        def con(entries):
            for col, val in entries:
                ar.append(row[0])
                ac.append(col)
                av.append(val)
            row[0] += 1
            return row[0] - 1

        A1, B1 = self.A1, self.B1
        self.r_init = np.array([con([(X(0, i, k), 1.0)]) for i in range(n) for k in range(nx)])
        self.r_dyn = []
        for j in range(H):
            for i in range(n):
                for k in range(nx):
                    e = [(X(j + 1, i, k), 1.0)]
                    e += [(X(j, i, m), -A1[k, m]) for m in range(nx) if A1[k, m] != 0.0]
                    if B1[k, 0] != 0.0:
                        e.append((U(j, i), -B1[k, 0]))
                    self.r_dyn.append(con(e))
        self.r_gap = np.zeros((len(self.j_gap), n), int)
        for a, j in enumerate(self.j_gap):
            for i in range(n):
                ld = self.lead[i]
                self.r_gap[a, i] = con([(X(j, ld, 0), 1.0), (X(j, i, 0), -1.0),
                                        (X(j, i, 1), -c.h_safe), (self._E(j, i), 1.0)])
        self.r_slack = np.array([con([(e, 1.0)]) for e in range(self.off_e, self.nz)], int)
        self.r_u = np.array([[con([(U(j, i), 1.0)]) for i in range(n)] for j in range(H)])
        self.k_acc = [k for k in range(H) if k + d <= H]
        self.r_acc = np.array([[con([(U(k, i), 1.0), (X(k + d, i, 1), -1.0)])
                                for i in range(n)] for k in self.k_acc])
        self.Acon = sp.csc_matrix((av, (ar, ac)), shape=(row[0], self.nz))

        self.lo = np.zeros(row[0])
        self.hi = np.zeros(row[0])
        self.lo[self.r_slack], self.hi[self.r_slack] = 0.0, np.inf
        self.hi[self.r_gap] = np.inf

        self.solver = osqp.OSQP()
        self.solver.setup(P=self.P, q=self.q_slack.copy(), A=self.Acon, l=self.lo, u=self.hi,
                          verbose=False, warm_start=True, polish=False,
                          eps_abs=1e-4, eps_rel=1e-4, max_iter=4000)

    # ---------------------------------------------------------------- runtime
    def set_command_history(self, cmds):
        """Commands already sent to the cars, shape (n, >= d), column 0 the newest.

        Use it when the MPC takes over from another controller (e.g. the IDM).
        """
        cmds = np.asarray(cmds, float).reshape(self.n, -1)
        self.z = cmds[:, :self.d].copy()
        self.last_u = cmds[:, 0].copy()
        self.prev_sol = None

    def reset(self):
        self.z, self.last_u, self.prev_sol = None, None, None

    def solve(self, gaps, speeds, controlled=None, v_hold=None) -> MPCResult:
        """One MPC step.

        gaps:       (n,) bumper-to-bumper gap of each car to the car in front [m]
                    (gaps[0] = to the last car on the ring; ignored on an open lane)
        speeds:     (n,) measured speeds [m/s]
        controlled: (n,) bool, False = the MPC does not command that car (its command is
                    assumed constant = v_hold); None = all controlled
        v_hold:     (n,) assumed command of the uncontrolled cars; None = their speed
        """
        c, n, H, d = self.cfg, self.n, self.cfg.horizon, self.d
        gaps = np.asarray(gaps, float)
        v = np.asarray(speeds, float)
        ctrl = np.ones(n, bool) if controlled is None else np.asarray(controlled, bool)
        hold = v.copy() if v_hold is None else np.asarray(v_hold, float)

        # positions re-anchored at every step: car 0 at s = 0, the others behind it
        s = np.zeros(n)
        for i in range(1, n):
            s[i] = s[i - 1] - gaps[i] - c.car_len
        L = gaps.sum() + n * c.car_len if c.ring else 0.0
        if c.gap_ref is not None:
            g_ref = c.gap_ref
        else:
            g_ref = gaps.mean() if c.ring else gaps[1:].mean()

        if self.z is None:                       # first call: assume u = v so far
            self.z = np.tile(v[:, None], (1, d))
            self.last_u = v.copy()
        self.z[~ctrl] = hold[~ctrl, None]
        self.last_u[~ctrl] = hold[~ctrl]

        x0 = np.column_stack([s, v, self.z]).ravel()
        cr = (self.k_vref * c.v_ref + self.k_gref * g_ref + self.k_L * L + self.k_const)
        up = self.k_up >= 0
        cr[up] -= self.last_u[self.k_up[up]]
        q = 2 * (self.R.T @ (self.w * cr)) + self.q_slack

        lo, hi = self.lo, self.hi
        lo[self.r_init] = hi[self.r_init] = x0
        gap_lo = c.d_min + c.car_len - self.wrap * L
        lo[self.r_gap] = np.where(self.has_lead, gap_lo, -np.inf)[None, :]
        lo[self.r_u] = np.where(ctrl, 0.0, hold)[None, :]
        hi[self.r_u] = np.where(ctrl, c.v_max, hold)[None, :]
        lo[self.r_acc] = np.where(ctrl, -c.tau * c.a_dec, -np.inf)[None, :]
        hi[self.r_acc] = np.where(ctrl, c.tau * c.a_acc, np.inf)[None, :]

        t0 = time.perf_counter()
        self.solver.update(q=q, l=lo, u=hi)
        if self.prev_sol is not None:
            self.solver.warm_start(x=self._shift(self.prev_sol))
        r = self.solver.solve()
        dt_solve = time.perf_counter() - t0

        status = str(r.info.status)
        ok = status in ('solved', 'solved inaccurate') and r.x is not None \
            and np.all(np.isfinite(r.x))
        if ok:
            sol = r.x
            self.prev_sol = sol
        elif self.prev_sol is not None:          # fallback: previous plan, one step later
            sol = self._shift(self.prev_sol)
            self.prev_sol = sol
        else:                                    # fallback: keep the speeds
            sol = None

        if sol is not None:
            u_plan = sol[self.off_u:self.off_e].reshape(H, n)
            xs = sol[:self.off_u].reshape(H + 1, n, self.nx)
            v_plan = xs[:, :, 1]
            s_plan = xs[:, :, 0]
            g_plan = s_plan[:, self.lead] - s_plan - c.car_len + self.wrap * L
            slack = sol[self.off_e:]
            max_slack = float(slack.max()) if slack.size else 0.0
            u0 = np.clip(u_plan[0], 0.0, c.v_max)
        else:
            u_plan = np.tile(v, (H, 1))
            v_plan = np.tile(v, (H + 1, 1))
            g_plan = np.tile(gaps, (H + 1, 1))
            max_slack = float('nan')
            u0 = v.copy()
        u0[~ctrl] = hold[~ctrl]

        if d > 0:                                # shift the delay buffer
            self.z = np.column_stack([u0, self.z[:, :-1]])
        self.last_u = u0.copy()
        return MPCResult(u=u0, ok=ok, status=status, solve_time=dt_solve,
                         iters=int(r.info.iter), max_slack=max_slack,
                         v_plan=v_plan, g_plan=g_plan, u_plan=u_plan)

    def _shift(self, sol):
        """Solution moved one step forward (last step repeated): warm start / fallback."""
        H, n, nx = self.cfg.horizon, self.n, self.nx
        out = sol.copy()
        xs = sol[:self.off_u].reshape(H + 1, n * nx)
        out[:self.off_u] = np.vstack([xs[1:], xs[-1:]]).ravel()
        us = sol[self.off_u:self.off_e].reshape(H, n)
        out[self.off_u:self.off_e] = np.vstack([us[1:], us[-1:]]).ravel()
        if self.nz > self.off_e:
            es = sol[self.off_e:].reshape(-1, n)
            out[self.off_e:] = np.vstack([es[1:], es[-1:]]).ravel()
        return out

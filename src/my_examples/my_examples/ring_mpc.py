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

String stability (ss_mode, default 'off'), after Wang, Long, Luo, Li, Fang, "Distributed MPC
for Vehicle Platoon Control with String Stability" (CAC 2023), adapted to one centralized QP:

    spacing error  e_i[j] = s_i[j] - s_ref[j] + k_i (g_ref + car_len)     (k_i: slots behind ref)
    reference      the disturbed car (ref_car, predicted at its constant command), or, with no
                   disturbed car, a virtual car at the mean speed with uniform spacing
    chain          the cars behind the reference: c_1 (right behind it), c_2, ...
    'paper'        (6g) trust region: |e_i[j] - e^a_i[j]| <= eps^p M1, e^a = previous plan
                   one step later, M1 = max |e_c1| of the previous plan; (6f) at the first
                   step only: |e_i[j]| <= gamma_p M1, gamma_p from ss_gamma down to ss_gamma_min
    'pf'           predecessor: |e_{c_p}[j]| <= ss_gamma max |e_{c_(p-1)}| of the previous plan
The infinity norms become pairs of linear rows; the bounds are constants from the previous plan,
so the problem stays a QP. Every row has a slack (weight ss_rho), because the paper has no
disturbances and we do. M1 and the predecessor bound are at least ss_floor.
"""
import dataclasses
import time
from dataclasses import dataclass
from typing import Optional

import numpy as np
import osqp
import scipy.sparse as sp

__all__ = ['MPCConfig', 'MPCResult', 'RingMPC', 'apply_config', 'car_model',
           'ring_gaps_from_xy']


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
    ss_mode: str = 'off'     # string stability: off | paper | pf (see the module docstring)
    ss_gamma: Optional[float] = None  # paper: gamma of the 2nd car of the chain (None = 0.45);
                                      # pf: predecessor ratio (None = 0.9); <= 0 = default
    ss_gamma_min: float = 0.15  # paper: gamma of the last car of the chain (linear in between)
    ss_eps: float = 0.8      # paper: trust region eps_p = ss_eps ** p (p = place in the chain);
                             # the paper's 0.5 makes the ring oscillate (ring_mpc_sim.py)
    ss_rho: float = 100.0    # linear and quadratic weight of the string-stability slack
    ss_floor: float = 0.05   # [m] minimum M1 / predecessor error in the bounds

    @property
    def d(self) -> int:
        """Dead time in steps (length of the command buffer)."""
        return max(0, int(round((self.theta + self.latency) / self.dt)))

    @property
    def gamma(self) -> float:
        """ss_gamma, or the default of ss_mode."""
        if self.ss_gamma is not None and self.ss_gamma > 0:
            return float(self.ss_gamma)
        return 0.9 if self.ss_mode == 'pf' else 0.45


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
    e_plan: Optional[np.ndarray] = None  # (H+1, n) predicted spacing errors (ss_mode != off)
    ss_slack: float = 0.0    # [m] largest violation of the string-stability bounds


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
        self.prev_e = None        # (ref key, (H+1, n) error plan) of the previous solve
        assert self.cfg.ss_mode in ('off', 'paper', 'pf'), f'ss_mode {self.cfg.ss_mode!r}'
        self._build()

    # ---------------------------------------------------------------- indices
    def _X(self, j, i, k):
        return j * self.n * self.nx + i * self.nx + k

    def _U(self, j, i):
        return self.off_u + j * self.n + i

    def _E(self, j, i):          # slack of the gap constraint, j = d+1 .. H
        return self.off_e + (j - self.d - 1) * self.n + i

    def _S(self, j, i):          # slack of the string-stability rows, j = d+1 .. H
        return self.off_ss + (j - self.d - 1) * self.n + i

    # ---------------------------------------------------------------- build once
    def _build(self):
        c, n, H, d, nx = self.cfg, self.n, self.cfg.horizon, self.d, self.nx
        self.off_u = (H + 1) * n * nx
        self.off_e = self.off_u + H * n
        self.j_gap = list(range(d + 1, H + 1))           # steps with a gap constraint
        self.ss = c.ss_mode != 'off'
        self.off_ss = self.off_e + len(self.j_gap) * n
        self.nz = self.off_ss + (len(self.j_gap) * n if self.ss else 0)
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
        ne = self.off_ss - self.off_e
        nss = self.nz - self.off_ss
        P = 2 * self.R.T @ sp.diags(self.w) @ self.R
        P = P + sp.diags(np.r_[np.zeros(self.off_e), 2 * c.rho2 * np.ones(ne),
                               2 * c.ss_rho * np.ones(nss)])
        self.P = sp.triu(P).tocsc()
        self.q_slack = np.r_[np.zeros(self.off_e), c.rho1 * np.ones(ne), c.ss_rho * np.ones(nss)]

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
        if self.ss:   # lo_ij <= s_i[j] + S_ij  and  s_i[j] - S_ij <= hi_ij
            self.r_ss_lo = np.array([[con([(X(j, i, 0), 1.0), (self._S(j, i), 1.0)])
                                      for i in range(n)] for j in self.j_gap], int)
            self.r_ss_hi = np.array([[con([(X(j, i, 0), 1.0), (self._S(j, i), -1.0)])
                                      for i in range(n)] for j in self.j_gap], int)
        self.r_u = np.array([[con([(U(j, i), 1.0)]) for i in range(n)] for j in range(H)])
        self.k_acc = [k for k in range(H) if k + d <= H]
        self.r_acc = np.array([[con([(U(k, i), 1.0), (X(k + d, i, 1), -1.0)])
                                for i in range(n)] for k in self.k_acc])
        self.Acon = sp.csc_matrix((av, (ar, ac)), shape=(row[0], self.nz))

        self.lo = np.zeros(row[0])
        self.hi = np.zeros(row[0])
        self.lo[self.r_slack], self.hi[self.r_slack] = 0.0, np.inf
        self.hi[self.r_gap] = np.inf
        if self.ss:
            self.lo[self.r_ss_lo], self.hi[self.r_ss_lo] = -np.inf, np.inf
            self.lo[self.r_ss_hi], self.hi[self.r_ss_hi] = -np.inf, np.inf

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
        self.z, self.last_u, self.prev_sol, self.prev_e = None, None, None, None

    # ---------------------------------------------------------------- string stability
    def _ss_targets(self, s, v, hold, L, g_ref, ref_car):
        """Target positions (H+1, n) with e = s - target, the chain and the reference key."""
        c, n, H = self.cfg, self.n, self.cfg.horizon
        spacing = g_ref + c.car_len
        j = np.arange(H + 1)
        if ref_car is not None:
            r = int(ref_car)
            x = np.r_[s[r], v[r], self.z[r]]          # the reference car at its constant command
            s_ref = np.empty(H + 1)
            for k in range(H + 1):
                s_ref[k] = x[0]
                x = self.A1 @ x + self.B1[:, 0] * hold[r]
            k_i = (np.arange(n) - r) % n
            wrap = np.where(np.arange(n) < r, L, 0.0)     # cars in front of r in s: one lap
            target = s_ref[:, None] - k_i[None, :] * spacing + wrap[None, :]
            chain = [(r + k) % n for k in range(1, n)]
            return target, chain, ('car', r)
        # no disturbed car: virtual car at the mean speed, uniform spacing
        base = s + np.arange(n) * spacing
        target = (base.mean() + v.mean() * c.dt * j)[:, None] - np.arange(n)[None, :] * spacing
        e0 = s - target[0]
        rv = int(np.argmax(np.abs(e0)))               # chain from the most perturbed car
        chain = [(rv + k) % n for k in range(n)]
        return target, chain, ('virtual',)

    def _ss_bounds(self, target, chain, key, s, ctrl):
        """(lo, hi) of s_i[j] for j in j_gap, shape (len(j_gap), n); +-inf = no bound."""
        c, n, H = self.cfg, self.n, self.cfg.horizon
        J = np.array(self.j_gap)
        lo = np.full((len(J), n), -np.inf)
        hi = np.full((len(J), n), np.inf)
        e_now = s - target[0]
        prev = self.prev_e[1] if (self.prev_e is not None and self.prev_e[0] == key) else None
        if prev is not None:                              # previous plan one step later
            e_a = np.vstack([prev[1:], prev[-1:]])
        m_of = lambda i: (np.abs(prev[:, i]).max() if prev is not None   # noqa: E731
                          else abs(e_now[i]))
        M1 = max(m_of(chain[0]), c.ss_floor)
        n_ch = len(chain)
        for p, i in enumerate(chain, start=1):
            if not ctrl[i]:
                continue
            if c.ss_mode == 'paper':
                if prev is not None:                      # (6g) trust region
                    b = c.ss_eps ** p * M1
                    lo[:, i] = target[J, i] + e_a[J, i] - b
                    hi[:, i] = target[J, i] + e_a[J, i] + b
                elif p >= 2:                              # (6f) at the first step
                    f = (p - 2) / max(1, n_ch - 2)
                    b = (c.gamma + f * (c.ss_gamma_min - c.gamma)) * M1
                    lo[:, i], hi[:, i] = target[J, i] - b, target[J, i] + b
            elif c.ss_mode == 'pf' and p >= 2:
                b = c.gamma * max(m_of(chain[p - 2]), c.ss_floor)
                lo[:, i], hi[:, i] = target[J, i] - b, target[J, i] + b
        return lo, hi

    def solve(self, gaps, speeds, controlled=None, v_hold=None, ref_car=None) -> MPCResult:
        """One MPC step.

        gaps:       (n,) bumper-to-bumper gap of each car to the car in front [m]
                    (gaps[0] = to the last car on the ring; ignored on an open lane)
        speeds:     (n,) measured speeds [m/s]
        controlled: (n,) bool, False = the MPC does not command that car (its command is
                    assumed constant = v_hold); None = all controlled
        v_hold:     (n,) assumed command of the uncontrolled cars; None = their speed
        ref_car:    index of the disturbed car, reference of the string stability
                    (ss_mode != off); None = virtual car at the mean speed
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
        if self.ss:
            target, chain, key = self._ss_targets(s, v, hold, L, g_ref, ref_car)
            lo[self.r_ss_lo], hi[self.r_ss_hi] = self._ss_bounds(target, chain, key, s, ctrl)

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
            slack = sol[self.off_e:self.off_ss]
            max_slack = float(slack.max()) if slack.size else 0.0
            u0 = np.clip(u_plan[0], 0.0, c.v_max)
        else:
            u_plan = np.tile(v, (H, 1))
            v_plan = np.tile(v, (H + 1, 1))
            g_plan = np.tile(gaps, (H + 1, 1))
            max_slack = float('nan')
            u0 = v.copy()
        u0[~ctrl] = hold[~ctrl]

        e_plan, ss_slack = None, 0.0
        if self.ss:
            if sol is not None:
                e_plan = s_plan - target
                ss_slack = float(sol[self.off_ss:].max())
                self.prev_e = (key, e_plan)
            else:
                self.prev_e = None

        if d > 0:                                # shift the delay buffer
            self.z = np.column_stack([u0, self.z[:, :-1]])
        self.last_u = u0.copy()
        return MPCResult(u=u0, ok=ok, status=status, solve_time=dt_solve,
                         iters=int(r.info.iter), max_slack=max_slack,
                         v_plan=v_plan, g_plan=g_plan, u_plan=u_plan,
                         e_plan=e_plan, ss_slack=ss_slack)

    def _shift(self, sol):
        """Solution moved one step forward (last step repeated): warm start / fallback."""
        H, n, nx = self.cfg.horizon, self.n, self.nx
        out = sol.copy()
        xs = sol[:self.off_u].reshape(H + 1, n * nx)
        out[:self.off_u] = np.vstack([xs[1:], xs[-1:]]).ravel()
        us = sol[self.off_u:self.off_e].reshape(H, n)
        out[self.off_u:self.off_e] = np.vstack([us[1:], us[-1:]]).ravel()
        for a, b in ((self.off_e, self.off_ss), (self.off_ss, self.nz)):   # slack blocks
            if b > a:
                es = sol[a:b].reshape(-1, n)
                out[a:b] = np.vstack([es[1:], es[-1:]]).ravel()
        return out


def apply_config(cfg, names, d):
    """(new MPCConfig, new selected mask or None, solver rebuild needed) for a /mpc/config dict.

    ss_gamma <= 0 or null = default of ss_mode; controlled [] = all the cars.
    """
    changes = {}
    if d.get('v_ref') is not None:
        v = float(d['v_ref'])
        if v < 0.0:
            raise ValueError('v_ref must be >= 0')
        changes['v_ref'] = v
    if d.get('ss_mode') is not None:
        if d['ss_mode'] not in ('off', 'pf', 'paper'):
            raise ValueError(f'unknown ss_mode {d["ss_mode"]}')
        changes['ss_mode'] = str(d['ss_mode'])
    if 'ss_gamma' in d:
        g = d['ss_gamma']
        changes['ss_gamma'] = float(g) if g is not None and float(g) > 0 else None
    selected = None
    if d.get('controlled') is not None:
        sel = [str(c) for c in d['controlled'] if c]
        unknown = set(sel) - set(names)
        if unknown:
            raise ValueError(f'controlled cars not in vehicles: {sorted(unknown)}')
        selected = np.array([not sel or name in sel for name in names])
    rebuild = any(k in changes and changes[k] != getattr(cfg, k) for k in ('ss_mode', 'ss_gamma'))
    return dataclasses.replace(cfg, **changes), selected, rebuild

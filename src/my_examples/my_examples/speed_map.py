"""Static speed map of the SVEA: speed command u [m/s] -> steady-state speed v [m/s].

The speed command sent to ActuationInterface is only a set-point for the ESC:
the car settles at a different speed v = K(u). To make the car really drive at a
desired speed v_des, send u = K^-1(v_des):

    from my_examples.speed_map import SpeedMap
    speed_map = SpeedMap.for_vehicle(is_sim)
    actuation.send_control(steering, speed_map.command(v_des))

Real car: measured on svea7 on 2026-11-09 with step_test.py and
analysis/step_fit.py (median of runs at 11.8 V and 11.35 V battery; the speed
changes by about +-5% with the battery). Below u = 0.15 the car does not move.
Simulator: sim_svea.py divides the command by 1.27 (PERC_TO_LLI_COEFF).
Details: team3_docs/step_identification.
"""
import numpy as np

# measured static map of the real car (step_fit.py, 2026-11-09)
REAL_U = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]          # command [m/s]
REAL_V = [0.0, 0.11, 0.32, 0.54, 0.77, 0.92, 1.08]    # steady-state speed [m/s]

SIM_GAIN = 1.0 / 1.27                                  # simulator: v = u / 1.27


class SpeedMap:
    """Piecewise-linear map u -> v and its inverse, from a table of points.

    The table must be increasing in both u and v. Outside the table the map
    continues with the slope of its last segment; zero and negative values pass
    through unchanged (stop, and negative commands used to brake).
    """

    def __init__(self, u, v):
        self.u = np.asarray(u, dtype=float)
        self.v = np.asarray(v, dtype=float)
        assert len(self.u) == len(self.v) >= 2, "the table needs at least two points"
        assert np.all(np.diff(self.u) > 0) and np.all(np.diff(self.v) > 0), \
            "the table must be strictly increasing in u and in v"

    @classmethod
    def real(cls):
        return cls(REAL_U, REAL_V)

    @classmethod
    def sim(cls):
        return cls([0.0, 1.0], [0.0, SIM_GAIN])

    @classmethod
    def for_vehicle(cls, is_sim):
        """The map of the simulator or of the real car."""
        return cls.sim() if is_sim else cls.real()

    def speed(self, u):
        """Steady-state speed [m/s] reached with the command u [m/s]."""
        u = float(u)
        if u <= 0.0:
            return u
        if u <= self.u[0]:
            return float(np.interp(u, [0.0, self.u[0]], [0.0, self.v[0]]))
        if u > self.u[-1]:
            slope = (self.v[-1] - self.v[-2]) / (self.u[-1] - self.u[-2])
            return float(self.v[-1] + slope * (u - self.u[-1]))
        return float(np.interp(u, self.u, self.v))

    def command(self, v_des):
        """Command [m/s] that makes the car settle at the speed v_des [m/s]."""
        v_des = float(v_des)
        if v_des <= 0.0:
            return v_des
        if v_des <= self.v[0]:
            return float(np.interp(v_des, [0.0, self.v[0]], [0.0, self.u[0]]))
        if v_des > self.v[-1]:
            slope = (self.u[-1] - self.u[-2]) / (self.v[-1] - self.v[-2])
            return float(self.u[-1] + slope * (v_des - self.v[-1]))
        return float(np.interp(v_des, self.v, self.u))

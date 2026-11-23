"""Longitudinal actuation model of the SVEA: dead time + first-order lag.

Identified on the real car with step_test.py and analysis/step_fit.py
(svea7, 2026-11-09, see team3_docs/step_identification):

    v_target(t) = u(t - theta)                       speed command, delayed
    dv/dt       = clip((v_target - v) / tau, -a_dec, a_acc)

theta is longer when the car starts from standstill (theta_still) than when it
is already moving (theta). The same model also stands for the reaction time of
a human driver, so it is what makes ghost jams appear in simulation.

The delay buffer never goes back in time: when the car stops and theta grows
from `theta` to `theta_still`, the command already applied stays applied (an
older command is not replayed).

No ROS here, so the model can be tested and reused offline (MPC, analysis).
"""
from collections import deque

__all__ = ['SpeedActuator', 'IDENTIFIED']

# values of the real car (step_fit.py medians, team3_docs/idm_tuning/idm_tuning.json)
IDENTIFIED = dict(
    theta=0.18,        # [s] dead time while moving
    theta_still=0.36,  # [s] dead time when starting from standstill
    tau=0.33,          # [s] time constant of the speed response
    a_acc=2.0,         # [m/s^2] acceleration limit (not reached in the steps: upper bound of the sim)
    a_dec=1.3,         # [m/s^2] braking limit
)


class SpeedActuator:
    """Dead time + first-order lag + acceleration limits on the speed command.

    Args:
        theta:       dead time while moving [s]
        theta_still: dead time from standstill [s]; None = same as theta
        tau:         time constant [s]
        a_acc:       maximum acceleration [m/s^2]
        a_dec:       maximum deceleration [m/s^2] (positive number)
        v_still:     below this speed [m/s] the car counts as standing still
    """

    def __init__(self, theta=0.0, theta_still=None, tau=0.1,
                 a_acc=2.0, a_dec=2.0, v_still=0.05):
        assert theta >= 0.0 and tau > 0.0 and a_acc > 0.0 and a_dec > 0.0
        self.theta = float(theta)
        self.theta_still = float(theta if theta_still is None else theta_still)
        assert self.theta_still >= 0.0
        self.tau = float(tau)
        self.a_acc = float(a_acc)
        self.a_dec = float(a_dec)
        self.v_still = float(v_still)

        self._buf = deque()     # (t, command), oldest first
        self._t_applied = None  # time of the command currently applied
        self._u_applied = 0.0
        self.v_target = 0.0     # delayed command seen by the lag [m/s]

    def delayed_command(self, t, u, v):
        """Push the command u received at time t, return the delayed one.

        v is the current speed of the car (it selects the dead time).
        Call once per simulation step with increasing t.
        """
        self._buf.append((t, float(u)))
        theta = self.theta_still if abs(v) < self.v_still else self.theta
        t_read = t - theta
        if self._t_applied is not None:
            t_read = max(t_read, self._t_applied)   # never back in time

        # apply every command whose time has come; drop the ones before it
        while self._buf and self._buf[0][0] <= t_read + 1e-9:
            self._t_applied, self._u_applied = self._buf.popleft()
        if self._t_applied is not None:
            self._t_applied = max(self._t_applied, t_read)
        self.v_target = self._u_applied
        return self._u_applied

    def acceleration(self, v):
        """Acceleration [m/s^2] of the first-order lag towards v_target."""
        a = (self.v_target - v) / self.tau
        return min(max(a, -self.a_dec), self.a_acc)

    def step(self, t, u, v):
        """Delayed command + lag in one call: returns the acceleration."""
        self.delayed_command(t, u, v)
        return self.acceleration(v)

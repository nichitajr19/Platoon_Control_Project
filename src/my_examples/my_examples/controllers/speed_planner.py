import math


class SpeedPlanner:
    """Decide la velocità da richiedere in base al semaforo e alla distanza dalla linea di stop."""

    YELLOW_TIME = 2.0   # [s] yellow phase duration, must match traffic_light.py

    def __init__(self, v_max=1.2, a_acc=1.0, a_dec=1.0, margin=0.5, t_safety=0.3, dt=0.1):
        self.v_max = v_max      # [m/s] limite di velocità
        self.a_acc = a_acc      # [m/s^2] accelerazione massima concessa
        self.a_dec = a_dec      # [m/s^2] decelerazione di progetto per frenare
        self.margin = margin    # [m] ci si ferma questa distanza PRIMA della linea
        self.t_safety = t_safety  # [s] extra time added to the estimated time to reach the line
        self.dt = dt            # [s] periodo del ciclo di controllo
        self.v_cmd = None       # ultima velocità richiesta (serve al limitatore)

    def time_to_line(self, v, d):
        """Time [s] to cover d meters starting at speed v, accelerating at a_acc up to v_max."""
        v = min(max(v, 0.0), self.v_max)
        d_acc = (self.v_max ** 2 - v ** 2) / (2 * self.a_acc)   # distance needed to reach v_max
        if d <= d_acc:                                          # we never reach v_max
            return (-v + math.sqrt(v * v + 2 * self.a_acc * d)) / self.a_acc
        return (self.v_max - v) / self.a_acc + (d - d_acc) / self.v_max

    def must_stop(self, v, d, light_state, time_left):
        """True if the light obliges us to stop in front of the stop line."""
        if light_state in ('Rd', 'YG', None):     # None = unknown light: treated as red
            return True
        t_line = self.time_to_line(v, d) + self.t_safety
        if light_state == 'Gr':                   # crossing during the following yellow is allowed
            return t_line > time_left + self.YELLOW_TIME
        return t_line > time_left                 # 'YR': we must cross before it turns red

    def light_target(self, v, d, light_state, time_left):
        """Speed allowed by ONE traffic light [m/s]."""
        if self.must_stop(v, d, light_state, time_left):
            # braking curve: fastest speed from which we can still stop within d - margin
            return min(self.v_max, math.sqrt(2 * self.a_dec * max(d - self.margin, 0.0)))
        return self.v_max

    def target(self, v, lights):
        """Speed to request [m/s].

        v: current speed [m/s]
        lights: list of (d, light_state, time_left), one per traffic light
        """
        if self.v_cmd is None:                    # first call: start from the real speed
            self.v_cmd = v

        # the most restrictive light wins
        v_target = min((self.light_target(v, d, s, tl) for d, s, tl in lights), default=self.v_max)

        # rate limiter: v_cmd changes at most a*dt per control cycle
        step_up = self.a_acc * self.dt
        step_down = self.a_dec * self.dt
        self.v_cmd += max(-step_down, min(step_up, v_target - self.v_cmd))
        return self.v_cmd



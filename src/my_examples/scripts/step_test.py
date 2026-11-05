#! /usr/bin/env python3
"""Open-loop speed step test of the SVEA actuation chain.

Sequence, repeated `cycles` times: rest (v = 0) -> step up to v_step -> step down to 0.
The steering command is kept constant. Record a rosbag while it runs.
"""
from svea_core import rosonic as rx
from svea_core.interfaces import ActuationInterface


class step_test(rx.Node):

    v_step = rx.Parameter(0.5)     # [m/s] speed command during the step
    t_rest = rx.Parameter(3.0)     # [s] standstill before each step and after the last one
    t_hold = rx.Parameter(2.5)     # [s] time spent at v_step
    cycles = rx.Parameter(2)       # number of up/down repetitions
    steering = rx.Parameter(0.0)   # [rad] constant steering command (trim if the car drifts)

    actuation = ActuationInterface()

    def on_startup(self):
        self.actuation.enable_difflock()          # same configuration as the path follower

        # schedule as (end_time, speed) segments
        self.segments = []
        t = 0.0
        for _ in range(int(self.cycles)):
            t += self.t_rest
            self.segments.append((t, 0.0))
            t += self.t_hold
            self.segments.append((t, float(self.v_step)))
        t += self.t_rest
        self.segments.append((t, 0.0))

        self.t0 = None            # start time, set at the first tick [s]
        self.k_prev = -1          # segment active at the previous tick
        self.create_timer(0.05, self.loop)

    def loop(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0

        # active segment (index == len(segments) means finished)
        k, v = len(self.segments), 0.0
        for i, (t_end, speed) in enumerate(self.segments):
            if t < t_end:
                k, v = i, speed
                break

        if k != self.k_prev:
            self.get_logger().info(f"t={t:5.2f} s  segment {k}: command {v:.2f} m/s")
            self.k_prev = k
            if k == len(self.segments):
                self.get_logger().info("finished: stop the bag with Ctrl+C")

        self.actuation.send_control(float(self.steering), v)


if __name__ == '__main__':
    step_test.main()

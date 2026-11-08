#! /usr/bin/env python3
"""Open-loop speed step test of the SVEA actuation chain.

The speed command follows a fixed schedule of (speed, duration) segments chosen
with the `program` parameter. Record a rosbag while it runs.

Programs (speeds are COMMANDS in m/s, the real car goes about 1.3-1.6 times faster):
    legacy       rest -> v_step -> rest, repeated `cycles` times (original test)
    small_steps  small steps while moving: 0.3 0.5 0.7 0.5 0.3 0.6 0.4, 3 s each
    low_map      0.1 ... 0.5 from standstill: dead zone and gain at low speed
    brake        0.7 -> 0 and 0.7 -> negative: maximum deceleration
    custom       `levels`, each held `t_hold` s

Every program starts and ends with `t_rest` s at zero and is repeated `cycles` times.

Steering: constant (`steering`), or pure pursuit on the path `points` when
`follow_path` is true. Long programs (small_steps) need follow_path.

Published topics (relative to the namespace):
    step/v_cmd    commanded speed [m/s] (Float32), what this node asks
    step/v_meas   speed from localization [m/s] (Float32), for live plots
    step/segment  index of the active segment (Int32), -1 before the start
"""
import numpy as np
from std_msgs.msg import Empty, Float32, Int32

from svea_core import rosonic as rx
from svea_core.interfaces import ActuationInterface, LocalizationInterface, ShowPath
from my_examples.controllers.pure_pursuit import PurePursuitController
from my_examples.path_utils import fillet_path


PROGRAMS = {
    'small_steps': [(0.3, 3.0), (0.5, 3.0), (0.7, 3.0), (0.5, 3.0), (0.3, 3.0), (0.6, 3.0), (0.4, 3.0)],
    'low_map': [(0.1, 4.0), (0.0, 3.0), (0.2, 4.0), (0.0, 3.0), (0.3, 4.0), (0.0, 3.0),
                (0.4, 4.0), (0.0, 3.0), (0.5, 4.0)],
    'brake': [(0.7, 4.0), (0.0, 4.0), (0.7, 4.0), (-0.3, 1.0), (0.0, 3.0)],
}


class step_test(rx.Node):

    program = rx.Parameter('legacy')   # legacy | small_steps | low_map | brake | custom
    v_step = rx.Parameter(0.5)         # [m/s] step size of the legacy program
    levels = rx.Parameter([0.3, 0.5, 0.3])  # [m/s] speeds of the custom program
    t_rest = rx.Parameter(3.0)         # [s] standstill at the start, at the end and between cycles
    t_hold = rx.Parameter(2.5)         # [s] time spent on each level (legacy and custom)
    cycles = rx.Parameter(2)           # number of repetitions of the program
    steering = rx.Parameter(0.0)       # [rad] constant steering command (follow_path = false)
    follow_path = rx.Parameter(True)   # steer with pure pursuit along `points`
    points = rx.Parameter([-2.3, -7.1, 10.5, 11.7, 5.7, 15.0, -7.3, -4.3])  # floor2 path [x1, y1, ...]
    fillet_radius = rx.Parameter(1.5)  # [m] same as static_path_follower
    max_cmd = rx.Parameter(0.9)        # [m/s] commands above this are clipped (safety)
    allow_negative = rx.Parameter(False)  # false: negative commands become 0 (brake program)
    wait_for_go = rx.Parameter(True)   # start the schedule only after a message on /go

    actuation = ActuationInterface()
    localizer = LocalizationInterface()
    path = ShowPath()             # Foxglove: past_path (driven) and path_plan (path to follow)

    def on_startup(self):
        self.actuation.enable_difflock()          # same configuration as the path follower

        self.segments = self.build_schedule()     # list of (end_time, speed)
        total = self.segments[-1][0]
        self.get_logger().info(f"program={self.program} cycles={self.cycles} "
                               f"segments={len(self.segments)} duration={total:.1f} s")
        for k, (t_end, v) in enumerate(self.segments):
            self.get_logger().info(f"  segment {k:2d}: {v:+.2f} m/s until t={t_end:5.1f} s")

        if self.follow_path:
            ref = fillet_path(np.array(self.points).reshape(-1, 2).tolist(), self.fillet_radius)
            loop2 = np.vstack([ref, ref])         # two laps, as in static_path_follower
            self.pp = PurePursuitController()
            self.pp.traj_x = loop2[:, 0].tolist()
            self.pp.traj_y = loop2[:, 1].tolist()
            # path_plan is published once per second, like static_path_follower
            self.create_timer(1.0, lambda: self.path.publish_path(self.pp.traj_x, self.pp.traj_y))

        self.v_cmd_pub = self.create_publisher(Float32, 'step/v_cmd', 10)
        self.v_meas_pub = self.create_publisher(Float32, 'step/v_meas', 10)
        self.seg_pub = self.create_publisher(Int32, 'step/segment', 10)

        self.started = not self.wait_for_go
        if self.wait_for_go:
            self.create_subscription(Empty, '/go', self.on_go, 10)
            self.get_logger().info("waiting for /go")

        self.t0 = None            # start time, set at the first tick after the start [s]
        self.k_prev = -1          # segment active at the previous tick
        self.create_timer(0.05, self.loop)

    def build_schedule(self):
        """Return the schedule as a list of (end_time, speed), times from the start [s]."""
        if self.program == 'legacy':
            body = [(0.0, self.t_rest), (float(self.v_step), self.t_hold)]
        elif self.program == 'custom':
            body = [(float(v), self.t_hold) for v in self.levels]
        elif self.program in PROGRAMS:
            body = PROGRAMS[self.program]
        else:
            raise ValueError(f"unknown program '{self.program}', "
                             f"use legacy, custom or one of {list(PROGRAMS)}")

        if self.program != 'legacy':              # legacy already starts each cycle at rest
            body = [(0.0, self.t_rest)] + list(body)
        pieces = body * int(self.cycles) + [(0.0, self.t_rest)]

        segments, t = [], 0.0
        for v, dt in pieces:
            v = min(v, self.max_cmd)
            if v < 0 and not self.allow_negative:
                v = 0.0
            t += dt
            segments.append((t, v))
        return segments

    def on_go(self, msg):
        if not self.started:
            self.started = True
            self.get_logger().info("GO")

    def loop(self):
        state = self.localizer.get_state()        # x, y, yaw, v
        self.v_meas_pub.publish(Float32(data=float(state[3])))

        if not self.started:
            self.seg_pub.publish(Int32(data=-1))
            self.actuation.send_control(self.steer(state), 0.0)
            return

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

        if self.follow_path and self.pp.is_finished:  # end of the two laps: stop
            v = 0.0

        if k != self.k_prev:
            self.get_logger().info(f"t={t:5.2f} s  segment {k}: command {v:+.2f} m/s")
            self.k_prev = k
            if k == len(self.segments):
                self.get_logger().info("finished: stop the bag with Ctrl+C")

        self.v_cmd_pub.publish(Float32(data=float(v)))
        self.seg_pub.publish(Int32(data=k))
        self.actuation.send_control(self.steer(state), v)

    def steer(self, state):
        """Steering command [rad]: pure pursuit on the path, or the constant one."""
        if self.follow_path:
            return self.pp.compute_steering(state)
        return float(self.steering)


if __name__ == '__main__':
    step_test.main()

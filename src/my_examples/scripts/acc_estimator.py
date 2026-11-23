#! /usr/bin/env python3
"""Estimate the vehicle acceleration from the measured speed.

Subscribes to <vehicle>/odometry/local and publishes:
  <vehicle>/estimated_acc    [m/s^2]  low-pass filtered derivative of the speed
  <vehicle>/filtered_speed   [m/s]    low-pass filtered speed (for plots)

Topic names are relative, so the node works for any vehicle namespace
(svea_a in simulation, self on the real car).
"""
import math

from nav_msgs.msg import Odometry
from std_msgs.msg import Float32

from svea_core import rosonic as rx


class acc_estimator(rx.Node):

    cutoff_hz = rx.Parameter(1.0)    # [Hz] cutoff of the first-order low-pass filter
    min_dt = rx.Parameter(0.005)     # [s] samples closer than this are skipped (duplicate stamps)
    max_dt = rx.Parameter(0.5)       # [s] after a longer gap the filter is restarted

    acc_pub = rx.Publisher(Float32, 'estimated_acc')
    speed_pub = rx.Publisher(Float32, 'filtered_speed')

    def on_startup(self):
        self.t_prev = None       # time of the previous accepted sample [s]
        self.v_prev = 0.0        # speed of the previous accepted sample [m/s]
        self.acc_f = 0.0         # filtered acceleration [m/s^2]
        self.v_f = 0.0           # filtered speed [m/s]

    @rx.Subscriber(Odometry, 'odometry/local')
    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v = msg.twist.twist.linear.x

        # first sample, or the stream was interrupted: restart the filter
        if self.t_prev is None or t - self.t_prev > self.max_dt:
            self.t_prev, self.v_prev, self.v_f, self.acc_f = t, v, v, 0.0
            return

        dt = t - self.t_prev
        if dt < self.min_dt:     # duplicate or out-of-order stamp: dividing by dt would blow up
            return

        # raw derivative: very noisy, so it is filtered below
        acc_raw = (v - self.v_prev) / dt

        # first-order low-pass with the real dt: y += alpha * (x - y)
        tau = 1.0 / (2.0 * math.pi * self.cutoff_hz)
        alpha = dt / (tau + dt)
        self.acc_f += alpha * (acc_raw - self.acc_f)
        self.v_f += alpha * (v - self.v_f)

        self.t_prev, self.v_prev = t, v

        self.acc_pub.publish(Float32(data=float(self.acc_f)))
        self.speed_pub.publish(Float32(data=float(self.v_f)))


    def run(self):
        """Spin with rclpy's EventsExecutor (much less CPU per message: matters with
        5-7 simulated cars on one PC); the default executor if it is not available."""
        try:
            from rclpy.experimental import EventsExecutor
        except ImportError:
            return super().run()
        ex = EventsExecutor()
        ex.add_node(self)
        ex.spin()


if __name__ == '__main__':
    acc_estimator.main()


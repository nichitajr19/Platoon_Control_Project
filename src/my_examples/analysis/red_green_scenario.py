#!/usr/bin/env python3
"""Wait for a fresh red, send repeated GO signals, and stop after all cars clear A.

Run from a ROS 2 environment after launching floor2 with wait_for_go:=true,
start_at_light:=true, and only light_a active. The script publishes scenario
events to /scenario/event for the accompanying bag plotter.
"""
import argparse
import math
import string
import time

import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, Float32, String


PATH = [(-2.3, -7.1), (10.5, 11.7), (5.7, 15.0), (-7.3, -4.3)]
LIGHT_A = (1.97, -0.83)
CAR_LENGTH = 0.586


def project(x, y):
    """Return the closest point's progress on the closed polygon."""
    best_distance = math.inf
    best_progress = 0.0
    progress = 0.0
    for i, a in enumerate(PATH):
        b = PATH[(i + 1) % len(PATH)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        u = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / (length * length)))
        distance = math.hypot(x - (a[0] + u * dx), y - (a[1] + u * dy))
        if distance < best_distance:
            best_distance = distance
            best_progress = progress + u * length
        progress += length
    return best_progress


def path_length():
    return sum(math.dist(PATH[i], PATH[(i + 1) % len(PATH)]) for i in range(len(PATH)))


def vehicle_names(count):
    return [f"svea_{letter}" if i < 26 else f"svea_{i}"
            for i, letter in enumerate(string.ascii_lowercase[:count])]


class RedGreenScenario:
    def __init__(self, names, leader, leader_cap):
        self.node = rclpy.create_node("red_green_scenario")
        self.names = names
        self.leader = leader
        self.odometry = {}
        self.latest_state = None
        self.state_received = 0.0
        self.time_left = None
        self.time_received = 0.0
        self.progress = {}
        self.previous_raw = {}
        self.offset = {}
        self.crossed_at = {}
        self.go_pub = self.node.create_publisher(Empty, "/go", 10)
        self.cap_pub = self.node.create_publisher(Float32, f"/{leader}/set_speed", 10)
        self.event_pub = self.node.create_publisher(String, "/scenario/event", 10)
        self.node.create_subscription(String, "/light_a/state", self.on_state, 10)
        self.node.create_subscription(Float32, "/light_a/time_left", self.on_time_left, 10)
        for name in names:
            self.node.create_subscription(Odometry, f"/{name}/odometry/local",
                                          lambda msg, car=name: self.on_odometry(car, msg), 10)
        self.leader_cap = float(leader_cap)

    def on_state(self, msg):
        self.latest_state = msg.data
        self.state_received = time.monotonic()

    def on_time_left(self, msg):
        self.time_left = float(msg.data)
        self.time_received = time.monotonic()

    def on_odometry(self, name, msg):
        p = msg.pose.pose.position
        self.odometry[name] = (float(p.x), float(p.y),
                               float(msg.twist.twist.linear.x), time.monotonic())

    def event(self, value):
        self.event_pub.publish(String(data=value))
        rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.get_logger().info(f"scenario event: {value}")

    def spin_until_ready(self, timeout, min_red_left):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            now = time.monotonic()
            have_cars = all(name in self.odometry for name in self.names)
            have_listeners = (self.go_pub.get_subscription_count() >= len(self.names) and
                              self.cap_pub.get_subscription_count() > 0)
            fresh_light = (self.latest_state is not None and self.time_left is not None and
                           now - self.state_received < 0.5 and now - self.time_received < 0.5)
            fresh_red = (fresh_light and self.latest_state == "Rd" and
                         self.time_left >= min_red_left)
            if have_cars and have_listeners and fresh_red:
                return
        missing = [name for name in self.names if name not in self.odometry]
        raise TimeoutError("scenario did not become ready; "
                           f"missing odometry={missing}, /go listeners="
                           f"{self.go_pub.get_subscription_count()}/{len(self.names)}, "
                           f"light={self.latest_state!r}, time_left={self.time_left}")

    def initialize_progress(self):
        perimeter = path_length()
        previous_initial = None
        for name in self.names:
            x, y, _, _ = self.odometry[name]
            raw = project(x, y)
            aligned = raw
            if previous_initial is not None:
                while aligned >= previous_initial - 1e-6:
                    aligned -= perimeter
            self.offset[name] = aligned - raw
            self.previous_raw[name] = raw
            self.progress[name] = aligned
            previous_initial = aligned

    def update_progress(self):
        perimeter = path_length()
        stop_s = project(*LIGHT_A)
        clear_line = stop_s + CAR_LENGTH / 2.0
        for name in self.names:
            x, y, _, _ = self.odometry[name]
            raw = project(x, y)
            if raw < self.previous_raw[name] - perimeter / 2:
                self.offset[name] += perimeter
            self.previous_raw[name] = raw
            self.progress[name] = raw + self.offset[name]
            if name not in self.crossed_at and self.progress[name] >= clear_line:
                self.crossed_at[name] = time.monotonic()
                self.node.get_logger().info(f"{name} cleared light_a at {self.progress[name]:.2f} m")

    def run(self, min_red_left, phase_timeout, run_timeout, go_repeat, go_duration):
        self.node.get_logger().info("waiting for all odometry, GO listeners, and a fresh red phase")
        self.spin_until_ready(phase_timeout, min_red_left)
        self.initialize_progress()
        self.cap_pub.publish(Float32(data=self.leader_cap))
        self.node.get_logger().info(f"leader speed capped at {self.leader_cap:.2f} m/s")

        self.event("go")
        start = time.monotonic()
        next_go = start
        go_until = start + go_duration
        green_logged = False
        next_progress_log = start
        next_cap = start + 1.0
        while rclpy.ok() and time.monotonic() - start < run_timeout:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            now = time.monotonic()
            if now < go_until and now >= next_go:
                self.go_pub.publish(Empty())
                next_go = now + go_repeat
            if now < start + 4.0 and now >= next_cap:
                self.cap_pub.publish(Float32(data=self.leader_cap))
                next_cap = now + 1.0
            if not green_logged and self.latest_state == "Gr":
                self.event("green")
                green_logged = True
            self.update_progress()
            if len(self.crossed_at) == len(self.names):
                self.event("end")
                return 0
            if now >= next_progress_log:
                remaining = [name for name in self.names if name not in self.crossed_at]
                self.node.get_logger().info("still waiting for light_a crossing: " + ", ".join(remaining))
                next_progress_log = now + 10.0

        self.event("timeout")
        remaining = [name for name in self.names if name not in self.crossed_at]
        self.node.get_logger().error("timed out before all cars cleared light_a: " + ", ".join(remaining))
        return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cars", type=int, default=5)
    parser.add_argument("--leader", default="svea_a")
    parser.add_argument("--leader-cap", type=float, default=1.0)
    parser.add_argument("--red-min-left", type=float, default=17.0)
    parser.add_argument("--phase-timeout", type=float, default=90.0)
    parser.add_argument("--run-timeout", type=float, default=150.0)
    parser.add_argument("--go-repeat", type=float, default=0.5)
    parser.add_argument("--go-duration", type=float, default=8.0)
    args = parser.parse_args()
    if not 1 <= args.cars <= 26:
        parser.error("--cars must be from 1 through 26")
    if args.go_repeat <= 0 or args.go_duration < 0 or args.run_timeout <= 0:
        parser.error("GO repeat and run timeout must be positive; GO duration cannot be negative")

    rclpy.init()
    scenario = RedGreenScenario(vehicle_names(args.cars), args.leader, args.leader_cap)
    try:
        return scenario.run(args.red_min_left, args.phase_timeout, args.run_timeout,
                            args.go_repeat, args.go_duration)
    except TimeoutError as error:
        scenario.node.get_logger().error(str(error))
        scenario.event("timeout")
        return 1
    finally:
        scenario.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

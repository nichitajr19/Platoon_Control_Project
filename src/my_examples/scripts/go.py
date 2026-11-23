#! /usr/bin/env python3
"""Send the start signal: one std_msgs/Empty on /go.

    ros2 run my_examples go.py          # at least one listener
    ros2 run my_examples go.py 7        # N cars: wait until 7 nodes listen to /go

Waits (up to 15 s) until the expected number of nodes listens to /go, publishes
once and exits. With N cars, a publish after the first listener only reached the
cars already discovered: the others never started.
Every node waiting for /go starts (step_test, static_path_follower with wait_for_go).
"""
import sys
import time

import rclpy
from std_msgs.msg import Empty

TIMEOUT = 15.0  # [s] maximum wait for the subscribers


def main():
    rclpy.init()
    node = rclpy.create_node('go_sender')
    pub = node.create_publisher(Empty, '/go', 10)
    expected = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 1

    t0 = time.monotonic()
    while pub.get_subscription_count() < expected and time.monotonic() - t0 < TIMEOUT:
        rclpy.spin_once(node, timeout_sec=0.1)

    n = pub.get_subscription_count()
    if n < expected:
        node.get_logger().warn(f"only {n} of {expected} listeners on /go after {TIMEOUT:.0f} s")
    if n == 0:
        node.get_logger().error(f"nobody listens to /go after {TIMEOUT:.0f} s: is the node running?")
    else:
        pub.publish(Empty())
        rclpy.spin_once(node, timeout_sec=0.2)   # let the message go out before exiting
        node.get_logger().info(f"GO sent to {n} subscriber(s)")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

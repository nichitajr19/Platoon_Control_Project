#! /usr/bin/env python3
"""Send the start signal: one std_msgs/Empty on /go.

    ros2 run my_examples go.py

Waits (up to 5 s) until at least one node listens to /go, publishes once and exits.
Every node waiting for /go starts (step_test, static_path_follower with wait_for_go).
"""
import time

import rclpy
from std_msgs.msg import Empty

TIMEOUT = 5.0   # [s] maximum wait for a subscriber


def main():
    rclpy.init()
    node = rclpy.create_node('go_sender')
    pub = node.create_publisher(Empty, '/go', 10)

    t0 = time.monotonic()
    while pub.get_subscription_count() == 0 and time.monotonic() - t0 < TIMEOUT:
        rclpy.spin_once(node, timeout_sec=0.1)

    n = pub.get_subscription_count()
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

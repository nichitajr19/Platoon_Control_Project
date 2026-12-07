#! /usr/bin/env python3
"""Send the start signal to every car, on this machine and on the others (FleetMQ).

    ros2 run my_examples go_all.py                          # this machine + /team3/go_json
    ros2 run my_examples go_all.py 7 --topic /nichita/go_json
    ros2 run my_examples go_all.py --no-local               # only the other machines

1. Like go.py: waits (up to 15 s) for N listeners on /go (default 1, 0 = do not wait)
   and publishes one std_msgs/Empty on /go for the cars of this machine.
2. Publishes a JSON go, {"go_id", "stamp"}, on --topic for --repeat s every 0.1 s.
   FleetMQ carries that topic to the other machines, where go_relay.py (started by
   floor2.launch.py with remote_go_topics) publishes /go once per go_id.
   The topic must be in this machine's FleetMQ config (publish) and in the others'
   (subscribe), see team3_docs/lab_test_plan.md.

The machines start within the FleetMQ delay (tens of ms in the lab), not at the same instant.
"""
import argparse
import time

import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty, String

from my_examples.go_signal import make_go

TIMEOUT = 15.0  # [s] maximum wait for the local subscribers


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('n', nargs='?', type=int, default=1,
                    help='local listeners on /go to wait for (0 = do not wait)')
    ap.add_argument('--topic', default='/team3/go_json',
                    help='JSON go topic carried by FleetMQ to the other machines')
    ap.add_argument('--repeat', type=float, default=2.0, help='[s] send the JSON go this long')
    ap.add_argument('--no-local', action='store_true', help='do not publish /go here')
    args = ap.parse_args(remove_ros_args()[1:])

    rclpy.init()
    node = rclpy.create_node('go_all')
    log = node.get_logger()
    go_pub = node.create_publisher(Empty, '/go', 10)
    json_pub = node.create_publisher(String, args.topic, 10)

    # wait for the local listeners, as go.py does (the JSON sender needs none: FleetMQ
    # picks the topic up through the bridge, which may also be the only subscriber)
    t0 = time.monotonic()
    while (not args.no_local and go_pub.get_subscription_count() < args.n
           and time.monotonic() - t0 < TIMEOUT):
        rclpy.spin_once(node, timeout_sec=0.1)

    msg = String(data=make_go())
    if not args.no_local:
        n = go_pub.get_subscription_count()
        if n < args.n:
            log.warn(f"only {n} of {args.n} listeners on /go after {TIMEOUT:.0f} s")
        go_pub.publish(Empty())
        log.info(f"GO sent here to {n} subscriber(s)")
    if json_pub.get_subscription_count() == 0:
        log.warn(f"nobody listens to {args.topic}: is the FleetMQ bridge running with this topic?")

    t0 = time.monotonic()
    while time.monotonic() - t0 < args.repeat:
        json_pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.1)
    log.info(f"GO sent on {args.topic} for {args.repeat:.1f} s ({msg.data})")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

#! /usr/bin/env python3
"""Turn the JSON go of another machine (go_all.py, through FleetMQ) into /go here.

  in   <go_topics>   std_msgs/String   {"go_id", "stamp"}, repeated by the sender
  out  /go           std_msgs/Empty    once per new, recent go_id

Parameters:
  go_topics  JSON go topics of the other machines (list)
  max_age    [s] older go messages are ignored (transport delay + clock offset)

A go sent before this node started, or older than max_age, is ignored: FleetMQ can deliver
the last message again to a machine that connects later, and the car must not start on it.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String

from my_examples.go_signal import GoFilter


class GoRelay(Node):

    def __init__(self):
        super().__init__('go_relay')
        self.declare_parameter('go_topics', [''])
        self.declare_parameter('max_age', 3.0)
        topics = [t for t in self.get_parameter('go_topics').value if t]
        self.filter = GoFilter(max_age=float(self.get_parameter('max_age').value))
        self.pub = self.create_publisher(Empty, '/go', 10)
        for t in topics:
            self.create_subscription(String, t, lambda m, t=t: self.on_go(t, m), 10)
        self.get_logger().info(f"/go from the JSON go on {', '.join(topics) or 'no topic'}")

    def on_go(self, topic, msg):
        accept, reason = self.filter.check(msg.data)
        if accept:
            self.pub.publish(Empty())
            self.get_logger().info(f"GO from {topic} ({reason})")
        elif reason != 'repeated':
            self.get_logger().warn(f"go on {topic} ignored: {reason}")


def main(args=None):
    rclpy.init(args=args)
    node = GoRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

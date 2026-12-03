#! /usr/bin/env python3
"""Pack the V2V JSON of all the cars of this PC into one message, for FleetMQ.

The FleetMQ SDK publisher keeps only the LATEST message of a topic and sends it every 5 ms
(fleetmqsdk _Publisher: latest-value slot, 200 Hz tick, SNDHWM 1). With several cars on one
topic, two cars publishing within the same 5 ms overwrite each other: 10-80 % of the messages
of some cars were lost between two PCs. This node sends instead, every 1/rate s, ONE message
with all the states received since the previous one, as a JSON array:

  in_topic   std_msgs/String  one JSON object per message (v2v_gate.py of every local car)
  out_topic  std_msgs/String  JSON array of those objects (the topic FleetMQ carries)
  rate       [Hz]             default 50: one message every 20 ms, far from the SDK's 5 ms

v2v_receiver.py and v2v_markers.py accept both an object and an array.

Plain rclpy: run with `python3 v2v_batcher.py`.
"""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class V2VBatcher(Node):

    def __init__(self):
        super().__init__('v2v_batcher')
        self.declare_parameter('in_topic', '/team3/v2v/state_json_local')
        self.declare_parameter('out_topic', '/team3/v2v/state_json')
        self.declare_parameter('rate', 50.0)

        in_topic = self.get_parameter('in_topic').value
        self.pub = self.create_publisher(String, self.get_parameter('out_topic').value, 10)
        self.create_subscription(String, in_topic, self.on_json, 100)
        self.pending = []
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.on_timer)
        self.get_logger().info(f'{in_topic} -> {self.pub.topic_name} (batched)')

    def on_json(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.pending.extend(d if isinstance(d, list) else [d])

    def on_timer(self):
        if self.pending:
            batch, self.pending = self.pending, []
            self.pub.publish(String(data=json.dumps(batch)))


def main():
    rclpy.init()
    node = V2VBatcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

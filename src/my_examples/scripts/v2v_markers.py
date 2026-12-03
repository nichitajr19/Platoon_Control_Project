#! /usr/bin/env python3
"""Show every car that sends V2V JSON as a box + name in Foxglove / RViz.

Subscribes to one or more V2V JSON topics (std_msgs/String, the payload of v2v_gate.py) and
publishes a visualization_msgs/MarkerArray on `markers_topic`, one box and one label per
vehicle_id, in the `map` frame. Used to see the cars of another PC (their JSON arrives through
FleetMQ) next to the local ones: the local cars are drawn too, so all of them look the same.

  json_topics    list of JSON topics, e.g. ['/nichita/v2v/state_json', '/stefano/v2v/state_json']
  local_topic    JSON topic of this PC: its cars are blue, the others orange ('' = all blue)
  markers_topic  output, default /v2v/markers
  lifetime       [s] a car that stops sending disappears after this time

Plain rclpy: run with `python3 v2v_markers.py`.
"""
import json
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

CAR_LENGTH = 0.586   # [m] same as SVEA_LENGTH in floor2.launch.py
CAR_WIDTH = 0.28     # [m]
LOCAL_RGB = (0.15, 0.45, 0.95)
REMOTE_RGB = (1.0, 0.55, 0.1)


class V2VMarkers(Node):

    def __init__(self):
        super().__init__('v2v_markers')
        self.declare_parameter('json_topics', ['/team3/v2v/state_json'])
        self.declare_parameter('local_topic', '')
        self.declare_parameter('markers_topic', '/v2v/markers')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('lifetime', 1.0)

        topics = list(self.get_parameter('json_topics').value)
        self.local_topic = self.get_parameter('local_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.lifetime = Duration(seconds=float(self.get_parameter('lifetime').value)).to_msg()
        self.ids = {}   # vehicle_id -> marker id (stable, so each car keeps its markers)

        self.pub = self.create_publisher(MarkerArray, self.get_parameter('markers_topic').value, 10)
        for t in topics:
            self.create_subscription(String, t, lambda msg, t=t: self.on_json(msg, t), 10)
        self.get_logger().info(f'{", ".join(topics)} -> {self.pub.topic_name}')

    def on_json(self, msg, topic):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        for state in (d if isinstance(d, list) else [d]):   # array: several cars (v2v_batcher.py)
            self.on_state(state, topic)

    def on_state(self, d, topic):
        try:
            vid = str(d['vehicle_id'])
            x, y = float(d['position_x']), float(d['position_y'])
            yaw = float(d.get('yaw', 0.0))
            v = float(d.get('velocity', 0.0))
        except (TypeError, ValueError, KeyError, AttributeError):
            return
        if not all(math.isfinite(a) for a in (x, y, yaw, v)):
            return
        k = self.ids.setdefault(vid, len(self.ids))
        rgb = LOCAL_RGB if (not self.local_topic or topic == self.local_topic) else REMOTE_RGB
        stamp = self.get_clock().now().to_msg()

        box = Marker()
        box.header.frame_id = self.frame_id
        box.header.stamp = stamp
        box.ns, box.id, box.type, box.action = 'v2v_car', k, Marker.CUBE, Marker.ADD
        box.pose.position.x, box.pose.position.y, box.pose.position.z = x, y, 0.1
        box.pose.orientation.z = math.sin(0.5 * yaw)
        box.pose.orientation.w = math.cos(0.5 * yaw)
        box.scale.x, box.scale.y, box.scale.z = CAR_LENGTH, CAR_WIDTH, 0.2
        box.color.r, box.color.g, box.color.b = rgb
        box.color.a = 0.8
        box.lifetime = self.lifetime

        label = Marker()
        label.header = box.header
        label.ns, label.id, label.type, label.action = 'v2v_label', k, Marker.TEXT_VIEW_FACING, Marker.ADD
        label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, 0.5
        label.pose.orientation.w = 1.0
        label.scale.z = 0.25
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = f'{vid} {v:.2f} m/s'
        label.lifetime = self.lifetime

        self.pub.publish(MarkerArray(markers=[box, label]))


def main():
    rclpy.init()
    node = V2VMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

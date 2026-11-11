#! /usr/bin/env python3
"""V2V transmitter (leader side) with a switch to cut the communication.

Takes the leader's state and publishes it as the JSON payload agreed between the teams
(std_msgs/String, default topic /team3/v2v/state_json, 10 Hz):
  {"vehicle_id": "svea_b", "seq": 1234, "timestamp": 1794250347.512,
   "position_x": 3.21, "position_y": -4.05, "yaw": 0.92, "velocity": 0.62, "acceleration": -0.15}

  in_topic      nav_msgs/Odometry   leader odometry (map frame, base_link = rear axle)
  in_acc_topic  std_msgs/Float32    leader acceleration from acc_estimator
                                    ('' = not used, acceleration is then 0.0)

Simulation and real cars work the same way: this node publishes the JSON, the follower runs
v2v_receiver.py, which unpacks it into pose / velocity / acceleration for the IDM. On the real
cars the FleetMQ bridge carries the JSON topic between the vehicles.

The communication can be interrupted for `drop_duration` seconds:
  * on demand:   ros2 service call /v2v_gate/drop_comms std_srvs/srv/Trigger
  * scheduled:   auto_drop_at:=<s after start> (negative = disabled)

Plain rclpy: run with `python3 v2v_gate.py`.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger


class V2VGate(Node):

    def __init__(self):
        super().__init__('v2v_gate')
        self.declare_parameter('in_topic', '/svea_b/odometry/local')
        self.declare_parameter('in_acc_topic', '/svea_b/estimated_acc')   # '' = do not use acc
        self.declare_parameter('json_topic', '/team3/v2v/state_json')     # JSON agreed with the other teams
        self.declare_parameter('json_rate', 10.0)                         # [Hz] agreed with the other teams
        self.declare_parameter('vehicle_id', 'svea_b')                    # written in the JSON
        self.declare_parameter('drop_duration', 3.0)                      # [s] length of the interruption
        self.declare_parameter('auto_drop_at', -1.0)                      # [s] after start; <0 = disabled

        in_topic = self.get_parameter('in_topic').value
        in_acc = self.get_parameter('in_acc_topic').value
        json_topic = self.get_parameter('json_topic').value
        self.vehicle_id = self.get_parameter('vehicle_id').value

        self.json_pub = self.create_publisher(String, json_topic, 10)
        self.state_pub = self.create_publisher(Bool, '~/dropping', 10)
        self.create_subscription(Odometry, in_topic, self.on_odom, 10)
        if in_acc:
            self.create_subscription(Float32, in_acc, self.on_acc, 10)
        self.create_service(Trigger, '~/drop_comms', self.on_drop)

        self.last_odom = None      # latest odometry
        self.last_acc = 0.0        # latest acceleration
        self.seq = 0
        self.t_start = time.monotonic()
        self.drop_until = 0.0      # monotonic time until which nothing is sent
        self.auto_done = False
        self.create_timer(1.0 / float(self.get_parameter('json_rate').value), self.on_json_timer)           # JSON timer
        self.create_timer(0.1, self.on_timer)                                                           # interruption timer

        self.get_logger().info(f'{in_topic} (+ {in_acc or "no acc"}) -> {json_topic}')

    def dropping(self):
        return time.monotonic() < self.drop_until

    def on_odom(self, msg):
        self.last_odom = msg

    def on_acc(self, msg):
        self.last_acc = float(msg.data)

    def on_json_timer(self):
        if self.last_odom is None or self.dropping():
            return
        m = self.last_odom
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.seq += 1
        payload = {                                                                 # message construction
            'vehicle_id': self.vehicle_id,
            'seq': self.seq,
            'timestamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            'position_x': m.pose.pose.position.x,
            'position_y': m.pose.pose.position.y,
            'yaw': yaw,
            'velocity': m.twist.twist.linear.x,
            'acceleration': self.last_acc,
        }
        self.json_pub.publish(String(data=json.dumps(payload)))

    def start_drop(self):
        dur = float(self.get_parameter('drop_duration').value)
        self.drop_until = time.monotonic() + dur
        self.get_logger().warn(f'COMMS CUT for {dur:.1f} s')

    def on_drop(self, request, response):
        self.start_drop()
        response.success = True
        response.message = 'comms cut'
        return response

    def on_timer(self):
        t_auto = float(self.get_parameter('auto_drop_at').value)
        if t_auto >= 0.0 and not self.auto_done and time.monotonic() - self.t_start >= t_auto:
            self.auto_done = True
            self.start_drop()
        self.state_pub.publish(Bool(data=self.dropping()))


def main():
    rclpy.init()
    node = V2VGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#! /usr/bin/env python3
"""V2V receiver (follower side): JSON state of a leader -> pose / velocity / acceleration topics.

Reads the JSON payload agreed between the teams (std_msgs/String on /teamN/v2v/state_json),
one object per message, or an array of them (all the cars of a PC, v2v_batcher.py):
  {"vehicle_id": "svea4", "seq": 1234, "timestamp": 1794250347.512,
   "position_x": 3.21, "position_y": -4.05, "yaw": 0.92, "velocity": 0.62, "acceleration": -0.15}
and republishes it with the types the follower (IDM, v2v_link_monitor) already uses:
  json_topic  -> out_pose_topic  geometry_msgs/PoseStamped  (frame_id from `frame_id`)
              -> out_vel_topic   geometry_msgs/Twist        (linear.x = velocity)
              -> out_acc_topic   std_msgs/Float32

`leader_id`: with several cars on the same JSON topic, keep only the messages whose
vehicle_id is this one ('' = keep all, the original 2-car behaviour). The output topics
can be relative (e.g. leader/pose): they are then in the namespace of the follower.

Invalid messages (not JSON, missing field, NaN/inf) are rejected and nothing is published,
so the link monitor sees them as lost messages. Duplicated `seq` are dropped.

`max_age`: drop messages whose timestamp is older than this [s] (compared with the local
clock). Disabled by default (<= 0) because it is only reliable if the clocks of both cars
are synchronised; the link monitor uses the local receive time instead.

Plain rclpy: run with `python3 v2v_receiver.py`.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Float32, String

# REQUIRED = ('timestamp', 'position_x', 'position_y', 'yaw', 'velocity', 'acceleration')
REQUIRED = ('timestamp', 'position_x', 'position_y', 'velocity', 'acceleration')

def parse_states(text):
    """Return the state dicts of a JSON string: one object, or an array of objects (several
    cars in one message, v2v_batcher.py). Raise ValueError if the string is not valid JSON."""
    try:
        d = json.loads(text)
    except (TypeError, ValueError) as e:
        raise ValueError(f'not valid JSON ({e})')
    return d if isinstance(d, list) else [d]


def check_state(d):
    """Return the state dict d, or raise ValueError if it is not valid."""
    if not isinstance(d, dict):
        raise ValueError('JSON is not an object')
    for k in REQUIRED:
        if k not in d:
            raise ValueError(f'missing field "{k}"')
        v = d[k]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f'field "{k}" is not a finite number')
    return d


class V2VReceiver(Node):

    def __init__(self):
        super().__init__('v2v_receiver')
        self.declare_parameter('json_topic', '/team3/v2v/state_json')   # agreed with the other teams
        self.declare_parameter('out_pose_topic', '/svea_b/leader/pose')                     # MUST BE THE SAME OF IDM
        self.declare_parameter('out_vel_topic', '/svea_b/leader/velocity')                  # MUST BE THE SAME OF IDM
        self.declare_parameter('out_acc_topic', '/svea_b/leader/acc')                       # MUST BE THE SAME OF IDM
        self.declare_parameter('frame_id', 'map')                           # agreed with the other teams
        self.declare_parameter('max_age', -1.0)    # [s]; <= 0 disables the age check
        self.declare_parameter('leader_id', '')    # keep only this vehicle_id; '' = all
        # topic of the leader's JSON when it differs from json_topic (leader on another PC,
        # carried by FleetMQ); '' = json_topic. In v2v_stack.py json_topic is also the topic
        # the gate publishes on, so a remote leader needs this one.
        self.declare_parameter('leader_json_topic', '')

        # several topics, comma separated: the leader may be on any of the other machines
        topics = [t.strip() for t in
                  str(self.get_parameter('leader_json_topic').value or
                      self.get_parameter('json_topic').value).split(',') if t.strip()]
        json_topic = ', '.join(topics)
        out_pose = self.get_parameter('out_pose_topic').value
        out_vel = self.get_parameter('out_vel_topic').value
        out_acc = self.get_parameter('out_acc_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.max_age = float(self.get_parameter('max_age').value)
        self.leader_id = str(self.get_parameter('leader_id').value)

        self.pose_pub = self.create_publisher(PoseStamped, out_pose, 10)
        self.vel_pub = self.create_publisher(Twist, out_vel, 10)
        self.acc_pub = self.create_publisher(Float32, out_acc, 10)
        for t in topics:
            self.create_subscription(String, t, self.on_json, 10)

        self.last_vehicle = None
        self.last_seq = None

        self.get_logger().info(f'{json_topic} [{self.leader_id or "any vehicle"}] -> '
                               f'{self.pose_pub.topic_name}, {self.vel_pub.topic_name}, {self.acc_pub.topic_name}')

    def on_json(self, msg):
        try:
            states = parse_states(msg.data)
        except ValueError as e:
            self.get_logger().warn(f'message rejected: {e}', throttle_duration_sec=2.0)
            return
        for d in states:
            if self.leader_id and isinstance(d, dict) and d.get('vehicle_id') != self.leader_id:
                continue                                       # another car on the shared topic
            try:
                self.on_state(check_state(d))
            except ValueError as e:
                self.get_logger().warn(f'message rejected: {e}', throttle_duration_sec=2.0)

    def on_state(self, d):
        if self.leader_id and d.get('vehicle_id') != self.leader_id:
            return                                             # another car on the shared topic

        if self.max_age > 0.0 and time.time() - d['timestamp'] > self.max_age:
            self.get_logger().warn('message too old, dropped', throttle_duration_sec=2.0)
            return

        # lost / duplicated packets (seq and vehicle_id are optional)
        seq = d.get('seq')
        if isinstance(seq, int) and not isinstance(seq, bool):
            vehicle = d.get('vehicle_id')
            if vehicle != self.last_vehicle:
                self.last_vehicle, self.last_seq = vehicle, None
            if self.last_seq is not None:
                if seq == self.last_seq:
                    return                                     # duplicate
                if 1 < seq - self.last_seq < 100:
                    self.get_logger().warn(
                        f'{seq - self.last_seq - 1} message(s) lost', throttle_duration_sec=2.0)
            self.last_seq = seq

        ts = float(d['timestamp'])
        sec = int(math.floor(ts))

        pose = PoseStamped()
        pose.header.stamp.sec = sec
        pose.header.stamp.nanosec = int((ts - sec) * 1e9)
        pose.header.frame_id = self.frame_id
        pose.pose.position.x = float(d['position_x'])
        pose.pose.position.y = float(d['position_y'])
        # pose.pose.orientation.z = math.sin(0.5 * float(d['yaw']))
        # pose.pose.orientation.w = math.cos(0.5 * float(d['yaw']))
        self.pose_pub.publish(pose)

        vel = Twist()
        vel.linear.x = float(d['velocity'])
        self.vel_pub.publish(vel)

        self.acc_pub.publish(Float32(data=float(d['acceleration'])))


def main():
    rclpy.init()
    node = V2VReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

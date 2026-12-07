#! /usr/bin/env python3
"""V2V transmitter (leader side) with a switch to cut the communication.

Takes the leader's state and publishes it as the JSON payload agreed between the teams
(std_msgs/String, default topic /team3/v2v/state_json, 10 Hz):
  {"vehicle_id": "svea_b", "seq": 1234, "timestamp": 1794250347.512,
   "position_x": 3.21, "position_y": -4.05, "yaw": 0.92, "velocity": 0.62, "acceleration": -0.15}

  in_topic      nav_msgs/Odometry   leader odometry
  in_acc_topic  std_msgs/Float32    leader acceleration from acc_estimator
                                    ('' = not used, acceleration is then 0.0)
  cap_topic     std_msgs/Float32    set_speed cap of the car (idm/speed_cap of the follower,
                                    -1 = none). '' = not used. When set, the JSON has one more
                                    field, "speed_cap" (-1 = none, also when the topic is
                                    silent for 1 s), so a central MPC on another machine knows
                                    which car is disturbed

The position in the JSON is always in the shared `map` frame. If the odometry is already in
`map` (simulation) it is used as it is; otherwise (real car: `self/odom`) the pose is converted to
`map` with tf. If the conversion is not possible nothing is sent and a warning is logged.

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
from rclpy.duration import Duration
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  (lets Buffer.transform handle PoseStamped)


class V2VGate(Node):

    def __init__(self):
        super().__init__('v2v_gate')
        self.declare_parameter('in_topic', '/svea_b/odometry/local')
        self.declare_parameter('in_acc_topic', '/svea_b/estimated_acc')   # '' = do not use acc
        self.declare_parameter('json_topic', '/team3/v2v/state_json')     # JSON agreed with the other teams
        self.declare_parameter('json_rate', 10.0)                         # [Hz]
        self.declare_parameter('vehicle_id', 'svea_b')                    # written in the JSON
        self.declare_parameter('map_frame', 'map')                        # frame of the position in the JSON
        self.declare_parameter('drop_duration', 3.0)                      # [s] length of the interruption
        self.declare_parameter('auto_drop_at', -1.0)                      # [s] after start; <0 = disabled
        self.declare_parameter('cap_topic', '')                           # '' = no speed_cap field

        in_topic = self.get_parameter('in_topic').value
        in_acc = self.get_parameter('in_acc_topic').value
        json_topic = self.get_parameter('json_topic').value
        self.vehicle_id = self.get_parameter('vehicle_id').value
        self.map_frame = self.get_parameter('map_frame').value

        # tf only when the odometry is not already in map (real car). In simulation the
        # listener would receive the /tf of every car for nothing.
        self.tf_buffer = None
        self.tf_listener = None

        self.json_pub = self.create_publisher(String, json_topic, 10)
        self.state_pub = self.create_publisher(Bool, '~/dropping', 10)
        self.create_subscription(Odometry, in_topic, self.on_odom, 10)
        if in_acc:
            self.create_subscription(Float32, in_acc, self.on_acc, 10)
        cap_topic = self.get_parameter('cap_topic').value
        self.use_cap = bool(cap_topic)
        self.cap = (-1.0, 0.0)     # (latest cap, monotonic time it arrived)
        if cap_topic:
            self.create_subscription(Float32, cap_topic, self.on_cap, 10)
        self.create_service(Trigger, '~/drop_comms', self.on_drop)

        self.last_odom = None      # latest odometry
        self.last_acc = 0.0        # latest acceleration
        self.seq = 0
        self.t_start = time.monotonic()
        self.drop_until = 0.0      # monotonic time until which nothing is sent
        self.auto_done = False
        self.create_timer(1.0 / float(self.get_parameter('json_rate').value), self.on_json_timer)
        self.create_timer(0.1, self.on_timer)

        self.get_logger().info(f'{in_topic} (+ {in_acc or "no acc"}) -> {json_topic}, frame {self.map_frame}')

    def dropping(self):
        return time.monotonic() < self.drop_until

    def on_odom(self, msg):
        self.last_odom = msg

    def on_acc(self, msg):
        self.last_acc = float(msg.data)

    def on_cap(self, msg):
        self.cap = (float(msg.data), time.monotonic())

    def speed_cap(self):
        """Latest cap, -1 if none or older than 1 s."""
        cap, t = self.cap
        return cap if time.monotonic() - t < 1.0 and math.isfinite(cap) else -1.0

    def pose_in_map(self, odom):
        """Pose of the odometry message in the map frame, or None if it cannot be converted."""
        ps = PoseStamped()
        ps.header.frame_id = odom.header.frame_id
        ps.pose = odom.pose.pose
        if ps.header.frame_id == self.map_frame:
            return ps.pose
        if self.tf_buffer is None:
            self.tf_buffer = Buffer()
            # own thread: the listener is created inside a callback, and an executor that
            # is already spinning (EventsExecutor in v2v_stack.py) may not serve its /tf subs
            self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
            self.get_logger().info(f'odometry in {ps.header.frame_id}: converting to {self.map_frame} with tf')
        ps.header.stamp = Time().to_msg()        # stamp 0 = use the latest available transform
        try:
            return self.tf_buffer.transform(
                ps, self.map_frame, timeout=Duration(seconds=0.05)).pose
        except Exception as e:                   # tf2 raises several exception types
            self.get_logger().warn(
                f'cannot convert {ps.header.frame_id} -> {self.map_frame}, nothing sent: {e}',
                throttle_duration_sec=2.0)
            return None

    def on_json_timer(self):
        if self.last_odom is None or self.dropping():
            return
        m = self.last_odom
        pose = self.pose_in_map(m)
        if pose is None:
            return
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.seq += 1
        payload = {
            'vehicle_id': self.vehicle_id,
            'seq': self.seq,
            'timestamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            'position_x': pose.position.x,
            'position_y': pose.position.y,
            'yaw': yaw,
            'velocity': m.twist.twist.linear.x,
            'acceleration': self.last_acc,
        }
        if self.use_cap:
            payload['speed_cap'] = self.speed_cap()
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

#! /usr/bin/env python3
"""V2V transmitter (leader side) with a switch to cut the communication.

Relays the leader's state to fixed V2V topics:
  in_topic      (geometry_msgs/PoseStamped)  -> out_topic      (default /svea_b/leader/pose)
  in_topic      (geometry_msgs/Twist)  -> out_topic      (default /svea_b/leader/velocity)
  in_acc_topic  (std_msgs/Float32)   -> out_acc_topic  (default /svea_b/leader/acc)
                                        (acceleration from acc_estimator; set in_acc_topic:='' to disable)

On the real car, set the out_* topics to a name unique per team (e.g. /v2v/team3/odom):
the FleetMQ bridge uses the same topic name on both cars, and all teams share the account.

The relay can be interrupted for `drop_duration` seconds (both streams together):
  * on demand:   ros2 service call /v2v_gate/drop_comms std_srvs/srv/Trigger
  * scheduled:   auto_drop_at:=<s after start> (negative = disabled)

Works in simulation and on the real car. Plain rclpy: run with `python3 v2v_gate.py`.
"""
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger


class V2VGate(Node):

    def __init__(self):
        super().__init__('v2v_gate')
        self.declare_parameter('in_topic', '/svea_b/odometry/local')
        self.declare_parameter('out_pose_topic', '/svea_b/leader/pose')
        self.declare_parameter('out_vel_topic', '/svea_b/leader/velocity')
        self.declare_parameter('in_acc_topic', '/svea_b/estimated_acc')   # '' = do not relay acc
        self.declare_parameter('out_acc_topic', '/svea_b/leader/acc')
        self.declare_parameter('drop_duration', 3.0)   # [s] length of the interruption
        self.declare_parameter('auto_drop_at', -1.0)   # [s] after start; <0 = disabled

        in_topic = self.get_parameter('in_topic').value
        out_pose = self.get_parameter('out_pose_topic').value
        out_vel = self.get_parameter('out_vel_topic').value
        in_acc = self.get_parameter('in_acc_topic').value
        out_acc = self.get_parameter('out_acc_topic').value

        self.pose_pub = self.create_publisher(PoseStamped, out_pose, 10)
        self.vel_pub = self.create_publisher(Twist, out_vel, 10)
        self.create_subscription(Odometry, in_topic, self.on_odom, 10)

        self.acc_pub = None
        if in_acc:
            self.acc_pub = self.create_publisher(Float32, out_acc, 10)
            self.create_subscription(Float32, in_acc, self.on_acc, 10)

        self.state_pub = self.create_publisher(Bool, '~/dropping', 10)
        self.create_service(Trigger, '~/drop_comms', self.on_drop)

        self.t_start = time.monotonic()
        self.drop_until = 0.0      # monotonic time until which messages are dropped
        self.auto_done = False
        self.create_timer(0.1, self.on_timer)

        self.get_logger().info(f'relay {in_topic} -> {out_pose}, {out_vel}')
        if self.acc_pub is not None:
            self.get_logger().info(f'relay {in_acc} -> {out_acc}')

    def dropping(self):
        return time.monotonic() < self.drop_until

    def on_odom(self, msg):
        if not self.dropping():
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose = msg.pose.pose
            self.pose_pub.publish(pose)
            self.vel_pub.publish(msg.twist.twist)

    def on_acc(self, msg):
        if not self.dropping():
            self.acc_pub.publish(msg)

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

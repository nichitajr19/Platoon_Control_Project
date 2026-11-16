#! /usr/bin/env python3
"""V2V link monitor (to run on the follower).

Watches the leader odometry on the V2V topic and publishes:
  ~/link_ok     std_msgs/Bool     False when the link is considered lost
  ~/link_age    std_msgs/Float32  [s] time since the last message was RECEIVED
  ~/stamp_delay std_msgs/Float32  [s] receive time - header.stamp (only meaningful
                                  if the two clocks are synchronised, e.g. simulation)

The age is measured with the local receive time, not with the leader's stamp,
because the clocks of two cars are not guaranteed to be synchronised.

The follower (IDM) should use link_ok: when False, do not trust the last leader data
and fall back to LiDAR-only.

NOTE: `timeout` is a placeholder. Choose it after measuring latency/jitter of the link.
"""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Float32


class V2VLinkMonitor(Node):

    def __init__(self):
        super().__init__('v2v_link_monitor')
        self.declare_parameter('topic', '/svea_b/leader/pose')                                         # TOPIC'S NAME TO BE CHOSEN WITH YUHAO
        self.declare_parameter('timeout', 0.5)     # [s] PLACEHOLDER, tune from measurements        # after timeout s with no messages --> connection lost
        self.declare_parameter('recover_n', 3)     # consecutive messages to declare link back
        self.declare_parameter('rate', 10.0)       # [Hz] monitor update rate

        topic = self.get_parameter('topic').value
        self.timeout = float(self.get_parameter('timeout').value)
        self.recover_n = int(self.get_parameter('recover_n').value)

        self.ok_pub = self.create_publisher(Bool, '~/link_ok', 10)
        self.age_pub = self.create_publisher(Float32, '~/link_age', 10)
        self.delay_pub = self.create_publisher(Float32, '~/stamp_delay', 10)
        self.create_subscription(PoseStamped, topic, self.on_odom, 10)

        self.t_last = None         # monotonic receive time of the last message
        self.link_ok = False       # no message yet = no link
        self.streak = 0            # messages received since the link was lost
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.on_timer)

        self.get_logger().info(f'monitoring {topic}, timeout {self.timeout:.2f} s')

    def on_odom(self, msg):
        self.t_last = time.monotonic()          # local time when message received
        if not self.link_ok:            # when connection lost each new message increases strek
            self.streak += 1       # hysteresis: wait for several messages before trusting again

        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.delay_pub.publish(Float32(data=float(now - stamp)))

    def on_timer(self):
        age = float('inf') if self.t_last is None else time.monotonic() - self.t_last           # time past since last message

        if self.link_ok and age > self.timeout:         # connection lost
            self.link_ok = False
            self.streak = 0
            self.get_logger().warn(f'LINK LOST (no message for {age:.2f} s)')
        elif not self.link_ok and self.streak >= self.recover_n and age <= self.timeout:        # connection restored
            self.link_ok = True
            self.get_logger().info('link restored')

        self.ok_pub.publish(Bool(data=self.link_ok))
        # inf cannot be plotted: publish a large finite value while there is no message yet
        self.age_pub.publish(Float32(data=float(min(age, 999.0))))


def main():
    rclpy.init()
    node = V2VLinkMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

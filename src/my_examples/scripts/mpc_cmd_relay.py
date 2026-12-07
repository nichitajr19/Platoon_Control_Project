#! /usr/bin/env python3
"""Commands of the central MPC (another machine, FleetMQ) to this machine's cars.

  in   cmd_topic (/<machine>/mpc/cmd_json)  std_msgs/String   plans of this machine's cars,
                                                                one message per MPC step
  out  command topic of each car             std_msgs/Float32  /<car>/mpc/cmd, or the topic of
                                                                cmd_topic_map (real SVEA:
                                                                /self/mpc/cmd)

At `rate` (20 Hz) it publishes, for each car, the command of its last plan for now:
u[k], k = floor((now - arrival) / dt). A late or lost message is covered by the next
commands of the plan, up to plan length * dt (1 s with 10 commands). After that nothing is
published and the follower goes back to its IDM after its mpc_timeout (0.3 s).
Arrival time, not the sender's stamp: the clocks of the machines need not agree.

Parameters: cmd_topic, vehicles (cars of this machine), cmd_topic_map ['car:/topic'], rate.
"""
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

from my_examples.mpc_cmd import PlanFollower, cmd_topic, parse_topic_map


class MpcCmdRelay(Node):

    def __init__(self):
        super().__init__('mpc_cmd_relay')
        topic = self.declare_parameter('cmd_topic', '/team3/mpc/cmd_json').value
        self.vehicles = [v for v in self.declare_parameter('vehicles', ['']).value if v]
        tmap = parse_topic_map(self.declare_parameter('cmd_topic_map', ['']).value)
        rate = float(self.declare_parameter('rate', 20.0).value)
        assert self.vehicles, 'vehicles: the cars of this machine'
        self.plans = PlanFollower(self.vehicles)
        self.pubs = {v: self.create_publisher(Float32, cmd_topic(v, tmap), 10)
                     for v in self.vehicles}
        self.active = {v: False for v in self.vehicles}
        self.create_subscription(String, topic, self.on_plans, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'{topic} -> ' + ', '.join(f'{v}: {p.topic}' if hasattr(p, 'topic') else v
                                       for v, p in self.pubs.items()))

    def on_plans(self, msg):
        try:
            self.plans.update(msg.data, time.monotonic())
        except ValueError as e:
            self.get_logger().warn(f'bad MPC plan: {e}', throttle_duration_sec=2.0)

    def tick(self):
        now = time.monotonic()
        for v, pub in self.pubs.items():
            u = self.plans.command(v, now)
            if (u is not None) != self.active[v]:
                self.active[v] = u is not None
                self.get_logger().info(f'{v}: MPC commands' if u is not None else
                                       f'{v}: no MPC plan, the IDM drives')
            if u is not None:
                pub.publish(Float32(data=float(u)))


def main():
    rclpy.init()
    node = MpcCmdRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

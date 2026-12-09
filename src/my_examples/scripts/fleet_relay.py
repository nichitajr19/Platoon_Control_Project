#! /usr/bin/env python3
"""Apply the fleet state of experiment.py to this machine's cars and MPC.

  in   <fleet_topic>          std_msgs/String   full state, from the host (FleetMQ or local)
  out  /fleet/v_ref           std_msgs/Float32  target speed of every car (the followers)
       /<ns>/set_speed        std_msgs/Float32  cap of a local car, < 0 = none (set_speed.py)
       /mpc/enable            std_msgs/Bool     MPC on / off (the MPC node, if it runs here)
       /mpc/config            std_msgs/String   {"v_ref", "ss_mode", "ss_gamma", "controlled"}
       /scenario/event        std_msgs/String   name of the current phase (for the bags)

Parameters:
  fleet_topic  the host's fleet JSON topic, e.g. /yuhao/fleet_json
  cars         ['name:ns', ...] the cars of this machine (real SVEA: svea7:self)
  max_age      [s] older states are ignored (FleetMQ delivers the last message again)

Only what changed is published (my_examples/fleet_cmd.py, FleetApplier); a new run sets
everything again.
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, String

from my_examples.fleet_cmd import FleetApplier


class FleetRelay(Node):

    def __init__(self):
        super().__init__('fleet_relay')
        topic = self.declare_parameter('fleet_topic', '/team3/fleet_json').value
        cars = [c for c in self.declare_parameter('cars', ['']).value if c]
        local = dict(c.split(':', 1) if ':' in c else (c, c) for c in cars)
        self.app = FleetApplier(local, max_age=float(self.declare_parameter('max_age', 10.0).value))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.vref_pub = self.create_publisher(Float32, '/fleet/v_ref', latched)
        self.enable_pub = self.create_publisher(Bool, '/mpc/enable', 10)
        self.cfg_pub = self.create_publisher(String, '/mpc/config', latched)
        self.event_pub = self.create_publisher(String, '/scenario/event', 10)
        self.cap_pubs = {ns: self.create_publisher(Float32, f'/{ns}/set_speed', 10)
                         for ns in local.values()}
        self.create_subscription(String, topic, self.on_state, 10)
        self.get_logger().info(f'fleet state from {topic}; local cars '
                               + ', '.join(f'{c} (/{ns})' for c, ns in local.items()))

    def on_state(self, msg):
        for act in self.app.update(msg.data):
            kind = act[0]
            if kind == 'event':
                self.event_pub.publish(String(data=act[1]))
                self.get_logger().info(f'phase: {act[1]}')
            elif kind == 'v_ref':
                self.vref_pub.publish(Float32(data=act[1]))
                self.get_logger().info(f'target speed {act[1]:.2f} m/s')
            elif kind == 'cap':
                _, ns, v, car = act
                self.cap_pubs[ns].publish(Float32(data=v))
                self.get_logger().info(f'{car}: ' + ('cap removed' if v < 0 else f'capped at {v:.2f}'))
            elif kind == 'mpc_enable':
                for _ in range(3):           # /mpc/enable is volatile: repeat, as with -t 3
                    self.enable_pub.publish(Bool(data=act[1]))
                self.get_logger().info('MPC on' if act[1] else 'MPC off')
            elif kind == 'mpc_config':
                self.cfg_pub.publish(String(data=json.dumps(act[1])))
                self.get_logger().info(f'MPC config {act[1]}')


def main(args=None):
    rclpy.init(args=args)
    node = FleetRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#! /usr/bin/env python3
"""Apply the fleet state of experiment.py to this machine's cars and MPC.

  in   <fleet_topic>          std_msgs/String   full state, from the host (FleetMQ or local)
  out  /fleet/v_ref           std_msgs/Float32  target speed of every car (the followers)
       /<ns>/set_speed        std_msgs/Float32  cap of a local car, < 0 = none (set_speed.py)
       /mpc/enable            std_msgs/Bool     MPC on / off (the MPC node, if it runs here)
       /mpc/config            std_msgs/String   {"v_ref", "ss_mode", "ss_gamma", "controlled"}
       /scenario/event        std_msgs/String   name of the current phase (for the bags)
       /light_a/state         std_msgs/String   'Rd' / 'Gr' at 2 Hz, only with drive_light (the
                                                light on the ring, floor2 ring_light:=true)
       /light_a/marker        visualization_msgs/Marker   the light in Foxglove / RViz, as the
                                                traffic_light node (grey until a run starts)

Parameters:
  fleet_topic  the host's fleet JSON topic, e.g. /yuhao/fleet_json
  cars         ['name:ns', ...] the cars of this machine (real SVEA: svea7:self)
  max_age      [s] older states are ignored (FleetMQ delivers the last message again)
  drive_light  true: this relay is the light_a of this machine. Green until the schedule
               sets it (the followers start with red), published only after the first state.
  light_pos    [x, y] of light_a, for the marker

Only what changed is published (my_examples/fleet_cmd.py, FleetApplier); a new run sets
everything again.
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker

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
        self.light = None                    # 'Rd' / 'Gr' once a state arrived (drive_light)
        if self.declare_parameter('drive_light', False).value:
            self.light_pub = self.create_publisher(String, '/light_a/state', 10)
            self.marker_pub = self.create_publisher(Marker, '/light_a/marker', 1)
            self.light_pos = [float(v) for v in
                              self.declare_parameter('light_pos', [0.0, 0.0]).value]
            self.create_timer(0.5, self.publish_light)
        else:
            self.light_pub = None
        self.get_logger().info(f'fleet state from {topic}; local cars '
                               + ', '.join(f'{c} (/{ns})' for c, ns in local.items()))

    def publish_light(self):
        if self.light_pub is None:
            return
        if self.light is not None:
            self.light_pub.publish(String(data=self.light))
        m = Marker()                         # as el2425 traffic_light.py: sphere 0.5 m at z 1
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = *self.light_pos, 1.0
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.5
        m.color.r, m.color.g, m.color.b = {'Rd': (1.0, 0.0, 0.0), 'Gr': (0.0, 0.5, 0.0)}.get(
            self.light, (0.5, 0.5, 0.5))
        m.color.a = 1.0
        self.marker_pub.publish(m)

    def on_state(self, msg):
        acts = self.app.update(msg.data)
        if acts and self.light is None:
            self.light = 'Gr'                # a run started: green unless the schedule says red
        for act in acts:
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
            elif kind == 'light':
                self.light = 'Rd' if act[1] == 'red' else 'Gr'
                self.get_logger().info(f'light_a {act[1]}'
                                       + ('' if self.light_pub is not None else ' (not driven here)'))
        if acts:
            self.publish_light()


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

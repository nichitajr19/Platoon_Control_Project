#! /usr/bin/env python3
"""The V2V nodes of one car in ONE process: v2v_gate (+ v2v_receiver and v2v_link_monitor
when the car has a leader). Same nodes, names, topics and parameters as when they run
alone, but one DDS participant instead of three: with 5-7 simulated cars on one PC the
discovery traffic of ~70 participants eats the CPU.

    v2v_stack.py --ros-args -r __ns:=/svea_c -p vehicle_id:=svea_c -p leader_id:=svea_b ...

The parameters of the three nodes have different names (json_topic is the same for gate and
receiver), so they are passed together. leader_id '' = no leader: only the gate runs.
The node-name remap given by the launch file (-r __node:=...) is dropped: it would rename
all three nodes. Runs with rclpy's EventsExecutor when available (less CPU).
"""
import sys

import rclpy
from rclpy.executors import SingleThreadedExecutor
try:                                  # much less CPU per message than the default executor
    from rclpy.experimental import EventsExecutor
except ImportError:                   # older rclpy
    EventsExecutor = SingleThreadedExecutor

from v2v_gate import V2VGate
from v2v_receiver import V2VReceiver
from v2v_link_monitor import V2VLinkMonitor


def strip_node_remap(argv):
    out, skip = [], False
    for i, a in enumerate(argv):
        if skip:
            skip = False
            continue
        if a in ('-r', '--remap') and i + 1 < len(argv) and argv[i + 1].startswith('__node:='):
            skip = True
            continue
        out.append(a)
    return out


def main():
    rclpy.init(args=strip_node_remap(sys.argv))
    nodes = [V2VGate()]
    leader = nodes[0].declare_parameter('leader_id', '').value
    if leader:
        nodes += [V2VReceiver(), V2VLinkMonitor()]
    ex = EventsExecutor()
    for n in nodes:
        ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    for n in nodes:
        n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

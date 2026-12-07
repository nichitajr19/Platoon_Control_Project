#! /usr/bin/env python3
"""Age of the V2V JSON states of another machine, for the one-way latency.

    ros2 run my_examples v2v_age.py /stefano/v2v/state_json            # 60 s, all cars
    ros2 run my_examples v2v_age.py /svea7/v2v/state_json --duration 120 --vehicle svea7

For every state: age = (this machine's wall clock at arrival) - (its "timestamp", the sender's
odometry stamp). That is the one-way delay PLUS the clock offset between the two machines.
Run it on BOTH machines at the same time, each on the other's topic:

    A: age_A = L + offset      B: age_B = L - offset      ->   L = (median_A + median_B) / 2
                                                               offset = (median_A - median_B) / 2

At the end it prints median, 95th percentile and max of the age, the interval between
messages (max = longest interruption) and the messages lost (seq gaps). --csv FILE saves every
sample (arrival time, vehicle, seq, age).
"""
import argparse
import json
import time

import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


def summary(values):
    """(n, median, p95, max) of a list of numbers ('-' when empty)."""
    if not values:
        return 0, float('nan'), float('nan'), float('nan')
    v = sorted(values)
    pick = lambda q: v[min(len(v) - 1, int(round(q * (len(v) - 1))))]   # noqa: E731
    return len(v), pick(0.5), pick(0.95), v[-1]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('topic')
    ap.add_argument('--duration', type=float, default=60.0, help='[s]')
    ap.add_argument('--vehicle', default='', help='only this vehicle_id')
    ap.add_argument('--csv', default='', help='save the samples here')
    args = ap.parse_args(remove_ros_args()[1:])

    rclpy.init()
    node = rclpy.create_node('v2v_age')
    ages, intervals, samples = [], [], []
    last_rx, last_seq, lost = [None], {}, [0]

    def on_msg(msg):
        now = time.time()
        if last_rx[0] is not None:
            intervals.append(now - last_rx[0])
        last_rx[0] = now
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        for d in data if isinstance(data, list) else [data]:
            if not isinstance(d, dict) or 'timestamp' not in d:
                continue
            vid = str(d.get('vehicle_id', ''))
            if args.vehicle and vid != args.vehicle:
                continue
            age = now - float(d['timestamp'])
            ages.append(age)
            seq = d.get('seq')
            if isinstance(seq, int):
                if vid in last_seq and 1 < seq - last_seq[vid] < 1000:
                    lost[0] += seq - last_seq[vid] - 1
                last_seq[vid] = seq
            samples.append((now, vid, seq, age))

    node.create_subscription(String, args.topic, on_msg, 50)
    node.get_logger().info(f'{args.topic}: measuring for {args.duration:.0f} s ...')
    t_end = time.monotonic() + args.duration
    while rclpy.ok() and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)

    n, med, p95, mx = summary(ages)
    ni, imed, ip95, imx = summary(intervals)
    print(f'\n{args.topic}{" [" + args.vehicle + "]" if args.vehicle else ""}, '
          f'{args.duration:.0f} s on {time.strftime("%H:%M:%S")}')
    print(f'  states       {n}   lost (seq gaps) {lost[0]}'
          + (f' ({100 * lost[0] / (n + lost[0]):.1f} %)' if n else ''))
    print(f'  age [ms]     median {1e3 * med:.1f}   p95 {1e3 * p95:.1f}   max {1e3 * mx:.1f}'
          '   (= one-way delay + clock offset)')
    print(f'  interval [s] median {imed:.3f}   p95 {ip95:.3f}   max {imx:.3f}')
    if args.csv:
        with open(args.csv, 'w') as f:
            f.write('t_rx,vehicle_id,seq,age\n')
            for s in samples:
                f.write(f'{s[0]:.6f},{s[1]},{s[2]},{s[3]:.6f}\n')
        print(f'  samples in {args.csv}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

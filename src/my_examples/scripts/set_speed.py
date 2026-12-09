#! /usr/bin/env python3
"""Change the speed of one car at runtime (disturbance), then give it back.

    ros2 run my_examples set_speed.py svea_c 0.2        # svea_c to 0.2 m/s, until changed again
    ros2 run my_examples set_speed.py svea_c 0.2 3      # 0.2 m/s for 3 s, then back to normal
    ros2 run my_examples set_speed.py svea_c 0 2        # stop for 2 s, then restart
    ros2 run my_examples set_speed.py svea_c -1         # back to normal (target_velocity)
    ros2 run my_examples set_speed.py svea_c 0.2 3 30   # the same, but 30 s from now

Publishes std_msgs/Float32 on /<car>/set_speed, >= 0 = new speed [m/s], < 0 = back
to target_velocity:
  static_path_follower.py         the speed is a command (sim: the car settles at about command / 1.27)
  static_path_follower_yuhao.py   (follow:=true) the speed is a cap on the real speed of the car

The delay is for experiments: starting a ROS process makes a burst of DDS discovery
that delays the messages of all the cars for a moment. With a delay the node is
started (and discovered) long before the disturbance.
"""
import sys
import time

import rclpy
from std_msgs.msg import Float32

TIMEOUT = 15.0  # [s] maximum wait for the follower of the car (discovery: many nodes)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if len(args) < 2:
        print(__doc__)
        sys.exit(1)
    car, speed = args[0].strip('/'), float(args[1])
    duration = float(args[2]) if len(args) > 2 and float(args[2]) > 0 else None
    delay = float(args[3]) if len(args) > 3 else 0.0

    rclpy.init()
    node = rclpy.create_node('set_speed')
    pub = node.create_publisher(Float32, f'/{car}/set_speed', 10)
    t0 = time.monotonic()
    while pub.get_subscription_count() == 0 and time.monotonic() - t0 < TIMEOUT:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        node.get_logger().error(f"nobody listens to /{car}/set_speed: is {car} running?")
        sys.exit(1)

    def send(v):
        pub.publish(Float32(data=float(v)))
        rclpy.spin_once(node, timeout_sec=0.1)

    t_apply = t0 + delay
    while time.monotonic() < t_apply:
        rclpy.spin_once(node, timeout_sec=0.1)
    send(speed)
    node.get_logger().info(f"{car}: speed {'normal' if speed < 0 else f'{speed:.2f} m/s'}"
                           + (f" for {duration:.1f} s" if duration else ''))
    if duration:
        time.sleep(duration)
        send(-1.0)
        node.get_logger().info(f"{car}: back to normal")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

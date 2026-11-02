#!/usr/bin/env python3
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''))

t, x, y, v = [], [], [], []
frame = None
while reader.has_next():
    topic, data, stamp = reader.read_next()
    if topic == '/svea_a/odometry/local':
        m = deserialize_message(data, Odometry)
        frame = m.header.frame_id
        t.append(stamp * 1e-9)
        x.append(m.pose.pose.position.x)
        y.append(m.pose.pose.position.y)
        v.append(m.twist.twist.linear.x)

t, x, y, v = map(np.array, (t, x, y, v))
length = np.hypot(np.diff(x), np.diff(y)).sum()
print(f"frame_id: {frame}")
print(f"campioni: {len(t)}  durata: {t[-1]-t[0]:.1f} s")
print(f"velocita': media {v.mean():.2f}  max {v.max():.2f} m/s")
print(f"lunghezza percorso: {length:.1f} m")
print(f"x: [{x.min():.1f}, {x.max():.1f}]  y: [{y.min():.1f}, {y.max():.1f}]")

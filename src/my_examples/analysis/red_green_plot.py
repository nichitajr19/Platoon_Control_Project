#!/usr/bin/env python3
"""Plot the red-to-green run: every car's speed with light phases as background.

  python3 red_green_plot.py bags/red_green_idm_01 [--out speeds.png]

The MCAP should include /svea_*/odometry/local, /light_a/state, and
/scenario/event. The event topic is recorded by red_green_scenario.py.
"""
import argparse
import glob
import os
import re
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np


PATH = np.array([[-2.3, -7.1], [10.5, 11.7], [5.7, 15.0], [-7.3, -4.3], [-2.3, -7.1]])
LIGHT_A = (1.97, -0.83)
CAR_LENGTH = 0.586
PHASE_STYLE = {
    "Rd": ("#e34a4a", 0.17, "Red"),
    "YG": ("#f0c84b", 0.20, "Yellow (red to green)"),
    "Gr": ("#42ad64", 0.15, "Green"),
    "YR": ("#f0c84b", 0.20, "Yellow (green to red)"),
}


def project(x, y):
    best_distance, best_s = float("inf"), 0.0
    progress = 0.0
    for a, b in zip(PATH[:-1], PATH[1:]):
        delta = b - a
        length = float(np.linalg.norm(delta))
        u = float(np.clip(np.dot(np.array([x, y]) - a, delta) / (length * length), 0.0, 1.0))
        distance = float(np.linalg.norm(np.array([x, y]) - (a + u * delta)))
        if distance < best_distance:
            best_distance, best_s = distance, progress + u * length
        progress += length
    return best_s


def store_message(data, topic, stamp, msg):
    """Keep the three message streams used by this plot and crossing report."""
    if re.fullmatch(r"/svea_[^/]+/odometry/local", topic):
        position = msg.pose.pose.position
        data["speeds"][topic.split("/")[1]].append(
            (stamp, project(position.x, position.y), float(msg.twist.twist.linear.x)))
    elif topic == "/light_a/state":
        data["states"].append((stamp, msg.data))
    elif topic == "/scenario/event":
        data["events"].append((stamp, msg.data))
    elif topic == "/mpc/max_slack":
        data["slacks"].append((stamp, float(msg.data)))
    elif topic == "/mpc/status":
        data["mpc_status"].append((stamp, msg.data))


def read_rosbag2(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    data = {"speeds": defaultdict(list), "states": [], "events": [],
            "slacks": [], "mpc_status": []}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        if topic in types:
            msg = deserialize_message(raw, get_message(types[topic]))
            store_message(data, topic, stamp * 1e-9, msg)
    return data


def read_mcap(path):
    """Read an MCAP directly, including recordings missing ROS bag metadata/footer."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    files = sorted(glob.glob(os.path.join(path, "*.mcap"))) if os.path.isdir(path) else [path]
    if not files:
        raise RuntimeError(f"No .mcap files found in {path}")
    data = {"speeds": defaultdict(list), "states": [], "events": [],
            "slacks": [], "mpc_status": []}

    class SequentialStream:
        def __init__(self, stream):
            self.stream = stream

        def read(self, size=-1):
            return self.stream.read(size)

        def seekable(self):
            return False

    for filename in files:
        try:
            with open(filename, "rb") as stream:
                reader = make_reader(SequentialStream(stream),
                                     decoder_factories=[DecoderFactory()])
                for schema, channel, message, decoded in reader.iter_decoded_messages(
                        log_time_order=False):
                    store_message(data, channel.topic, message.log_time * 1e-9, decoded)
        except Exception as error:
            # A recording killed before rosbag2 closes it can lack its footer. The MCAP
            # stream reader still yields the complete records preceding the truncated tail.
            print(f"Warning: stopped at unreadable MCAP tail in {filename}: {error}")
    return data


def read_bag(path):
    try:
        data = read_rosbag2(path)
    except (ImportError, RuntimeError, OSError, ValueError) as error:
        print(f"ROS bag metadata/API unavailable ({error}); trying direct MCAP reading.")
        data = read_mcap(path)
    speeds = {name: np.asarray(rows, dtype=float)
              for name, rows in data["speeds"].items()}
    return (speeds, sorted(data["states"]), sorted(data["events"]),
            sorted(data["slacks"]), sorted(data["mpc_status"]))


def phase_spans(samples, start, end):
    """Expand sampled light states into intervals, starting with the known phase at GO."""
    if not samples:
        return []
    state = next((value for stamp, value in reversed(samples) if stamp <= start), None)
    later = [(stamp, value) for stamp, value in samples if stamp > start]
    if state is None:
        state = samples[0][1]
        later = [(stamp, value) for stamp, value in samples if stamp > start]
    spans = []
    cursor = start
    for stamp, next_state in later:
        if stamp > end:
            break
        if stamp > cursor and state in PHASE_STYLE:
            spans.append((cursor - start, stamp - start, state))
        cursor = stamp
        state = next_state
    if end > cursor and state in PHASE_STYLE:
        spans.append((cursor - start, end - start, state))
    return spans


def first_clear_times(speeds, start, stop_s):
    perimeter = float(np.linalg.norm(np.diff(PATH, axis=0), axis=1).sum())
    clear_line = stop_s + CAR_LENGTH / 2.0
    previous_initial = None
    crossing_times = {}
    rows_by_car = {}
    progress_by_car = {}
    for name in sorted(speeds):
        rows = speeds[name]
        rows = rows[rows[:, 0] >= start]
        if len(rows) == 0:
            continue
        rows_by_car[name] = rows
        initial = rows[0, 1]
        aligned = initial
        if previous_initial is not None:
            while aligned >= previous_initial - 1e-6:
                aligned -= perimeter
        offset = aligned - initial
        previous_initial = aligned
        previous_raw = rows[0, 1]
        progress = []
        for i, row in enumerate(rows):
            raw = row[1]
            if i and raw < previous_raw - perimeter / 2:
                offset += perimeter
            previous_raw = raw
            value = raw + offset
            progress.append(value)
            if name not in crossing_times and value >= clear_line:
                crossing_times[name] = row[0]
        progress_by_car[name] = np.asarray(progress)
    return rows_by_car, progress_by_car, crossing_times


def gap_safety_metrics(cars, rows_by_car, progress_by_car):
    """Measured bumper gap and margin over d_min + h_safe * follower speed."""
    pair_gaps = []
    pair_margins = []
    for i in range(1, len(cars)):
        leader = rows_by_car[cars[i - 1]]
        follower = rows_by_car[cars[i]]
        start = max(leader[0, 0], follower[0, 0])
        end = min(leader[-1, 0], follower[-1, 0])
        mask = (follower[:, 0] >= start) & (follower[:, 0] <= end)
        times = follower[mask, 0]
        if not len(times):
            continue
        leader_s = np.interp(times, leader[:, 0], progress_by_car[cars[i - 1]])
        follower_s = np.interp(times, follower[:, 0], progress_by_car[cars[i]])
        follower_v = np.maximum(0.0, follower[mask, 2])
        gaps = leader_s - follower_s - CAR_LENGTH
        margins = gaps - 0.3 - 0.4 * follower_v
        pair_gaps.append((cars[i - 1], cars[i], float(np.min(gaps))))
        pair_margins.append((cars[i - 1], cars[i], float(np.min(margins))))
    min_gap = min(pair_gaps, key=lambda x: x[2]) if pair_gaps else None
    min_margin = min(pair_margins, key=lambda x: x[2]) if pair_margins else None
    return min_gap, min_margin


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="rosbag2 MCAP directory")
    parser.add_argument("--out", help="output image path (default: <bag>.png)")
    parser.add_argument("--controller", choices=("idm", "mpc"),
                        help="controller label (default: infer from bag name)")
    args = parser.parse_args()
    if not os.path.exists(args.bag):
        parser.error(f"bag directory does not exist: {args.bag}")

    speeds, states, events, slacks, mpc_status = read_bag(args.bag)
    if not speeds:
        raise SystemExit("No /svea_*/odometry/local messages found")
    go_events = [stamp for stamp, value in events if value == "go"]
    end_events = [stamp for stamp, value in events if value in ("end", "timeout")]
    start = go_events[0] if go_events else min(rows[0, 0] for rows in speeds.values())
    end = end_events[-1] if end_events else max(rows[-1, 0] for rows in speeds.values())
    end = max(start + 0.1, end)
    stop_s = project(*LIGHT_A)
    rows_by_car, progress_by_car, crossings = first_clear_times(speeds, start, stop_s)
    cars = sorted(rows_by_car)
    min_gap, min_margin = gap_safety_metrics(cars, rows_by_car, progress_by_car)
    controller = args.controller or ("mpc" if "mpc" in os.path.basename(args.bag).lower() else "idm")
    colors = plt.get_cmap("tab10")(np.linspace(0, 1, max(1, len(cars))))

    fig, ax = plt.subplots(figsize=(13, 6.5))
    for left, right, state in phase_spans(states, start, end):
        color, alpha, _ = PHASE_STYLE[state]
        ax.axvspan(left, right, color=color, alpha=alpha, lw=0, zorder=0)
    handles = []
    for i, name in enumerate(cars):
        rows = rows_by_car[name]
        line, = ax.plot(rows[:, 0] - start, rows[:, 2], color=colors[i], lw=1.6, label=name)
        handles.append(line)
    ax.axvline(0, color="#333333", ls="--", lw=1.1)
    ax.text(0.15, 0.98, "GO", transform=ax.get_xaxis_transform(), va="top", fontsize=9)
    first_green = next((stamp for stamp, state in states if stamp >= start and state == "Gr"), None)
    if first_green is not None:
        ax.axvline(first_green - start, color="#247342", ls=":", lw=1.1)
        ax.text(first_green - start + 0.15, 0.98, "first green", color="#247342",
                transform=ax.get_xaxis_transform(), va="top", fontsize=9)
    phase_handles = [Patch(facecolor=style[0], edgecolor="none", alpha=style[1], label=style[2])
                     for style in PHASE_STYLE.values()]
    ax.legend(handles=handles + phase_handles, loc="upper right", ncol=2, fontsize=8,
              framealpha=0.9)
    ax.set_xlim(0, end - start)
    ax.set_xlabel("time since GO [s]")
    ax.set_ylabel("vehicle speed [m/s]")
    ax.set_title(f"{controller.upper()} red-to-green run, light_a only: "
                 f"{os.path.basename(args.bag.rstrip('/'))}")
    ax.grid(True, alpha=0.25)
    fig.tight_layout()
    output = args.out or args.bag.rstrip("/") + ".png"
    fig.savefig(output, dpi=150)

    print(f"cars: {', '.join(cars)}")
    print("full vehicle clearance of light_a:")
    for name in cars:
        if name in crossings:
            print(f"  {name}: {crossings[name] - start:.1f} s after GO")
        else:
            print(f"  {name}: NOT CLEARED")
    print(f"all cars cleared: {len(crossings) == len(cars)}")
    if min_gap is not None:
        print(f"minimum measured bumper gap: {min_gap[2]:.3f} m ({min_gap[0]} to {min_gap[1]})")
    if min_margin is not None:
        print("minimum margin over d_min + h_safe*v: "
              f"{min_margin[2]:.3f} m ({min_margin[0]} to {min_margin[1]})")
    if slacks:
        print(f"maximum MPC gap slack: {max(value for _, value in slacks):.4f} m")
    if mpc_status:
        print("MPC statuses: " + ", ".join(sorted({value for _, value in mpc_status})))
    print(f"figure: {output}")


if __name__ == "__main__":
    main()

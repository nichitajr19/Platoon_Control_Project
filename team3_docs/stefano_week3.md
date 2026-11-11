# V2V: leader-to-follower communication (Week 3)

Three ROS 2 nodes in `my_examples/scripts/` that send the state of a leader vehicle to a
follower (e.g. the IDM controller) and detect when the communication is lost.

The wire format is the JSON payload agreed between the teams (Team 4 proposal, based on our
original one): a `std_msgs/String` with a JSON, 10 Hz, one topic per team
(`/teamN/v2v/state_json`).

| Node | Runs on | What it does |
|---|---|---|
| `v2v_gate.py` | leader | Turns the leader's odometry (+ acceleration) into the JSON payload and publishes it. It can cut the stream on demand to simulate a loss of communication. |
| `v2v_receiver.py` | follower | Validates the JSON of a leader and unpacks it into `pose`, `velocity` and `acc` topics. |
| `v2v_link_monitor.py` | follower | Watches the pose topic and publishes `link_ok` (False when messages stop). |


Simulation and real cars use the same chain. In simulation both cars are in the same ROS graph,
so the JSON topic needs no network.

## JSON payload

```json
{"vehicle_id": "svea_b", "seq": 3046, "timestamp": 1794413054.9515538,
 "position_x": -6.144, "position_y": -4.728, "yaw": -0.907,
 "velocity": 0.947, "acceleration": 0.058}
```

| Field | Meaning |
|---|---|
| `timestamp` | Unix time [s] of the state (the odometry stamp). |
| `position_x`, `position_y` | Position in the `map` frame [m], at `base_link` (rear axle). |
| `yaw` | Heading [rad]. |
| `velocity` | Forward speed [m/s] (odometry `twist.linear.x`). |
| `acceleration` | Acceleration [m/s^2], from `acc_estimator` (`estimated_acc`). `0.0` if not used. |
| `vehicle_id`, `seq` | Optional. `seq` is used to detect lost or duplicated packets. |

## Topics

| Topic | Type | Content |
|---|---|---|
| `/team3/v2v/state_json` | `std_msgs/String` | JSON payload (10 Hz), published by the gate. |
| `/svea_b/leader/pose` | `geometry_msgs/PoseStamped` | Leader pose, frame `map`. Header stamp = JSON `timestamp`. Orientation is built from `yaw` only (roll and pitch are zero). |
| `/svea_b/leader/velocity` | `geometry_msgs/Twist` | `linear.x` = forward speed. |
| `/svea_b/leader/acc` | `std_msgs/Float32` | Leader acceleration. Optional for the follower. |
| `/v2v_link_monitor/link_ok` | `std_msgs/Bool` | `False` = the leader's messages are lost: do not trust the last leader data (use the on-board sensors). |
| `/v2v_link_monitor/link_age` | `std_msgs/Float32` | Seconds since the last pose message was received. |
| `/v2v_link_monitor/stamp_delay` | `std_msgs/Float32` | Receive time minus pose `header.stamp`. Only meaningful if both clocks are synchronised (e.g. simulation). |
| `/v2v_gate/dropping` | `std_msgs/Bool` | `True` while the gate is cutting the communication. |

All names are ROS parameters, so no code change is needed to use other names.
The IDM only reads `pose`, `velocity`, `acc` and `link_ok`; it does not need to know about the JSON.

## How to run (simulation)

Inside the container, with the two-car simulation running (`svea_b` enabled in
`floor2.launch.py`). Open one extra terminal per node with `docker exec -it <container> bash`,
then `cd /svea_ws && source install/setup.bash`.

```bash
python3 src/team3/src/my_examples/scripts/v2v_gate.py          # leader
python3 src/team3/src/my_examples/scripts/v2v_receiver.py      # follower
python3 src/team3/src/my_examples/scripts/v2v_link_monitor.py  # follower
```

All three are needed: without the receiver the follower gets no data and `link_ok` stays `False`.

### Test: loss of communication

```bash
ros2 topic echo /v2v_link_monitor/link_ok
ros2 service call /v2v_gate/drop_comms std_srvs/srv/Trigger
```

The gate stops sending for `drop_duration` seconds (default 3 s). For a scheduled cut, start the
gate with `-p auto_drop_at:=<time>` (cut <time> seconds (ex. 20.0 s) after start).


## Parameters

### `v2v_gate.py`

| Parameter | Default | Description |
|---|---|---|
| `in_topic` | `/svea_b/odometry/local` | Leader odometry (`nav_msgs/Odometry`). |
| `in_acc_topic` | `/svea_b/estimated_acc` | Leader acceleration. `''` = not used (acceleration is `0.0` in the JSON). |
| `json_topic` | `/team3/v2v/state_json` | Output topic. |
| `json_rate` | `10.0` | Publishing rate [Hz]. |
| `vehicle_id` | `svea_b` | Written in the JSON. On the real car use the car name (e.g. `svea7`). |
| `drop_duration` | `3.0` | Length of the simulated cut [s]. |
| `auto_drop_at` | `-1.0` | If >= 0, cut automatically this many seconds after start. |

Service: `/v2v_gate/drop_comms` (`std_srvs/srv/Trigger`).

### `v2v_receiver.py`

| Parameter | Default | Description |
|---|---|---|
| `json_topic` | `/team3/v2v/state_json` | JSON to read. To follow another team: `-p json_topic:=/team4/v2v/state_json`. |
| `out_pose_topic` | `/svea_b/leader/pose` | Output pose. |
| `out_vel_topic` | `/svea_b/leader/velocity` | Output velocity. |
| `out_acc_topic` | `/svea_b/leader/acc` | Output acceleration. |
| `frame_id` | `map` | Frame of the output pose. |
| `max_age` | `-1.0` | Drop messages older than this [s] (compared with the local clock). Disabled by default, see notes. |

Rejected messages (not JSON, missing field, `NaN`/non-numeric value) are not published, so the
monitor sees them as lost. Messages with a repeated `seq` are dropped; lost `seq` are reported.

### `v2v_link_monitor.py`

| Parameter | Default | Description |
|---|---|---|
| `topic` | `/svea_b/leader/pose` | Topic to watch (`geometry_msgs/PoseStamped`). |
| `timeout` | `0.5` | Seconds without messages before the link is declared lost. **Placeholder**, to be tuned from measured latency and jitter. |
| `recover_n` | `3` | Consecutive messages needed to declare the link back (hysteresis). |
| `rate` | `10.0` | Update rate of the monitor [Hz]. |

## Notes and limitations

- `link_ok` starts as `False` and becomes `True` only after `recover_n` messages have arrived.
- The link is detected with the local receive time, not with the leader's timestamp, because the
  clocks of two vehicles are not guaranteed to be synchronised. The `max_age` check of the
  receiver (rule proposed by Team 4: drop messages older than 0.5 s) uses the sender's timestamp,
  so it is only reliable with synchronised clocks and is disabled by default.
- The gate does not increase `seq` while the communication is cut, so the receiver sees no gap
  after a cut.
- The acceleration is the filtered estimate of `acc_estimator` (1 Hz low-pass), so it lags the real
  acceleration. It is optional: a follower must also work with pose and velocity only.
- Suggested follower behaviour when `link_ok` is `False`: switch to the LiDAR measurement of the leader.
- The monitor only watches the pose topic. This is enough as long as the receiver publishes pose,
  velocity and acceleration together from the same JSON.

## Status

- Simulation: tested with `svea_a` (follower) and `svea_b` (leader).
- Real cars: not tested yet. Sending the JSON between two vehicles needs the FleetMQ bridge
  (`ros_fmq_bridge`), which is installed in the container but cannot reach a FleetMQ Node that
  serves ROS data on the car. This is being clarified. The JSON topic of each team also has to be
  declared in the FleetMQ data configs, and the topic names must match exactly.

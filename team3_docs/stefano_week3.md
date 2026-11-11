# V2V: leader-to-follower communication (EL2425, Team 3, Week 3)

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

## Topics (default)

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

All names are ROS parameters (see below), so no code change is needed to use other names.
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
gate with `-p auto_drop_at:=20.0` (cut 20 s after start).


## Running on real cars

**Not tested yet**. The defaults of the nodes are the simulation ones (`svea_b`), so a
few parameters must be changed. Nothing needs to be edited in the code: pass them with
`--ros-args -p name:=value`. Items marked "to verify" are expectations, not checked on the car.

### Commands

Every car has its own copy of the repository and its own container, so the nodes are started
differently from the simulation (where everything runs in one container on the laptop).

1. **Leader car:**
   ```bash
   python3 src/team3/src/my_examples/scripts/v2v_gate.py --ros-args \
       -p in_topic:=/self/odometry/local -p in_acc_topic:=/self/estimated_acc \
       -p vehicle_id:=svea7 -p json_topic:=/team3/v2v/state_json
   ros2 run ros_fmq_bridge bridge_node --ros-args -p publishTopics:=/team3/v2v/state_json
   ```
2. **Follower car:**
   ```bash
   ros2 run ros_fmq_bridge bridge_node --ros-args -p subscribeTopics:=/team3/v2v/state_json
   python3 src/team3/src/my_examples/scripts/v2v_receiver.py --ros-args -p json_topic:=/team3/v2v/state_json
   python3 src/team3/src/my_examples/scripts/v2v_link_monitor.py
   ```

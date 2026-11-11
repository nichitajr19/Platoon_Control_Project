# V2V: leader-to-follower communication (EL2425, Team 3, Week 3)
Brief decription of v2v_gate.py and v2v_link_monitor.py. Both live in
`my_examples/scripts/`.

| Node | Runs on | What it does |
|---|---|---|
| `v2v_gate.py` | leader | Copies the leader's pose, velocity and acceleration to fixed V2V topics. It can cut the stream on demand to simulate a loss of communication. |
| `v2v_link_monitor.py` | follower | Watches the leader's pose topic and publishes `link_ok` (False when the messages stop). |


In simulation both cars are in the same ROS graph, so the V2V topics are plain ROS topics and
no network is involved.

## Topics

| Topic | Type | Content |
|---|---|---|
| `/svea_b/leader/pose` | `geometry_msgs/PoseStamped` | Leader position and orientation (header copied from the odometry, `frame_id: map` in simulation). |
| `/svea_b/leader/velocity` | `geometry_msgs/Twist` | Leader velocity. `linear.x` is the forward speed (the odometry twist, expressed in the vehicle frame). |
| `/svea_b/leader/acc` | `std_msgs/Float32` | Leader acceleration, from `acc_estimator` (`estimated_acc`). Optional. It has no timestamp. |
| `/v2v_link_monitor/link_ok` | `std_msgs/Bool` | `False` = the leader's messages are lost, do not trust the last leader data (use the on-board sensors). |
| `/v2v_link_monitor/link_age` | `std_msgs/Float32` | Seconds since the last pose message was received. |
| `/v2v_link_monitor/stamp_delay` | `std_msgs/Float32` | Receive time minus the pose `header.stamp`. Only meaningful if the clocks of both vehicles are synchronised (e.g. simulation). |
| `/v2v_gate/dropping` | `std_msgs/Bool` | `True` while the gate is cutting the communication. |

The topic names above are only defaults. They are ROS parameters (see below), so the code does
not need to be changed.

## How to run (simulation)

Inside the container, with the two-car simulation running (`svea_b` enabled in `floor2.launch.py`):

```bash
# 1. Gate: relays the leader (svea_b) state to the V2V topics
python3 src/team3/src/my_examples/scripts/v2v_gate.py

# 2. Monitor: detects loss of communication
python3 src/team3/src/my_examples/scripts/v2v_link_monitor.py
```


### Test: loss of communication

```bash
ros2 topic echo /v2v_link_monitor/link_ok      # in one terminal
ros2 service call /v2v_gate/drop_comms std_srvs/srv/Trigger   # in another one
```

The call cuts pose, velocity and acceleration together for `drop_duration` seconds (default 3 s).
For a scheduled cut instead, start the gate with `-p auto_drop_at:=<time>` (cut <time> (ex 20.0) s after start).

Result obtained in simulation:

- The gate logs `COMMS CUT for 3.0 s`.
- The monitor logs `LINK LOST (no message for 0.51 s)`, i.e. about 0.5 s after the cut (the timeout).
- `link_ok` stays `False` for about 2.5 s (3 s cut minus the 0.5 s timeout) and the monitor logs
  `link restored` about 0.1 s after the messages come back.

both cars
  and all teams share the same FleetMQ account.

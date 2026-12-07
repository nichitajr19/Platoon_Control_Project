# Cars on two PCs, connected with FleetMQ

Two PCs, each one running its own simulation with 2 cars. The four cars drive on the same ring
as one platoon: each car follows the one in front even when that car is on the other PC. On each
PC Foxglove shows all 4 cars.

Only the V2V JSON is sent between the PCs. Each PC publishes its own cars on its own topic,
and FleetMQ carries that topic to the other PC:

```
PC nichita   nichita_a, nichita_b    publish  /nichita/v2v/state_json  --FleetMQ-->  PC stefano
PC stefano  stefano_a, stefano_b  publish  /stefano/v2v/state_json --FleetMQ-->  PC nichita
```

Ring order: `nichita_a -> stefano_b`, `nichita_b -> nichita_a`, `stefano_a -> nichita_b`,
`stefano_b -> stefano_a` (car -> the car it follows).

### One message per PC (v2v_batcher.py)

The FleetMQ SDK publisher keeps only the **latest** message of a topic and sends it every 5 ms
(`fleetmqsdk` `_Publisher`: one slot, 200 Hz, `SNDHWM` 1). With 5 cars on one topic, cars that
publish within the same 5 ms overwrite each other: measured 5-87 % of the messages lost per car
between the PCs (0 % inside each PC). So, with `remote_v2v_topic` set, the cars publish on
`<v2v_topic>_local` and `v2v_batcher.py` sends every 20 ms ONE message on `v2v_topic` with
all the states since the previous one, as a JSON array. `v2v_receiver.py` and `v2v_markers.py`
accept both an object and an array. The FleetMQ config does not change.

## 1. FleetMQ (once)

On each PC, install FleetMQ **inside WSL**, not on Windows. The ROS 2 container uses the WSL
network, so an agent on Windows does not see the topics.

```bash
curl -fsSL https://api.fleetmq.io/install/<token> | sudo sh   # command from the dashboard
sudo fleetmq start access intelligence     # without systemd in WSL: again after every WSL restart
```

Dashboard: create **one** config with both PCs as machines (same structure as the team3/team4
test):

| Machine | Publishes topic | Type | Subscribers |
|---|---|---|---|
| PC nichita | `nichita/v2v/state_json` | SDK - ROS | PC stefano |
| PC stefano | `stefano/v2v/state_json` | SDK - ROS | PC nichita |

Then on **both** PCs:

```bash
sudo fleetmq config set <config name>
sudo fleetmq start stream
sudo fleetmq status          # stream, access, intelligence: Up
```

With `remote_v2v_topic` set, the launch also starts `ros_fmq_bridge` (`bridge_node`, already in
the container). The FleetMQ `stream` container only moves the data between the PCs (on ZMQ
ports); the bridge turns it into ROS topics, on **both** PCs: it sends this PC's topic and
publishes the other one. It reads the topics at startup: the newer bridge from the web app config, the older one
(older container images) from the `publishTopics` / `subscribeTopics` parameters, which the
launch also sets. Restart the launch after changing the config. Alone: `ros2 run ros_fmq_bridge bridge_node`.

FleetMQ runs next to the container, with host network. Both of them must use the same
`ROS_DOMAIN_ID`: leave it unset (0) unless you know that FleetMQ uses another one.

## 2. Launch

Pull and build in the container (`colcon build --packages-select my_examples`), set the DDS
variables of [multi_vehicle_sim.md](multi_vehicle_sim.md) section 2, then:

```bash
# PC nichita
ros2 launch my_examples floor2.launch.py track:=ring follow:=true wait_for_go:=true \
    use_lidar:=false use_acc_estimator:=false \
    vehicle_names:=nichita_a,nichita_b total_slots:=4 first_slot:=0 \
    v2v_topic:=/nichita/v2v/state_json remote_v2v_topic:=/stefano/v2v/state_json \
    first_leader:=stefano_b

# PC stefano
ros2 launch my_examples floor2.launch.py track:=ring follow:=true wait_for_go:=true \
    use_lidar:=false use_acc_estimator:=false \
    vehicle_names:=stefano_a,stefano_b total_slots:=4 first_slot:=2 \
    v2v_topic:=/stefano/v2v/state_json remote_v2v_topic:=/nichita/v2v/state_json \
    first_leader:=nichita_b
```

Start: on each PC, `ros2 run my_examples go.py 2` (the two PCs within a few seconds of each
other). Or start all the machines from one with `go_all.py` (below).

### One go for all the machines (go_all.py)

`go_all.py` publishes `/go` here and a JSON go (`{"go_id", "stamp"}`) on its `--topic` for 2 s.
On the other machines `go_relay.py`, started by the launch with `remote_go_topics`, publishes
`/go` once per go id. A go older than 3 s, or sent before the relay started, is ignored, so a
machine that connects later does not start on an old go (FleetMQ keeps the last message). The
clocks of the machines must agree within about 3 s (`max_age` of `go_relay`).

```bash
# launch on each machine with its own go topic and the others'
#   PC nichita:  go_topic:=/nichita/go_json remote_go_topics:=/stefano/go_json
#   PC stefano:  go_topic:=/stefano/go_json remote_go_topics:=/nichita/go_json
ros2 run my_examples go_all.py 2 --topic /nichita/go_json    # on nichita: starts both PCs
```

Add the go topics to the FleetMQ config (type `std_msgs/msg/String`): each machine publishes its
`go_topic` and subscribes to the other machines' ones. The launch passes them to the older bridge
too, comma separated (not tested with the older bridge).

| Argument | Meaning |
|---|---|
| `vehicle_names` | names of this PC's cars, comma separated. Must differ from the other PC's (they are the `vehicle_id` in the JSON) |
| `total_slots` | cars on all PCs together: the ring spacing is computed for this many |
| `first_slot` | first slot of this PC: 0 on the first PC, 2 on the second (after its 2 cars) |
| `v2v_topic` | JSON topic of this PC's cars (sent by FleetMQ) |
| `remote_v2v_topic` | JSON topic of the other PC's cars (received from FleetMQ) |
| `first_leader` | car of the other PC that this PC's first car follows. Leave it out and the first car leads alone |
| `go_topic` | JSON go topic `go_all.py` sends on from this machine (FleetMQ publish) |
| `remote_go_topics` | JSON go topics of the other machines, comma separated: `go_relay.py` turns them into `/go` |

Defaults (`vehicle_names` empty, `total_slots` 0, `v2v_topic` `/team3/v2v/state_json`) give the
old behaviour on one PC.

## 3. Foxglove

With `remote_v2v_topic` set, the launch also starts `v2v_markers.py`. It draws every car seen
on the two JSON topics on `/v2v/markers`, in the `map` frame: the cars of this PC in blue, those
of the other PC in orange, each one labelled with its name and speed. In the Foxglove 3D panel,
enable the topic `/v2v/markers`.

## 4. Checks

```bash
ros2 topic hz /nichita/v2v/state_json     # 20 Hz: 2 cars x 10 Hz, local
ros2 topic hz /stefano/v2v/state_json    # 20 Hz if FleetMQ delivers the other PC's cars
ros2 topic echo /nichita_a/v2v_link_monitor/link_ok   # true = the remote leader arrives in time
```

- **No remote topic:** check `sudo fleetmq status` (stream must be Up) and `sudo fleetmq logs stream`.
  Also check that the topic names in the config match these, without the leading `/`.
- **`link_ok` false / the car stops:** the link monitor declares the link lost after 0.5 s
  without messages. If FleetMQ is slower than that, raise `timeout` in `add_car_following`
  (floor2.launch.py).
- **Car followed is too close or too far at the start:** the two simulations start when each
  PC runs `go.py`. Run both at about the same time.
- **Stream `Exited (0)` a few seconds after the start:** `sudo docker logs --tail 50 fmq-stream-1`.
  "Device ... is not assigned to a role in the configuration ..." means that the role of this
  machine has 0 machines in the config (dashboard, Involved roles): assign the device to it.

## 5. A real SVEA as the other side

A real SVEA can take the place of one PC (tested on 2026-12-04 with svea2 and Stefano's PC).
With `is_sim:=false` the launch starts, in the `self` namespace, the V2V nodes of the car
(`v2v_stack.py`: gate, and with `first_leader` also the receiver and the link monitor), and with
`remote_v2v_topic` the batcher, the bridge and the markers. The JSON name of the car is the one
name in `vehicle_names` (default `svea_real`).

Without `follow:=true` the car drives with the old `static_path_follower.py` and does **not**
follow the remote leader. With `follow:=true` it runs the same car following as a simulated car
(IDM on `first_leader`, or the MPC), see [v2v_two_pcs_summary.md](v2v_two_pcs_summary.md)
section 6. With `wait_for_go:=true` it stays still until `/go`; keep the wheels off the ground.
`remote_v2v_topic` can list several topics, comma separated (3 or more machines).

```bash
# SVEA (FleetMQ role svea2: publishes svea2/v2v/state_json, receives stefano/v2v/state_json)
ros2 launch my_examples floor2.launch.py is_sim:=false wait_for_go:=true \
    initial_pose_x:=-2.31 initial_pose_y:=-6.49 initial_pose_a:=0.96 \
    vehicle_names:=svea2 first_leader:=stefano_b \
    v2v_topic:=/svea2/v2v/state_json remote_v2v_topic:=/stefano/v2v/state_json

# PC: its cars on a closed ring; the SVEA only appears in the markers
ros2 launch my_examples floor2.launch.py track:=ring follow:=true wait_for_go:=true \
    use_lidar:=false use_acc_estimator:=false \
    vehicle_names:=stefano_a,stefano_b total_slots:=2 \
    v2v_topic:=/stefano/v2v/state_json remote_v2v_topic:=/svea2/v2v/state_json
```

Checks on the SVEA:

```bash
ros2 topic hz /svea2/v2v/state_json_local        # 10 Hz: the gate converts self/odom -> map
ros2 topic hz /stefano/v2v/state_json            # the PC arrives
ros2 topic echo /self/v2v_link_monitor/link_ok   # true
```

The odometry of the real car is in `self/odom`, so the gate converts it to `map` with tf. One
`cannot convert self/odom -> map` warning right after the start is normal; if it repeats, check
`ros2 run tf2_ros tf2_echo map self/odom` (localization).

# V2V between two PCs with FleetMQ, a real SVEA, and the centralized MPC

Status on 2026-12-03, branch `nikita_week_4`.

## 1. Summary

Eight simulated SVEA cars, 4 on Nichita's PC (Italy) and 4 on Stefano's PC (Sweden), drive on
the same ring as one platoon. Each car follows the car in front of it, even when that car runs on
the other PC. Only the V2V state JSON travels between the PCs, through FleetMQ. Foxglove shows all
8 cars on both PCs.

- **Code** (commits `be89abd` → `743bd4d`): car names chosen at launch, ring slots shared between
  PCs, ROS ↔ FleetMQ bridge started by the launch, Foxglove markers, V2V batcher.
- **Messages lost between the PCs**: down from 5–87 % per car to **2.1 %**, thanks to `v2v_batcher.py`.
- **Latency Italy ↔ Sweden**: FleetMQ round trip median **54 ms**, so about **27 ms** one way.
- **Setup guide**: [fleetmq_two_pcs.md](fleetmq_two_pcs.md).
- **Still to do**: centralized MPC across PCs or with a real SVEA (section 7), and a latency
  measurement taken on both PCs at the same time.

## 2. Architecture

Each PC publishes its own cars on its own topic: `/nichita/v2v/state_json` and
`/stefano/v2v/state_json`. FleetMQ carries it to the other PC. There, the first car uses it to
follow its leader. Path from Italy to Sweden (the other direction is the same with the names swapped):

```
PC Nichita (Italy)
  nichita_a..d ──(v2v_gate, JSON 10 Hz each)──> /nichita/v2v/state_json_local
      └─> v2v_batcher.py ──(1 JSON array every 20 ms)──> /nichita/v2v/state_json
          └─> ros_fmq_bridge (ROS topic -> ZMQ) ─> FleetMQ stream (ZMQ ports 6001-6004)
                                                          │
                                   WebRTC through a TURN relay on AWS
                                   RTT median 54 ms, 2.1 % of the messages lost
                                                          │
PC Stefano (Sweden)                                       v
  FleetMQ stream ─> ros_fmq_bridge (ZMQ -> ROS topic) ─> /nichita/v2v/state_json
      ├─> v2v_receiver (stefano_a, leader nichita_d) ─> IDM follower of stefano_a
      └─> v2v_markers.py ─> /v2v/markers (Foxglove)
```

| Part | File | Role |
|---|---|---|
| State of each car | `v2v_gate.py` (in `v2v_stack.py`) | JSON at 10 Hz: `vehicle_id`, `seq`, `timestamp`, position, `yaw`, speed, acceleration |
| Batcher | `v2v_batcher.py` (new) | from `<v2v_topic>_local` to `<v2v_topic>`: one JSON array every 20 ms |
| Bridge | `ros_fmq_bridge` / `bridge_node` (in the image) | connects the ROS topics to the ZMQ ports of the FleetMQ `stream` |
| Reception | `v2v_receiver.py` | accepts an object or an array; with `leader_json_topic` it reads the leader from the remote topic |
| Visualization | `v2v_markers.py` (new) | a box and a name for each car on `/v2v/markers`: local cars blue, remote cars orange |
| Launch | `floor2.launch.py` | `vehicle_names`, `total_slots`, `first_slot`, `v2v_topic`, `remote_v2v_topic`, `first_leader`; starts the batcher, the bridge and the markers when `remote_v2v_topic` is set |

**Why the batcher.** The FleetMQ SDK publisher (`fleetmqsdk` `_Publisher`) keeps only the
**latest** message of a topic and sends it every 5 ms (one slot, 200 Hz, `SNDHWM` 1). Cars that
publish within the same 5 ms overwrite each other. The batcher sends one message every 20 ms that
holds all the states received since the previous one.

## 3. How to use it, step by step

Install FleetMQ once per PC. Then, in each session: start FleetMQ, run the launch on each PC, and
run `go.py` on both PCs at nearly the same time.

### 3.1 FleetMQ (once per PC)

1. Install FleetMQ **inside WSL**, not on Windows: the ROS 2 container uses the WSL network.
   Install command from the dashboard: `curl -fsSL https://api.fleetmq.io/install/<token> | sudo sh`.
   The final error about systemd is expected: WSL has no systemd.
2. In the dashboard (group EL2425), create **one** config with both PCs:

| Machine | Publishes | Type | Received by |
|---|---|---|---|
| nichita pc linux | `nichita/v2v/state_json` | SDK - ROS | stefano pc linux |
| stefano pc linux | `stefano/v2v/state_json` | SDK - ROS | nichita pc linux |

### 3.2 Each session, in the WSL terminal (outside the container)

```bash
sudo fleetmq start access intelligence   # again after every WSL restart
sudo fleetmq config set <config name>
sudo fleetmq start stream
sudo fleetmq status                      # access, intelligence, stream: Up
```

### 3.3 In the container, in **every** terminal

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 daemon stop; rm -f /dev/shm/fastrtps_*   # first time only
colcon build --packages-select my_examples && source install/setup.bash
```

### 3.4 Launch (4 cars per PC, 8 slots on the ring)

```bash
# PC Nichita
ros2 launch my_examples floor2.launch.py track:=ring follow:=true wait_for_go:=true \
  use_lidar:=false use_acc_estimator:=false \
  vehicle_names:=nichita_a,nichita_b,nichita_c,nichita_d total_slots:=8 first_slot:=0 \
  v2v_topic:=/nichita/v2v/state_json remote_v2v_topic:=/stefano/v2v/state_json \
  first_leader:=stefano_d

# PC Stefano
ros2 launch my_examples floor2.launch.py track:=ring follow:=true wait_for_go:=true \
  use_lidar:=false use_acc_estimator:=false \
  vehicle_names:=stefano_a,stefano_b,stefano_c,stefano_d total_slots:=8 first_slot:=4 \
  v2v_topic:=/stefano/v2v/state_json remote_v2v_topic:=/nichita/v2v/state_json \
  first_leader:=nichita_d
```

Then, on each PC within a few seconds of each other: `ros2 run my_examples go.py 4`.
For the ghost jam, use `idm_accel 0.5`, `idm_time_gap 1.0` and `actuation_model real`, and
`set_speed.py` to perturb one car.

| Argument | Meaning |
|---|---|
| `vehicle_names` | names of this PC's cars; they must differ from the other PC's (they are the `vehicle_id` in the JSON) |
| `total_slots` | cars on all the PCs together. If it equals the number of local cars, the ring closes on this PC and the remote topic is not used |
| `first_slot` | first slot of this PC: 0 on the first PC, 4 on the second |
| `v2v_topic` | JSON topic of this PC, the one FleetMQ sends |
| `remote_v2v_topic` | JSON topic of the other PC; when set, the bridge, batcher and markers start |
| `first_leader` | car of the other PC that this PC's first car follows |

### 3.5 Foxglove and checks

Foxglove: `ws://localhost:8765`, 3D panel, frame `map`, topic `/v2v/markers`. Local cars are blue,
remote cars orange, each labelled with name and speed.

```bash
ros2 topic hz /stefano/v2v/state_json          # about 50 Hz: the other PC arrives
ros2 topic echo /nichita_a/v2v_link_monitor/link_ok
ros2 topic echo /fmq/roundtrip_latency_webrtc/nichita_pc_linux/stefano_pc_linux   # ms
```

## 4. Problems we hit and fixes

Almost every blocker came from different software versions on the two PCs, not from the network.

| Symptom | Cause | Fix |
|---|---|---|
| The FleetMQ installer stops with a systemd error | WSL has no systemd | `sudo fleetmq start access intelligence`, then `config set` and `start stream`, by hand |
| FleetMQ online, but no ROS topic from the other PC | the `stream` only moves data on ZMQ ports (6001–6004) | `ros_fmq_bridge` (`bridge_node`) is needed; the launch now starts it |
| Stefano's bridge starts with empty topic lists | older image: its bridge reads the `publishTopics` / `subscribeTopics` parameters, not the web config | the launch also passes the parameters. By hand: `ros2 run ros_fmq_bridge bridge_node --ros-args -p publishTopics:=stefano/v2v/state_json -p subscribeTopics:=nichita/v2v/state_json` |
| `util/build` keeps the old bridge | cached base image | `docker pull ghcr.io/kth-sml/svea:latest`, then `util/build` and `util/run` |
| `Address already in use` on port 5557 | a bridge is still running | `pkill -9 -f bridge_node` |
| `git pull` blocked by conflicts on Stefano's PC | local changes to the same files | `git checkout origin/nikita_week_4 -- <file>`, or commit to a `stefano_wip` branch and switch |
| Up to 87 % of some cars' messages lost between PCs (0 % inside one PC) | the FleetMQ SDK latest-value publisher (section 2) | `v2v_batcher.py`: loss down to 2.1 % |

## 5. Latency and loss measurements (for the slides)

With the batcher on, the Italy ↔ Sweden link has a median round trip of 54 ms and loses 2.1 % of
the messages. The measurement ran for 120 s on Nichita's PC, with 4 + 4 cars and the batcher on.

| Quantity | Value |
|---|---|
| FleetMQ round trip (WebRTC, TURN relay on AWS) | median 54 ms · p5 49 · p95 117 · p99 359 · max 424 ms |
| One-way latency | about 27 ms (half the round trip) |
| Round trips above 200 ms | 3 of 120 samples (2.5 %) |
| Messages lost, Stefano → Nichita | 2.1 % (101 of 4804); whole batcher messages are lost |
| Messages lost without the batcher | 5–87 % per car |
| Delay inside one PC (publish → topic) | 20 ms Nichita · 14 ms Stefano |
| Interval between messages of one remote car | p95 140 ms (ideal 100 ms, 10 Hz) |
| Interruptions longer than 0.5 s | 10 in 120 s, up to 0.8 s, for all the cars at once |
| `nichita_a` with the link to its leader lost | 1.3 % of the time (timeout 0.5 s) |

**Limits of the measurement.**

- **Clocks:** the two PC clocks differ by a few hundred ms (−378 ms on the measurement day,
  −955 ms the day before). So the message timestamps cannot give the one-way latency.
- **Stefano's run:** it started 5 minutes after Nichita's and received no remote messages.
- **To measure on the real V2V messages, bridge included:** run `collect.py` on both PCs **at the
  same time**. Then match the same message (car, `seq`) on the two sides; the clock offset cancels out.

## 6. Using a real SVEA together with the simulated cars

`is_sim:=false follow:=true` starts on the SVEA, in the `self` namespace, the same car following
as a simulated car (`add_car_following` in `floor2.launch.py`):

- `v2v_stack.py`: the gate (`self/odom` -> `map` with tf, JSON with `vehicle_id` = the one name
  in `vehicle_names`, e.g. `svea7`, and the `speed_cap` field), and with `first_leader` the
  receiver and the link monitor;
- `static_path_follower_yuhao.py` with `is_sim:=false` (real SpeedMap, `calibrated_speed`),
  `follow_mode`, `ring`, `leader/*`, `link_ok`, `speed_source` `mpc` or `idm`;
- `acc_estimator.py`.

Without `follow:=true` the branch is the old one (`static_path_follower.py`, V2V only).

**Pose.** On the ring, unless `initial_pose_*` is given, the SVEA takes its slot
(`total_slots`, `first_slot`), as a simulated car would. The launch prints it:
`real car svea7: initial pose x=... y=... yaw=... rad (... deg), ring slot 2 of 3`. Put the car
there. For the corner of the floor2 loop the pose is `(-2.31, -6.49, 0.96)`.

**Several real SVEAs.** They all use the `self` namespace, so they must not share the DDS graph:
on each car `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (or a different `ROS_DOMAIN_ID`).
The JSON goes only through FleetMQ, one topic per car (`svea7/v2v/state_json`, ...). The
launch prints a reminder when the variable is not set.

**Start.** `/go` does not cross FleetMQ: `go_all.py` sends a JSON go that `go_relay.py`
turns into `/go` on the other machines (`go_topic`, `remote_go_topics`, see
[fleetmq_two_pcs.md](fleetmq_two_pcs.md)).

Commands and checks for the lab: [lab_test_plan.md](lab_test_plan.md).

## 7. The MPC over several machines

`mpc_mode:=central` (default) or `mpc_mode:=replicated`. Common to both:

| | |
|---|---|
| states | the MPC node reads a list of JSON topics, `json_topics` = this machine's `<v2v_topic>_local` + every `remote_v2v_topic` (comma separated). Single objects and arrays |
| ring order | `mpc_vehicles` = ALL the cars in ring order, the same on every machine; `vehicle_names` = this machine's |
| disturbed car | `v2v_gate.py` writes `"speed_cap"` (-1 = none) in the JSON from `/<ns>/idm/speed_cap`, so every machine knows which car is capped |
| timeout | `mpc_max_state_age` (default 0.5; use 1.0 over FleetMQ, interruptions up to 0.8 s were measured) and `mpc_latency` (~0.05) |
| real SVEA | its command topic is `/self/mpc/cmd`: the launch maps it (`cmd_topic_map`) |
| some cars only | `mpc_controlled` |

**central** (one PC solves for every car, one consistent plan):

- the host (`mpc_host:=true`) publishes its own cars' commands on `/<car>/mpc/cmd` and, for each
  other machine in `mpc_machines` (`"svea7:svea7; stefano:stefano_a,stefano_b"`), ONE message per
  step on `/<machine>/mpc/cmd_json`:
  `[{"vehicle_id", "run", "seq", "stamp", "dt", "u": [u0 .. u9]}]`, the first 10 commands of the
  plan (1 s);
- the other machines (`mpc_host:=false`) run `mpc_cmd_relay.py`: at 20 Hz it publishes
  `u[k]`, k = (now - arrival) / dt, on the car's command topic. A late or lost message is covered
  by the rest of the plan for up to 1 s; then it stops and the follower goes back to its IDM after
  0.3 s;
- FleetMQ: the host publishes `<machine>/mpc/cmd_json` for every other machine, each machine
  subscribes to its own (type `std_msgs/msg/String`).

**replicated** (every machine solves for every car, publishes only its own): no command crosses the
network; the machines see states of slightly different age, so the plans differ a little. On a
real SVEA the MPC then runs on the car's computer (needs osqp there).

```bash
# PC (central host): 2 simulated cars + svea7 on the ring (3 slots)
ros2 launch my_examples floor2.launch.py track:=ring follow:=true mpc:=true wait_for_go:=true \
    use_lidar:=false vehicle_names:=nichita_a,nichita_b total_slots:=3 first_slot:=0 \
    v2v_topic:=/nichita/v2v/state_json remote_v2v_topic:=/svea7/v2v/state_json first_leader:=svea7 \
    mpc_vehicles:=nichita_a,nichita_b,svea7 mpc_machines:="svea7:svea7" \
    mpc_max_state_age:=1.0 mpc_latency:=0.05 mpc_v_ref:=0.7 target_velocity:=0.7

# svea7
ros2 launch my_examples floor2.launch.py is_sim:=false track:=ring follow:=true mpc:=true \
    mpc_host:=false wait_for_go:=true vehicle_names:=svea7 total_slots:=3 first_slot:=2 \
    v2v_topic:=/svea7/v2v/state_json remote_v2v_topic:=/nichita/v2v/state_json first_leader:=nichita_b \
    mpc_vehicles:=nichita_a,nichita_b,svea7 target_velocity:=0.7
```

For `replicated`, drop `mpc_machines` / `mpc_host` and add `mpc_mode:=replicated` on both.

Offline checks: `test/test_mpc_cmd.py` (plans, relay timing), `test/test_mpc_nodes.py` (the
nodes with a fake rclpy: central, replicated, relay, capped remote car).

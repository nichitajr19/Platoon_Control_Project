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

The V2V protocol is ready for a real SVEA: its JSON only has to arrive on the same topic as the
simulated cars. The launch, however, does not yet start what the SVEA needs to follow a car over
V2V. That part must be completed.

**Already in place**

- `v2v_gate.py` handles the real car. It takes `self/odom`, converts it to the `map` frame with tf,
  and publishes the same JSON as the simulated cars.
- `v2v_receiver.py`, `v2v_link_monitor.py` and the IDM follower (`static_path_follower_yuhao.py`)
  do not depend on the simulator.
- The simulated ring (center (1.2, 3.0), radius 2.5 m) is in the floor2 `map` frame, the same
  frame the real SVEA localizes in.
- The actuation model of the real car is already identified
  ([step_test_real_car.md](step_test_real_car.md)): dead time, time constant, and a real speed of
  about 1.3–1.6 times the command.

**Missing in the launch** (`floor2.launch.py`, `is_sim:=false` branch)

1. **V2V and follower:** today this branch starts only `svea.launch.py` and the old
   `static_path_follower.py`, in the `self` namespace, with no V2V and no ring. It needs the same
   `add_car_following` block as the simulated cars: `v2v_stack.py` (gate, receiver, link monitor)
   and the yuhao follower with `is_sim:=false` and `ring`.
2. **Unique name:** the `vehicle_id` in the JSON must be unique (for example `svea_real`), even
   though the ROS namespace stays `self`.
3. **Arguments:** the real SVEA needs its leader (`first_leader`), the leader's JSON topic, and
   the topic to publish on.
4. **Slot on the ring:** on the simulation PC, `total_slots` also counts the real SVEA and leaves
   its slot free. The SVEA must be placed physically at its slot on the ring.

**How to connect it.**

- **Same network (simplest):** put the SVEA and the PC on the same network. DDS then carries the
  JSON topic and `/go` with no bridge, using the same `ROS_DOMAIN_ID` and
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.
- **Otherwise, FleetMQ:** if the network does not allow that, the SVEA becomes a third machine in
  the FleetMQ config, with its own topic (for example `svea_real/v2v/state_json`). `/go` does not
  cross FleetMQ, so start the SVEA by hand.

**Suggested first test.** One real SVEA follows one simulated car at low speed, with
`use_lidar:=false`. First check in Foxglove that the SVEA appears in the right place. Also watch
`link_ok`: latency on the lab WiFi is not measured yet.

- [ ] `is_sim:=false` branch with V2V and the IDM follower
- [ ] Bench test: the SVEA's JSON visible on the PC, marker in the right place
- [ ] Ring test: the SVEA follows a simulated car

## 7. What is missing for the centralized MPC

The MPC (`ring_mpc_node.py`) works today only with all the cars on one PC. The IDM ghost jam with
8 cars on two PCs can already be run. For the MPC, the changes below are needed; the first three
apply to both cases.

### 7.1 Common changes

1. **JSON arrays.** `on_json` reads a single object. Batcher messages are arrays, and today they
   end in a `bad V2V JSON` warning. Iterate over them as `v2v_receiver.py` does (`parse_states`).
2. **Several topics.** The node subscribes to a single `json_topic`; it needs a list: the local
   topic plus the remote one.
3. **Full ring order.** The launch passes only the local cars to `vehicles`. It needs an argument
   with all the cars in slot order, for example `mpc_vehicles:=nichita_a,...,stefano_d`. Lift the
   `assert ... is_sim` where needed.
4. **Timeout.** With `max_state_age` 0.5 s, the MPC stops at every 0.7–0.8 s interruption (10 in
   2 minutes) and the cars go back to the IDM. Consider 1.0 s: the node already predicts the
   position with v × age. Put the network delay in `mpc_latency` (about 0.05 s).

### 7.2 Case A: cars on two PCs

| Option | How it works | Pros | Cons |
|---|---|---|---|
| **MPC on both PCs (recommended)** | each PC solves the MPC for all 8 cars and publishes `/<car>/mpc/cmd` only for its own cars | no new FleetMQ topic; the commands do not cross the network | the two PCs see states of slightly different age, so the plans differ a little |
| A single MPC | one PC solves; the commands of the remote cars go on a new FleetMQ topic (`mpc/cmd_json`) and a node unpacks them | one consistent plan | 2 % loss and interruptions up to 0.8 s: the follower falls back to the IDM when the command is older than 0.3 s |

In both options, the speed cap of the perturbed car (`/<car>/idm/speed_cap`) is visible only on
its own PC. Put it in the JSON or forward it. Otherwise the other PC treats the perturbing car as
a controlled one.

### 7.3 Case B: one PC with simulated cars and a real SVEA

1. **Fallback:** first, the `is_sim:=false` branch of section 6. Without V2V and the IDM follower,
   the SVEA has no fallback when the MPC stops.
2. **Speed source:** the SVEA's follower must start with `speed_source:=mpc`.
3. **Command topic name:** the MPC publishes `/<vehicle_id>/mpc/cmd`, but the SVEA's namespace is
   `self`. This needs a remap (`/svea_real/mpc/cmd` → `/self/mpc/cmd`) or a per-car
   command-topic parameter.
4. **Real car model:** the MPC uses one dead time and one time constant (`theta`, `tau`) for all
   the cars. The real SVEA has the values identified in the step test, and a gain of 1.3–1.6
   between command and speed. This needs per-car parameters, or a check that the follower closes
   the speed loop.
5. **Network:** latency and loss on the lab WiFi are not measured yet. The command arrives with
   that delay; above 0.3 s the follower goes back to the IDM.
6. **Safety:** the SVEA follows a virtual car. Keep an emergency stop at hand and use low speeds
   (`mpc_v_ref` below 0.8 m/s) in the first tests.

### 7.4 Proposed order of work

- [ ] Common changes 1–3, tested with 8 cars on one PC (`vehicle_names` with 8 names)
- [ ] Case A with the MPC on both PCs: ghost jam with and without the MPC
- [ ] `is_sim:=false` branch with V2V (section 6)
- [ ] Case B: command remap, real-car parameters, low-speed test

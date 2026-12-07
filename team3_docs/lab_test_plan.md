# Lab test plan: real SVEAs with simulated cars, IDM and MPC

Five tests, in this order. Each one needs the previous one to pass. The cars are `svea7` (ours) and
`svea1`, `svea2`, `svea3`. The lab PC runs the simulated cars and the central MPC. In the commands
below it is called `stefano`; use your own machine name everywhere (`v2v_topic`, car names).
The design is in [v2v_two_pcs_summary.md](v2v_two_pcs_summary.md) sections 6 and 7, and
[ring_mpc/README.md](ring_mpc/README.md) covers the MPC.

## 0. Before the first test

**Safety, every test**

- First speeds: `target_velocity:=0.7 mpc_v_ref:=0.7` (0.6–0.8 m/s).
- Use `wait_for_go:=true` everywhere. A car moves only after `/go`.
- The first time each car runs new code, lift its wheels off the ground.
- Have one person per real car with the emergency stop.
- The ring is centered at (1.2, 3.0) with radius 2.5 m. Clear the tables, and check the circle in
  Foxglove (`/path_plan` of a simulated car) against the room before driving.

**Software, on every machine**

```bash
cd ~/team3 && git pull && colcon build --packages-select my_examples el2425 && source install/setup.bash
python3 -c "import osqp, scipy"     # on the PC (central MPC); on the SVEAs only for mpc_mode:=replicated
```

**DDS.** The real SVEAs all use the `self` namespace, so they must **not** see each other:

```bash
# on EVERY SVEA, in every terminal (or in ~/.bashrc)
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# on the PC (several simulated cars, see multi_vehicle_sim.md)
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_DOMAIN_ID=<unused in the lab>
```

The launch prints a reminder on a SVEA when the variable is not `LOCALHOST`. **To check in
test 1:** the FleetMQ bridge is a local ROS node, and the data travels between the machines over
ZMQ, not DDS, so it should work with `LOCALHOST`. Check that `ros2 topic hz` sees the remote topic.

**FleetMQ.** The machines exchange topics only through FleetMQ, and every topic has type
`std_msgs/msg/String`. Each device must be assigned to its role. The error
`Device ... is not assigned to a role` means the role has 0 machines in the config: assign the
device. After every restart: `sudo fleetmq start stream` (and `fleetmq config set <cfg>`).
Topic names in the web app have no leading `/`.

| Machine | publishes | subscribes |
|---|---|---|
| PC `stefano` | `stefano/v2v/state_json`, `stefano/go_json`, central MPC: `svea7/mpc/cmd_json` (one per real car) | `svea7/v2v/state_json` (each real car) |
| `svea7` | `svea7/v2v/state_json`, `svea7/go_json` | `stefano/v2v/state_json`, the other real cars' `.../v2v/state_json`, `stefano/go_json`, central MPC: `svea7/mpc/cmd_json` |
| `svea1/2/3` | same as svea7 with their name | same as svea7 with their name |

**Known facts**

- Floor2 loop corner pose: `initial_pose_x:=-2.31 initial_pose_y:=-6.49 initial_pose_a:=0.96`.
  On the ring, leave the pose out: the launch puts the car on its slot and prints where it is.
- Measured on 2026-12-04 with svea2: FleetMQ RTT svea2 ↔ lab PC 4–11 ms (peaks 19–23 ms).
  svea2 ↔ PC in Italy: about 42 ms. JSON lab PC → svea2 at 20 Hz, longest gap 0.127 s.
  Italy ↔ Sweden: median RTT 54 ms, 2.1 % lost, interruptions up to 0.8 s.
- svea2's gate did not convert `self/odom` → `map` inside `v2v_stack.py` (TransformListener in a
  callback with EventsExecutor). Commit cf07aea fixes it (`spin_thread=True`) but it is **not
  tested yet**: check it in test 1. `v2v_gate.py` alone worked.
- `/go` does not cross FleetMQ by itself. `go_all.py` sends it to every machine that has
  `remote_go_topics` (via `go_relay.py`). Without it, run `go.py` on each machine.
- A disturbance on a real car: on the car, `ros2 run my_examples set_speed.py self 0.3 3`.

## Test 1: one real car with the wheels lifted, V2V in both directions

The PC runs 1 simulated car on the ring (slot 0); svea7 takes slot 1 and follows it.

```bash
# PC
ros2 launch my_examples floor2.launch.py track:=ring follow:=true wait_for_go:=true use_lidar:=false \
    vehicle_names:=stefano_a total_slots:=2 first_slot:=0 target_velocity:=0.7 \
    v2v_topic:=/stefano/v2v/state_json remote_v2v_topic:=/svea7/v2v/state_json first_leader:=svea7 \
    go_topic:=/stefano/go_json remote_go_topics:=/svea7/go_json

# svea7 (wheels lifted)
ros2 launch my_examples floor2.launch.py is_sim:=false track:=ring follow:=true wait_for_go:=true \
    vehicle_names:=svea7 total_slots:=2 first_slot:=1 target_velocity:=0.7 \
    v2v_topic:=/svea7/v2v/state_json remote_v2v_topic:=/stefano/v2v/state_json first_leader:=stefano_a \
    go_topic:=/svea7/go_json remote_go_topics:=/stefano/go_json
```

| Check | Where | Pass |
|---|---|---|
| launch output | svea7 | `real car svea7: initial pose ...` and `follows stefano_a, speed from the IDM` |
| own JSON | svea7 `ros2 topic hz /svea7/v2v/state_json_local` | 10 Hz, no repeated `cannot convert self/odom -> map` |
| `speed_cap` field | svea7 `ros2 topic echo /svea7/v2v/state_json --once` | present, `-1.0` |
| svea7 → PC | PC `ros2 topic hz /svea7/v2v/state_json` | ~10 Hz |
| PC → svea7 | svea7 `ros2 topic hz /stefano/v2v/state_json` | ~10 Hz |
| link | svea7 `ros2 topic echo /self/v2v_link_monitor/link_ok`; PC `/stefano_a/v2v_link_monitor/link_ok` | `true` |
| markers | Foxglove on the PC, `/v2v/markers` | svea7 (orange) where it physically stands, on the ring |
| go | PC `ros2 run my_examples go_all.py 1 --topic /stefano/go_json` | svea7 log: `GO from /stefano/go_json`; wheels spin, the speed stays ≤ 0.7 |
| watchdog | stop the PC launch | svea7 stops (link_ok false) |

Latency, during this test (test 5 in detail): on the PC, `ros2 run my_examples v2v_age.py
/svea7/v2v/state_json --duration 60`. At the same time on svea7,
`ros2 run my_examples v2v_age.py /stefano/v2v/state_json --duration 60`.

## Test 2: one real car on the ring behind simulated cars, IDM

The PC runs 3 simulated cars (slots 0–2). svea7 takes slot 3 and follows `stefano_c`.
`stefano_a` follows svea7, which closes the ring.

```bash
# PC
ros2 launch my_examples floor2.launch.py track:=ring follow:=true wait_for_go:=true use_lidar:=false \
    vehicle_names:=stefano_a,stefano_b,stefano_c total_slots:=4 first_slot:=0 target_velocity:=0.7 \
    v2v_topic:=/stefano/v2v/state_json remote_v2v_topic:=/svea7/v2v/state_json first_leader:=svea7 \
    go_topic:=/stefano/go_json remote_go_topics:=/svea7/go_json

# svea7 (on the ground, at the printed pose)
ros2 launch my_examples floor2.launch.py is_sim:=false track:=ring follow:=true wait_for_go:=true \
    vehicle_names:=svea7 total_slots:=4 first_slot:=3 target_velocity:=0.7 \
    v2v_topic:=/svea7/v2v/state_json remote_v2v_topic:=/stefano/v2v/state_json first_leader:=stefano_c \
    go_topic:=/svea7/go_json remote_go_topics:=/stefano/go_json

# PC, when everything is up
ros2 run my_examples go_all.py 3 --topic /stefano/go_json
```

**Pass:** svea7 stays on the circle; on the PC `ros2 topic echo /svea7/v2v/state_json` shows
positions on the ring. `/self/idm/gap` (on svea7) stays above 0.5 m, and link_ok stays `true` for
2 minutes. Then try a disturbance: `set_speed.py stefano_b 0.3 3` on the PC. svea7 slows down
and recovers.

## Test 3: the same with the central MPC

Same as test 2. Add the following to the **PC** command:

```bash
    mpc:=true mpc_vehicles:=stefano_a,stefano_b,stefano_c,svea7 mpc_machines:="svea7:svea7" \
    mpc_v_ref:=0.7 mpc_max_state_age:=1.0 mpc_latency:=0.05
```

Add the following to the **svea7** command:

```bash
    mpc:=true mpc_host:=false mpc_vehicles:=stefano_a,stefano_b,stefano_c,svea7
```

Also add `svea7/mpc/cmd_json` to FleetMQ: the PC publishes it, svea7 subscribes.

| Check | Where | Pass |
|---|---|---|
| MPC up | PC log | `MPC (central) on stefano ...; svea7: svea7`; then `MPC drives all the cars` after go |
| plan | svea7 `ros2 topic hz /svea7/mpc/cmd_json` | 10 Hz |
| relay | svea7 `ros2 topic hz /self/mpc/cmd` | 20 Hz; log `svea7: MPC commands` |
| solver | PC `ros2 topic echo /mpc/status`, `/mpc/solve_time` | `solved`, mean below 20 ms |
| fallback | PC `ros2 topic pub --once /mpc/enable std_msgs/msg/Bool "{data: false}"` | svea7 log `no MPC plan, the IDM drives` within 1 s, keeps driving with the IDM; `true` again → MPC |
| link loss | stop the FleetMQ stream on svea7 for 2 s | svea7 replays the plan ≤ 1 s, then IDM, then stops on link_ok false |
| disturbance | `set_speed.py stefano_b 0.3 3` | the MPC does not command stefano_b while capped; svea7 does not stop |

## Test 4: 2–4 real cars and simulated cars

Example with svea7 and svea2 and 4 simulated cars. The ring has 6 slots (gap ≈ 2 m): the PC has
slots 0–3, svea7 slot 4, svea2 slot 5. Order: `stefano_a → ... → stefano_d → svea7 → svea2`, and
`stefano_a` follows svea2. For 3–4 real cars, add them the same way: one slot, one topic and one
`mpc_machines` entry each.

```bash
# PC (IDM a = 0.5, T = 1.0: the ghost-jam setting)
ros2 launch my_examples floor2.launch.py track:=ring follow:=true wait_for_go:=true use_lidar:=false \
    vehicle_names:=stefano_a,stefano_b,stefano_c,stefano_d total_slots:=6 first_slot:=0 \
    target_velocity:=0.7 idm_accel:=0.5 idm_time_gap:=1.0 \
    v2v_topic:=/stefano/v2v/state_json remote_v2v_topic:=/svea7/v2v/state_json,/svea2/v2v/state_json \
    first_leader:=svea2 go_topic:=/stefano/go_json remote_go_topics:=/svea7/go_json,/svea2/go_json \
    mpc:=true mpc_enabled:=false mpc_vehicles:=stefano_a,stefano_b,stefano_c,stefano_d,svea7,svea2 \
    mpc_machines:="svea7:svea7; svea2:svea2" mpc_v_ref:=0.7 mpc_max_state_age:=1.0 mpc_latency:=0.05

# svea7
ros2 launch my_examples floor2.launch.py is_sim:=false track:=ring follow:=true wait_for_go:=true \
    vehicle_names:=svea7 total_slots:=6 first_slot:=4 target_velocity:=0.7 idm_accel:=0.5 idm_time_gap:=1.0 \
    v2v_topic:=/svea7/v2v/state_json remote_v2v_topic:=/stefano/v2v/state_json,/svea2/v2v/state_json \
    first_leader:=stefano_d go_topic:=/svea7/go_json remote_go_topics:=/stefano/go_json \
    mpc:=true mpc_host:=false mpc_vehicles:=stefano_a,stefano_b,stefano_c,stefano_d,svea7,svea2

# svea2: as svea7 with vehicle_names:=svea2 first_slot:=5 first_leader:=svea7,
#        v2v_topic:=/svea2/v2v/state_json remote_v2v_topic:=/stefano/v2v/state_json,/svea7/v2v/state_json
```

`mpc_enabled:=false` starts with the IDM, so the jam appears first. Then run these runs, about 2
minutes each, and record a bag for each one (section 6):

| Run | How | Expect (offline, 7 cars) |
|---|---|---|
| 4a ghost jam | go; after 20 s `set_speed.py stefano_b 0.3 3` | stop-and-go wave that never dies (sim: 13 % of the time stopped) |
| 4b MPC on all | `/mpc/enable true` during the jam | the wave dies in ~40 s |
| 4c MPC before the disturbance | restart with `mpc_enabled:=true`, then the disturbance | recovery ~6 s, no stops |
| 4d some cars only | `mpc_controlled:=svea7,stefano_b` (PC and cars) | still no stops, slower recovery (~20 s with 2 of 7) |
| 4e string stability | `mpc_string_stab:=pf` (then `paper`) on the PC | pf: much smaller gap errors behind the disturbed car |
| 4f replicated | everyone: `mpc_mode:=replicated`, no `mpc_machines`/`mpc_host`; osqp on the SVEAs | same behavior; no `cmd_json` traffic |

**Pass, every run:** no gap below 0.3 m, and no link_ok false longer than 1 s. On the PC
`/mpc/status` must say `solved`.

## Test 5: one-way latency

Run the same script on both sides at the same moment (start them within 1–2 s of each other),
each on the other's topic, for 60–120 s:

```bash
# A (PC)
ros2 run my_examples v2v_age.py /svea7/v2v/state_json --duration 120 --csv age_pc.csv
# B (svea7)
ros2 run my_examples v2v_age.py /stefano/v2v/state_json --duration 120 --csv age_svea7.csv
```

Each one prints the median, the 95th percentile and the max of the age (= one-way delay + clock
offset), the message interval and the lost messages:

    L = (median_A + median_B) / 2        clock offset = (median_A - median_B) / 2

Put L in `mpc_latency`; it is about 0.05 s from the RTT. If the offset is larger than a few
seconds, the `go_relay` (max 3 s) rejects the go: sync the clocks (`chrony`) or start by hand.
Repeat with the central MPC running, so that the plans are on the link too.

## 6. Bags

On the PC (simulated cars + MPC):

```bash
ros2 bag record -s mcap -o bags/lab_<test> \
  /stefano/v2v/state_json /stefano/v2v/state_json_local /svea7/v2v/state_json /svea2/v2v/state_json \
  /mpc/status /mpc/solve_time /mpc/max_slack /mpc/gaps /mpc/cmds /mpc/enable /go \
  /svea7/mpc/cmd_json /svea2/mpc/cmd_json /v2v/markers \
  /stefano_a/odometry/local /stefano_a/idm/gap /stefano_a/idm/speed_cap /stefano_a/mpc/cmd \
  /stefano_a/v2v_link_monitor/link_ok   # ... and the same for stefano_b, _c, _d
```

On each SVEA:

```bash
ros2 bag record -s mcap -o bags/lab_<test>_svea7 \
  /self/odometry/local /self/idm/gap /self/idm/speed_cap /self/idm/v_follow /self/mpc/cmd \
  /self/leader/pose /self/v2v_link_monitor/link_ok /svea7/v2v/state_json_local \
  /stefano/v2v/state_json /svea7/mpc/cmd_json /tf /tf_static
```

## 7. What has not been tested yet

Everything here passed offline checks only: unit tests, a fake rclpy for the MPC nodes and the
relay, and dry runs of the launch. Nothing has run on ROS yet. Watch out for:

- the `is_sim:=false follow:=true` branch, and the follower with `is_sim:=false` on the ring;
- the gate fix cf07aea (`self/odom` → `map` inside `v2v_stack.py`);
- the FleetMQ bridge with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`;
- comma-separated topics in the older bridge (`publishTopics`/`subscribeTopics`). The newer
  bridge reads the web app config;
- the relay timing over the real link, and `go_all.py` / `go_relay.py`;
- the MPC with a real car: it uses the identified model (theta 0.18 s, tau 0.33 s) and the real
  car's SpeedMap; check `/self/idm/v_follow` against `/self/mpc/cmd`.

# Multi-vehicle simulation (N cars)

How to run N SVEAs at the same time in simulation on `floor2`. Each car runs its own path
follower and the cars are spread evenly along the path. The cars can drive on the floor2 loop
or on a ring road ("rotonda"), each one alone or following the car in front (IDM over V2V). They
can also have the identified actuation delay of the real car.

All commands are **inside the container**, from `/svea_ws`.

## Quick reference

Every terminal first needs the DDS settings (section 2) and `source install/setup.bash`.

```bash
# --- start N cars (here 7) on the ring, car following, real-car delay, waiting for the start
ros2 launch my_examples floor2.launch.py n_vehicles:=7 track:=ring follow:=true \
    actuation_model:=real wait_for_go:=true use_lidar:=false idm_accel:=0.5 idm_time_gap:=1.0

# --- start all cars together (wait until the last car, svea_g for 7, is up)
ros2 run my_examples go.py 7            # N = number of cars: waits until N cars listen

# --- slow down / stop one car, then give it back
ros2 run my_examples set_speed.py svea_c 0.2 3      # svea_c at 0.2 m/s for 3 s, then normal
ros2 run my_examples set_speed.py svea_c 0 2        # stop for 2 s, then restart
ros2 run my_examples set_speed.py svea_c 0.3        # 0.3 m/s until changed again
ros2 run my_examples set_speed.py svea_c -1         # back to normal
ros2 run my_examples set_speed.py svea_c 0.2 3 30   # the same as the first, but in 30 s

# --- cut the V2V sent by svea_c for 3 s: svea_d loses its leader and (Yuhao's rule) stops
ros2 service call /svea_c/v2v_gate/drop_comms std_srvs/srv/Trigger

# --- look at things
ros2 topic echo /svea_c/idm/gap                     # gap to the car in front [m]
ros2 topic hz /team3/v2v/state_json                 # V2V: 10 Hz per car (70 Hz with 7 cars)

# --- whole experiment with a bag + plot (about 3 min, uses ROS_DOMAIN_ID 77)
bash src/my_examples/analysis/ring_test.sh 7 svea_c 0.2 3 my_run idm_accel:=0.5 idm_time_gap:=1.0
python3 src/my_examples/analysis/ring_waves.py src/my_examples/analysis/bags/my_run
```

Car names: `svea_a`, `svea_b`, … in launch order (`svea_g` is the 7th). With `follow:=true`
car i follows car i−1; `svea_a` leads, and on the ring it follows the last car.

What `set_speed` means depends on the follower:

| Launch | Follower | `set_speed` value |
|---|---|---|
| without `follow` | `static_path_follower.py` | new speed **command** (sim: the car settles at about command / 1.27) |
| `follow:=true` | `static_path_follower_yuhao.py` | **cap** on the real speed (the IDM can still go slower) |

Gotchas:
- `go.py` without a number only waits for the first car: with N cars use `go.py N`, otherwise
  some cars miss the start.
- Without `wait_for_go:=true` every car starts as soon as its node is up, and the spacing
  becomes random.
- `ros2 param set ... target_velocity` does nothing: the nodes read parameters only at startup.
  Use `set_speed`.
- Starting any ROS process (`set_speed`, `ros2 topic echo`, Foxglove connecting) briefly delays
  the messages of every car. With the ghost-jam settings that alone can start a jam. Start the tools
  before `/go`, or give `set_speed` a delay.

## 1. Get the code and build

The changes are on the branch `nikita_week_4` (see "What changed" below).

```bash
git fetch && git checkout nikita_week_4
colcon build --packages-select svea_core my_examples
source install/setup.bash
```

Rebuild after every pull: the launch files run from `install/`, not from `src/`.

## 2. DDS settings (required)

The default DDS settings of our image do not work with many processes: from about 3 cars on,
some nodes do not see each other (missing nodes, cars stuck at `(0, 0)`, lights not visible).

**In every new terminal**, before any `ros2` command:

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

Only the first time after setting them (old daemon and old shared-memory files):

```bash
ros2 daemon stop
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
```

Shortcut: run this once after `util/run`, and every terminal opened later with `util/exec`
gets the variables automatically (it is lost when the container stops):

```bash
echo 'export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4' >> /etc/bash.bashrc
```

> `SUBNET` uses multicast on the network. In the lab, also set your own domain in every
> terminal (e.g. `export ROS_DOMAIN_ID=42`), otherwise you may see the nodes of other teams.

## 3. Launch

Full setup (lights, acceleration estimator, simulated LiDAR):

```bash
ros2 launch my_examples floor2.launch.py n_vehicles:=5
```

Light setup, only the cars driving (use it for many cars / performance tests):

```bash
ros2 launch my_examples floor2.launch.py n_vehicles:=10 \
    lights:=false use_acc_estimator:=false use_lidar:=false
```

| Argument | Default | Meaning |
|---|---|---|
| `n_vehicles` | `1` | number of cars. `1` = old behaviour (`svea_a` at `initial_pose_*`). `>1` = `svea_a`, `svea_b`, ... spread along the path |
| `lights` | `true` | start the two traffic lights |
| `use_acc_estimator` | `true` | one `acc_estimator` per car |
| `use_lidar` | `true` | one `sim_lidar` per car (the follower does not use it) |
| `use_foxglove` | `true` | start `foxglove_bridge` |
| `vehicle_names` | `''` | car names, comma separated (e.g. `nichita_a,nichita_b`); sets `n_vehicles`. Cars on two PCs: see [fleetmq_two_pcs.md](fleetmq_two_pcs.md) |
| `speed_mode`, `target_velocity`, ... | as before | same for every car |

### Ring road ("rotonda") for the ghost-jam demo

`track:=ring` puts the cars on a circle in the middle corridor of floor2 instead of the loop:
centre (1.2, 3.0), radius 2.5 m, 15.7 m per lap, counter-clockwise, cars evenly spaced.
(The largest circle with about 1 m from the walls has radius 2.9 m; the tables of the corridor
have to be moved away in the real room.)

```bash
# terminal 1
ros2 launch my_examples floor2.launch.py n_vehicles:=7 track:=ring actuation_model:=real \
    wait_for_go:=true use_acc_estimator:=false use_lidar:=false target_velocity:=0.8
# terminal 2, when the last car (svea_g) is up: start all cars together
ros2 run my_examples go.py 7
```

| Argument | Default | Meaning |
|---|---|---|
| `track` | `loop` | `ring` = the circle above |
| `ring_center_x`, `ring_center_y`, `ring_radius` | `1.2`, `3.0`, `2.5` | move / resize the ring (e.g. to fit the real room) |

With `track:=ring` the traffic lights are not started (they stand on the loop) and the follower
does not stop for occupied cells of the map (`map_obstacle_stop:=false`): the map has some
clutter (chairs, people during mapping) on the ring. Use `wait_for_go:=true` + `go.py N`:
otherwise each car starts as soon as its node is up and the spacing is random.
`go.py N` waits until N nodes listen to `/go` (before, it sent after the first one).

**Disturbance on one car** (slow down / stop, then restart), from another terminal:

```bash
ros2 run my_examples set_speed.py svea_c 0.2 3   # svea_c at 0.2 m/s for 3 s, then back to normal
ros2 run my_examples set_speed.py svea_c 0 2     # stop for 2 s, then restart
ros2 run my_examples set_speed.py svea_c 0.3     # stays at 0.3 until changed again
ros2 run my_examples set_speed.py svea_c -1      # back to target_velocity
```

It publishes `std_msgs/Float32` on `/<car>/set_speed` (also usable with `ros2 topic pub`):
`>= 0` = new speed command, `< 0` = back to `target_velocity`. Works on the loop too.
(`ros2 param set ... target_velocity` does **not** work: rosonic reads parameters only at startup.)

Checked with N = 7 (`actuation_model:=real`, `target_velocity:=0.8`): all cars at 0.65 m/s,
distance from the circle ≤ 0.12 m, spacing 2.0–2.4 m. Without `follow:=true` the cars drive
at a constant speed and do not see each other.

### Car following (IDM over V2V) and ghost jam

`follow:=true` makes every car follow the car in front with the IDM of
`static_path_follower_yuhao.py`. The leader data travel over V2V, as on the real cars.

**Who follows whom** (printed by the launch file): car i follows car i−1. `svea_a` leads; on
the ring the chain is closed, so `svea_a` follows the last car. The cars are placed in this
order: `svea_b` starts behind `svea_a`, and so on.

**Nodes per car** (namespace `/svea_X`):

| Node | Does |
|---|---|
| `static_path_follower` (Yuhao's) | pure pursuit + IDM on `leader/*`; without a leader it drives alone (`minimum_time`) |
| `v2v` (`v2v_stack.py` = gate + receiver + link monitor in one process) | gate: own odometry → JSON on `/team3/v2v/state_json` (`vehicle_id` = car name); receiver: keeps only the JSON of its leader (`leader_id`) → `leader/pose`, `leader/velocity`, `leader/acc`; monitor: `v2v_link_monitor/link_ok` |
| `acc_estimator` | `estimated_acc`, sent in the JSON |

All cars publish on the same JSON topic with the agreed protocol. A car only needs to know its
leader's *name*, not where the leader runs. If a bridge (FleetMQ / Zenoh) carries
`/team3/v2v/state_json`, the leader can be on another PC or be a real SVEA without changing the
follower. For experiments, keep all cars on one PC: then every pair of cars has the same,
almost zero, V2V delay, and all cars use one clock.

IDM: a = 1.0, b = 1.0, s0 = 0.5 m, v0 = `target_velocity` (the real speed: the speed map is
applied), T = `idm_time_gap`. The gap is measured **along the path** (arc length) and **bumper
to bumper** (SVEA length 0.586 m).

```bash
# terminal 1 (7 cars, ghost jam)
ros2 launch my_examples floor2.launch.py n_vehicles:=7 track:=ring follow:=true \
    actuation_model:=real wait_for_go:=true use_lidar:=false idm_accel:=0.5 idm_time_gap:=1.0
# terminal 2, when the last car (svea_g) is up
ros2 run my_examples go.py 7
# terminal 3, after ~15 s at constant speed: svea_c at 0.2 m/s for 3 s
ros2 run my_examples set_speed.py svea_c 0.2 3
```

| Argument | Default | Meaning |
|---|---|---|
| `follow` | `false` | car following with IDM + V2V (Yuhao's follower) |
| `idm_time_gap` | `1.5` | IDM desired time gap T [s] |
| `idm_accel` | `1.0` | IDM maximum acceleration a [m/s²] (Yuhao's value: 1.0) |
| `target_velocity` | `1.2` | IDM desired speed v0 [m/s] (real speed) |

With `follow:=true`, `set_speed` is a **cap on the real speed** of the car, not a command. To
make the disturbance happen at an exact time, start it early with a delay:
`set_speed.py svea_c 0.2 3 30` = in 30 s. Starting a ROS process makes a burst of DDS
discovery that briefly delays the V2V messages of every car. With a delay, that burst happens
long before the disturbance.

**Results** (7 cars, `actuation_model:=real`, v0 = 1.2 m/s, `svea_c` capped at 0.2 m/s for 3 s;
`analysis/ring_test.sh` + `analysis/ring_waves.py`):

| a | T | before | after the disturbance |
|---|---|---|---|
| 1.0 | 1.5 s | 0.69 m/s, gap 1.6 m | the wave goes back along the ring and gets weaker at every car (lowest speeds 0.19, 0.20, 0.25, 0.29, 0.33, 0.38, 0.43); gone in ~30 s |
| 1.0 | 0.8 s | 0.95 m/s, gap 1.6 m | every car stops once, but the flow becomes uniform again after ~30–60 s (a long transient, **not** a lasting jam) |
| **0.5** | **1.0 s** | 0.87 m/s, gap 1.6 m | **ghost jam**: every car stops at each pass of the wave; it keeps going for the whole recording (140 s, same amplitude); smallest gap 0.23 m, no collision |

With Yuhao's acceleration (a = 1.0) the uniform flow always comes back, whatever T is. Only
with a "lazy" acceleration (a ≤ 0.7) does the stop-and-go stay. Even then the ring is
**metastable**:
- a small disturbance (0.8 m/s for 1 s) dies out;
- a strong one (0.2 m/s for 3 s) locks the traffic into a lasting jam.

Real traffic does the same: the jam needs a trigger above a threshold. With 7 cars on this short
ring we never found a setting where any small noise grows by itself.

| a = 1.0, T = 1.5 s: the wave dies out | a = 0.5, T = 1.0 s: lasting ghost jam |
|---|---|
| ![](ring_ghost_jam/ring_7_T15_wave_dies_out.png) | ![](ring_ghost_jam/ring_7_a05_T10_ghost_jam.png) |

Offline scan (`analysis/ring_scan.py`, no ROS, a few seconds; it matches ROS). For 7 cars and
v0 = 1.2 m/s, after svea_c at 0.2 m/s for 3 s, the speed oscillation 150–200 s later
(std [m/s]; * = jam still there):

| a \ T | 1.5 s | 1.0 s | 0.8 s | 0.5 s |
|---|---|---|---|---|
| 1.0 | 0.00 | 0.00 | 0.00 | 0.00 |
| 0.7 | 0.00 | 0.00 | 0.35* | 0.42* |
| 0.5 | 0.00 | 0.39* | 0.43* | 0.47* |
| 0.3 | 0.35* | 0.44* | 0.46* | 0.49* |

Watch out: look at least **2 minutes** after the disturbance. With a = 1.0, T = 0.8 s the
stop-and-go lasts tens of seconds before dying out.

```bash
# inside the container: whole test + plot (about 4 min; T_AFTER = seconds recorded after the disturbance)
T_AFTER=150 bash src/my_examples/analysis/ring_test.sh 7 svea_c 0.2 3 ring_7_jam idm_accel:=0.5 idm_time_gap:=1.0
python3 src/my_examples/analysis/ring_waves.py src/my_examples/analysis/bags/ring_7_jam
```

Topics for the metrics, per car: `odometry/local` (speed), `idm/gap` (bumper-to-bumper gap used
by the IDM, −1 = no leader), `idm/v_des` (desired speed, before the speed map),
`idm/speed_cap` (active `set_speed`, −1 = none), `v2v_link_monitor/link_ok`.
In Foxglove: a Plot panel with `/svea_*/odometry/local.twist.twist.linear.x` shows the wave.

### Actuation delay (dead time + lag of the real car)

By default the simulated car reacts at once to the speed command (`actuation_model:=ideal`,
the original simulator). With `actuation_model:=real` it gets the longitudinal model identified
on the real car with the step tests (`analysis/step_fit.py`, values in
`svea_core/models/actuation.py`, `IDENTIFIED`):

```
v_target(t) = u(t - theta)                       speed command, delayed
dv/dt       = clip((v_target - v) / tau, -1.3, 2.0)
```

| Value | `real` | `ideal` | Override |
|---|---|---|---|
| dead time while moving `theta` | 0.18 s | 0 | `dead_time:=<s>` |
| dead time from standstill | 0.36 s | 0 | `dead_time_still:=<s>` |
| time constant `tau` | 0.33 s | 0.10 s | `speed_tau:=<s>` |
| braking / acceleration limit | 1.3 / 2.0 m/s² | 2.0 / 2.0 | - |

The delay is also our model of a **human reaction time**: e.g. a driver with 0.8 s reaction:
`actuation_model:=real dead_time:=0.8 dead_time_still:=0.8`. Only the speed is delayed, the
steering is not. The same arguments exist in `step_test.launch.py` and `svea.launch.py`.
At startup each `sim_svea` logs the model it uses (`actuation real: dead time 0.18 s ...`).

```bash
ros2 launch my_examples floor2.launch.py n_vehicles:=5 actuation_model:=real
```

The simulator also publishes `mavros/wheel_odometry/velocity` (true speed, like the encoders of
the real car), so `step_fit.py` works on simulation bags without changes.

**Check it** (see "Verify the actuation delay" below).

**Startup is slow:** about 15-20 s per car (the nodes start one after the other).
Wait until the last car (`svea_e` for N=5, `svea_j` for N=10) prints `Running...`.

## 4. Check that everything runs

```bash
ros2 node list | wc -l
```

| Setup | Expected nodes |
|---|---|
| full | `9 × N + 5` (e.g. 32 for N=3) |
| light | `6 × N + 3` (e.g. 63 for N=10) |

If the number is lower or changes between runs, the DDS settings of step 2 are missing.

Rates of the last car (here N=10):

```bash
ros2 topic hz /svea_j/odometry/local                 # nominal 40 Hz
ros2 topic hz /svea_j/mavros/manual_control/send     # nominal 20 Hz
```

Ignore the first values: `topic hz` averages from its start.

### Verify the actuation delay

**1. Offline, no ROS (a few seconds):** steps through the model, fit with `step_fit.py`.

```bash
cd src/my_examples/analysis && python3 check_actuation.py     # must end with "ALL OK"
```

**2. In simulation, the same step test as on the real car:** if the fit gives back the values
of the table above, the simulator behaves like the identified car.

```bash
# terminal 1: stack only
ros2 launch my_examples step_test.launch.py is_sim:=true start_test:=false actuation_model:=real
# terminal 2: record
ros2 bag record -s mcap -o bags/step_small_steps_sim_real \
    -e '/svea_a/(step/.*|odometry/local|mavros/wheel_odometry/velocity)'
# terminal 3: the test (about 27 s), then Ctrl-C the recorder
ros2 run my_examples step_test.py --ros-args -r __ns:=/svea_a -p localization/base_frame:=svea_a/base_link \
    -p program:=small_steps -p cycles:=1 -p wait_for_go:=false -p follow_path:=true
# fit (repeat with program:=low_map for more steps from standstill)
cd src/my_examples/analysis && python3 step_fit.py bags/step_small_steps_sim_real --out sim_real
```

Measured on 2026-11-23 (small_steps + low_map, one cycle each):

| | theta up from still | theta up moving | theta down | tau |
|---|---|---|---|---|
| model `real` | 0.36 | 0.18 | 0.18 | 0.33 |
| sim `real`, fitted | 0.38 | 0.18 | 0.20 | 0.33 |
| sim `ideal`, fitted | 0.02 | 0.02 | 0.01 | 0.09 |

**All in one (bags + slide figures):** in the container, from `/svea_ws`:

```bash
bash src/my_examples/analysis/sim_step_tests.sh 01     # about 4 min, 4 bags step_*_sim_{ideal,real}_01
python3 team3_docs/sim_delay/make_figures.py 01         # figures in team3_docs/sim_delay/
```

(`team3_docs` is not mounted in the container: copy the folder in with `docker cp`, or run the
script on the host with `pip install mcap mcap-ros2-support`.)

The extra 0.02 s is one simulation step (40 Hz) plus the ROS path controller → simulator.
The **static map** (steady speed for a command) is still the simulator's `v = u / 1.27`, not
the real one: use `SpeedMap.for_vehicle(is_sim)` as before.

## 5. Foxglove

Import the layout `foxglove/Floor2 Pure Pursuit.json` (Layouts → Import from file), or in your
3D panel enable the topic **`/vehicle_markers`**: one orange box + name label per car.
Per-car topics: `/svea_X/fillet_path`, `/svea_X/past_path`, `/svea_X/scan`.

Foxglove errors like `Failed to retrieve parameters from node ...` are harmless: with many
nodes the parameter requests time out. Topics and markers still arrive.

## 6. Performance reference

Measured on a laptop with WSL2 limited to 6 cores and 7.8 GB RAM, light setup:

| N | odometry | control | CPU |
|---|---|---|---|
| 10 | 36.5 / 40 Hz | 18.6 / 20 Hz | 6 cores at 100 % |

- The limit is the **CPU** (about 20 Python processes for N=10), not the RAM.
- For experiments and metrics use **N ≤ 5**: with a saturated CPU the simulation adds its own
  delay and jitter, which would pollute gap / string-stability measurements.
- More cores for WSL: in `C:\Users\<user>\.wslconfig` set `[wsl2]` `processors=<threads - 2>`
  and `memory=10GB`, then `wsl --shutdown` in PowerShell and restart Docker Desktop.

## 7. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| Nodes missing in `ros2 node list`, different at every run | DDS discovery with `LOCALHOST` | step 2 in **every** terminal |
| A car sits at `(0, 0)` off the path and does not move | its follower never got odometry (same DDS problem) | step 2 |
| `RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed` | shared-memory transport | step 2 + remove `/dev/shm/fastrtps_*` |
| Cars stop near the light positions with `lights:=false` | fixed in this branch (unknown light = no stop) | rebuild `my_examples` |
| Cars leave the path after one lap | fixed in this branch (`is_looping` in pure pursuit) | rebuild `my_examples` |
| Very slow / cars jerky | CPU saturated | fewer cars, light setup, more cores for WSL |

## 8. What changed (for review)

`my_examples`
- `launch/floor2.launch.py`: `n_vehicles`, `use_acc_estimator`, `use_lidar`; poses spread along
  the path; sets `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` by default for the launched nodes.
- `my_examples/controllers/pure_pursuit.py`: `is_looping=True` now wraps the look-ahead around the
  closed path. Before, after one lap the controller finished and the car went straight.
  Default `False`, so `step_test.py` is unchanged.
- `scripts/static_path_follower.py`: car marker on `/vehicle_markers`; the `lights=...` log only
  with `verbose:=true`; unknown light state no longer means red; obstacle check vectorised.

`svea_core` (shared code, behaviour on the real car unchanged)
- `svea_core/interfaces/localization.py`: the TF listener is created only when a transform is
  really needed. Before, every follower received the `/tf` of all cars (cost grows with N²).
- `scripts/sim_svea.py`: one `/tf` message per step instead of two; the control timeout now uses
  the full time (before it compared only whole seconds and zeroed the command at every new second).
- `launch/simulation.launch.py`, `launch/svea.launch.py`: `use_lidar` also switches off `sim_lidar`.
- `svea_core/models/actuation.py` (new): `SpeedActuator`, dead time (longer from standstill) +
  first-order lag + acceleration limits, no ROS; `IDENTIFIED` holds the real-car values.
- `scripts/sim_svea.py`: speed goes through `SpeedActuator` (`actuation_model`, `dead_time`,
  `dead_time_still`, `speed_tau`); `ideal` (default) is the same as the old `Bicycle4DWithESC`.
  Publishes `mavros/wheel_odometry/velocity`. Launch arguments passed through `simulation`,
  `svea`, `floor2` and `step_test` launch files.

`my_examples` (ring road)
- `my_examples/path_utils.py`: `circle_path()`.
- `scripts/static_path_follower.py`: `ring` ([cx, cy, r], r > 0 = drive on the circle),
  `map_obstacle_stop`.
- `launch/floor2.launch.py`: `track`, `ring_center_x/y`, `ring_radius`; poses on the ring.
- `scripts/go.py`: optional number of listeners to wait for.
- `scripts/static_path_follower.py`: `<ns>/set_speed` topic; `scripts/set_speed.py` (new) sends it.

`my_examples` (car following, N cars)
- `scripts/static_path_follower_yuhao.py`. The defaults keep Yuhao's 2-car setup.
  - New parameters: `leader_pose_topic`, `leader_vel_topic`, `leader_acc_topic` and
    `link_ok_topic` (relative = in the car's namespace), `gap_mode` (`euclidean` | `path`),
    `car_length`, `time_gap`, `use_lights`, `ring`, `map_obstacle_stop`.
  - `set_speed` cap, `/vehicle_markers`, and the topics `idm/gap`, `idm/v_des`, `idm/speed_cap`.
  - Runs with rclpy's `EventsExecutor`.
  - Fix: the IDM integrated the *command* (speed × 1.27 in sim) as if it were the speed; it now
    integrates the desired speed, and the speed map is applied after.
- `scripts/v2v_receiver.py`: `leader_id`, which keeps only that vehicle from the shared JSON topic.
- `scripts/v2v_gate.py`: the tf listener is created only when the odometry is not in `map`
  (real car). Before, every gate received the `/tf` of all cars.
- `scripts/v2v_stack.py` (new): gate + receiver + monitor in one process, `EventsExecutor`.
- `scripts/acc_estimator.py`: `EventsExecutor`.
- `launch/floor2.launch.py`: `follow`, `idm_time_gap`; car i follows car i−1 (ring closed);
  the poses are reversed so that car i starts behind car i−1.
- `scripts/set_speed.py`: optional delay.
- `analysis/ring_test.sh`, `analysis/ring_waves.py` (new): ring test with a disturbance, and its
  plot and table.
- `analysis/ring_scan.py` (new): the same ring offline (no ROS), to scan N, v0, a and T in seconds.
- `static_path_follower_yuhao.py` `idm_accel` / launch `idm_accel`: IDM acceleration a (default 1.0, as before).

CPU with 7 cars following (6 cores): about 460 % → 210 % after the changes above.

`my_examples/analysis`: `step_fit.py` (from `nikita_week_3`) and `check_actuation.py` (offline check).

`foxglove/Floor2 Pure Pursuit.json`: `/vehicle_markers` enabled in the 3D panel.

## Notes for the team: what we did and why

**1. Actuation delay in the simulator.** The step tests on svea7 (week 3) gave:
- a dead time of 0.18 s while moving and 0.36 s from standstill;
- a first-order lag τ = 0.33 s, with braking limited to 1.3 m/s².

`actuation_model:=real` puts exactly this into `sim_svea.py` (`svea_core/models/actuation.py`).
It is needed for platooning:
- string stability depends on the delay;
- the delay also stands for the reaction time of a human driver;
- an MPC tuned on an ideal simulator would be too optimistic.

Checked by running the same step programs in the simulator and fitting them with `step_fit.py`
(section "Verify the actuation delay").

**2. Ring road.** A circle in the middle corridor (centre (1.2, 3.0), R = 2.5 m, 15.7 m). It is
the classic ghost-jam setup (Sugiyama 2008): a closed road with no bottleneck, so any jam
comes from the car-following itself. For the real room, the corridor tables must be moved, and
the ring can be moved or resized with `ring_center_x/y` and `ring_radius`.

**3. Car following for N cars, built on Yuhao's IDM follower.** The structure is the one we
want on the real cars:
- every car sends its state in the inter-team JSON on one topic;
- every follower picks its leader by `vehicle_id`.

So moving a leader to another PC or to a real SVEA only needs a bridge (FleetMQ / Zenoh) for
`/team3/v2v/state_json`; the follower does not change. For baselines and metrics we keep all
cars on **one PC**. Across PCs the V2V delay would differ from pair to pair (0 ms on the same
PC, tens to hundreds of ms through the network), and each PC would run its own clock.

**4. The simulator must not add disturbances of its own.** With 7 cars the CPU was saturated
and the odometry had gaps of up to 0.6 s. That alone started jams before the planned
disturbance. Fixes:
- fewer processes (`v2v_stack.py`);
- no useless `/tf` subscriptions;
- the lighter rclpy `EventsExecutor`.

Rule for experiments: N ≤ 7, `use_lidar:=false`, no Foxglove while recording a bag, and
check `ring_waves.py`'s table (`link lost` must be 0 after `/go`).

**5. Ghost jam reproduced.** Whether the traffic goes back to uniform flow after one car slows
down depends on the IDM acceleration a, on the time gap T and on the density (number of cars
on the ring):

| Cars | v0 | a | T | What happens after one car slows down (0.2 m/s for 3 s) |
|---|---|---|---|---|
| 7 | 1.2 m/s | 1.0 | 1.5 s | the wave dies out at every car |
| 7 | 1.2 m/s | 1.0 | 0.8 s | the cars stop once, then uniform flow again after ~30–60 s |
| 7 | 1.2 m/s | 0.5 | 1.0 s | **lasting stop-and-go wave** (ghost jam), checked for 140 s |
| 5 | 0.8–1.2 m/s | 1.0 | ≥ 0.7 s | always dies out (gap too large, close to free flow) |

First version of these notes (corrected): "T = 0.8 s gives a lasting jam" was wrong. The run
was only 50 s long, and the stop-and-go was a long transient that dies out (seen in the
simulation by Nichita, then confirmed with 300 s runs). The jam lasts only with a lower a.

For the baseline (IDM) vs. the next controller (MPC), use 7 cars, v0 = 1.2 m/s, a = 0.5 m/s²,
T = 1.0 s, and the same disturbance (`svea_c` 0.2 m/s for 3 s, `ring_test.sh`). There the IDM
fails clearly, so an improvement is easy to see. a = 0.5 is also a plausible "lazy human
driver". The traffic is metastable: small disturbances die out, a strong one starts a lasting
jam. So report the size of the disturbance with every result.

**6. Changes to Yuhao's follower** (the defaults keep his 2-car setup):
- leader topics are parameters;
- the gap is measured along the path and bumper to bumper (before: straight line between
  centres);
- `set_speed`, ring and markers;
- a bug fixed: the IDM used the *command* (×1.27 in sim) as its own speed.

Still open, to discuss with Yuhao:
- the IDM uses its own desired speed, not the measured one;
- when `link_ok` is false the car brakes to 0 at once.

**Metrics already available per car**, in the bag of `ring_test.sh`:

| Topic | Gives |
|---|---|
| `odometry/local` | speed |
| `idm/gap` | gap |
| `idm/v_des` | desired speed |
| `idm/speed_cap` | when the disturbance was applied |
| `v2v_link_monitor/link_ok` | V2V link state |

From these, the baseline metrics: minimum gap, speed drop per car (amplification = string
stability), time to recover, and the oscillation of the speed.

## Known limits

- No collisions between cars, and `sim_lidar` does not see the other cars.
- Car following: when `link_ok` goes false, Yuhao's follower stops the car at once (command 0).
  This happens only during startup (before `/go`) in the tests above. With a saturated CPU it
  could also happen while driving, and that would itself be a disturbance.
- The IDM integrates its own desired speed (not the measured one) and uses it as the ego speed.
- `/go` and `set_speed` do not cross a FleetMQ/Zenoh bridge (only the JSON topic is meant to):
  across PCs each side needs its own start.

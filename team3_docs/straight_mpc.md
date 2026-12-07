# Straight-track platooning MPC

This guide covers the open-path platoon in the `floor2` simulation, including the IDM baseline,
centralized MPC, traffic lights, bag recording, and plots. Run ROS commands **inside the SVEA
container**, from `/svea_ws`.

## 1. Build the package

The build needs the SVEA Jazzy underlay (`better_launch` is provided there) and the MPC Python
packages (`numpy`, `scipy`, and `osqp`). If those Python packages are missing from the container,
install them as described in the [ring MPC setup](ring_mpc/README.md#1-quick-start-inside-the-container).
For a quick repair in the current container, run:

```bash
pip install --break-system-packages "numpy<2" scipy "osqp<1"
```

Then rebuild and source the workspace as shown below. The repository's `requirements.txt` already
lists these packages; rebuilding the SVEA image keeps the dependencies across container recreation.

```bash
cd /svea_ws
source /opt/svea/jazzy/setup.bash
colcon build --packages-select my_examples
source install/setup.bash
```

In each terminal that runs ROS, set the DDS transport variables before starting commands:

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

For multiple cars, use the DDS setup notes in [multi_vehicle_sim.md](multi_vehicle_sim.md#2-dds-settings-required).

## 2. Run an automatic comparison

The runner starts `track:=straight` with traffic lights enabled and the cars in a compact platoon
on one clear straight segment. It waits for all cars, sends `/go`, records an MCAP bag under
`src/my_examples/analysis/bags/`, and makes the plots when the run ends. Startup bumper spacing is
`initial_gap` (default 1.5 m); both IDM and MPC runs use the same spacing.

```bash
# Baseline: IDM car following
bash src/my_examples/analysis/straight_test.sh 5 idm 90 straight_idm

# Centralized straight MPC
bash src/my_examples/analysis/straight_test.sh 5 mpc 90 straight_mpc
```

The arguments are `[vehicle_count] [idm|mpc] [duration_seconds] [run_name] [launch arguments...]`.
Use the same car count, duration, and optional launch parameters for both runs. For example, set
the cruise speed in both runs with `target_velocity:=1.0` and the MPC cruise speed with
`mpc_v_ref:=1.0`. Additional launch arguments can be appended after the run name.

The runner saves a bag at, for example,
`src/my_examples/analysis/bags/straight_mpc`. It writes launch and recording logs alongside the
bag in `bags/logs_<run_name>/`. The plot is saved as `straight_mpc.png` next to the bag.

To switch an MPC run off partway through and let the follower use IDM, set the toggle time and
target before starting the runner:

```bash
TOGGLE_AT=35 TOGGLE_TO=false \
  bash src/my_examples/analysis/straight_test.sh 7 mpc 90 straight_mpc_then_idm
```

Set `TOGGLE_TO=true` to turn MPC on at that time. The MPC node is launched for both toggle cases;
when it is disabled or has no fresh command, `static_path_follower_yuhao.py` falls back to IDM.

## 3. Launch and control by hand

Run the following in a terminal after the DDS setup above. Add `mpc:=false` for the IDM baseline,
or `mpc:=true` for the straight MPC. `mpc_enabled:=false` starts the MPC node in IDM fallback mode,
which is useful when you want to enable it later during the run.

```bash
ros2 launch my_examples floor2.launch.py \
  track:=straight n_vehicles:=5 follow:=true lights:=true \
  actuation_model:=real wait_for_go:=true use_lidar:=false \
  mpc:=true mpc_enabled:=true mpc_v_ref:=1.2 mpc_gap_ref:=1.0
```

Wait for the final vehicle (`svea_e` for five cars), then start the platoon:

```bash
ros2 run my_examples go.py 5
```

Turn MPC on or off at runtime. With `mpc:=false`, there is no centralized MPC node to enable.

```bash
ros2 topic pub --once /mpc/enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /mpc/enable std_msgs/msg/Bool "{data: false}"
```

The centralized node consumes the shared V2V state JSON and each light's state. The light topics
are `/light_a/state` and `/light_b/state` (`std_msgs/msg/String`, values `Rd`, `YG`, `Gr`, `YR`),
with stop marker positions from `LIGHT_POS` in `floor2.launch.py`. Red and yellow states constrain
upstream vehicles at the projected stop line. A split pair has its gap and speed-matching costs
disabled until it is no longer split. The floor2 waypoint route is physically closed; the MPC
unwraps progress across laps while keeping the vehicle chain open, so the leader does not follow
the last vehicle. The follower's existing IDM behavior remains the fallback.

Before interpreting a run as MPC, check that `/mpc/status` exists and that `/mpc/solve_time` is
publishing. If the MPC node fails to import OSQP, each follower automatically uses IDM instead.
The automatic `straight_test.sh ... mpc ...` runner checks for `/mpc/status` and prints the launch
log if the MPC node did not start.

### Robust stop lines (`mpc_robust_stop:=true`)

With the default (`false`) the stop line is a hard bound on the predicted progress. When a car
can no longer stop before it (red at 1.0 m or 0.6 m at 1.2 m/s, or a car stopped 0.4 m before
the line) the QP is primal infeasible at every step, and the node sends `u = v` (or `u = 0`) to
**every** car. `mpc_robust_stop:=true` changes four things (offline checks in
`test/test_straight_mpc.py`):

1. the stop line is soft (slack weight `rho_stop`, default 1e4) and only for the steps after the
   dead time, j >= d+1: the first d predicted positions are already fixed;
2. dilemma zone on yellow (`YR`, going to red): a car with
   `s0 + v*(theta+latency) + v^2/(2*a_dec)` past the stop point goes through, and keeps going if
   the light turns red before it reaches the line;
3. a car is held by a line while its front bumper is before the line (`s0 + L/2 <= line`), at the
   stop point `line - L/2 - stop_buffer`; between the stop point and the line the soft bound keeps
   a stopped car still instead of letting it drive into the red;
4. if the solver fails with no previous plan, or more than `max_fail` (5) times in a row, nothing
   is published: the followers go back to their IDM after `mpc_timeout` (0.3 s).

The node also reads the batched JSON arrays of `v2v_batcher.py` (cars on other machines).

### String stability, some cars only, several machines

The straight MPC takes the same launch arguments as the ring MPC
([ring_mpc/README.md](ring_mpc/README.md) sections 4 and 5b):

- `mpc_string_stab:=off|paper|pf`: the spacing error of car i is
  `s_i - s_0 + i*(gap_ref + L)`, with car 0 as the reference. Cars separated from car 0 by a stop
  line, and cars that are not controlled, have no bound. Offline (`analysis/straight_mpc_sim.py`,
  7 cars, the leader at 0.2 m/s for 3 s): the largest gap error is 1.86 m with the IDM, 0.61 m
  with the MPC, 0.53 m with paper and **0.22 m with pf**.
- `mpc_controlled:=a,b`: MPC on those cars, IDM on the others.
- `mpc_mode`, `mpc_host`, `mpc_vehicles`, `mpc_machines`, `mpc_max_state_age`: cars on several
  machines ([v2v_two_pcs_summary.md](v2v_two_pcs_summary.md) section 7).

### Diagnose a slow leader in a manual run

Your local traffic-light edit sets `RED_TIME` to 12 s. MPC treats red and both yellow phases as
stop states, so it can hold the leader at a light for 16 s of the 21 s cycle while the rear cars
queue behind it.
That is not a follower-catch-up term: car 1 has no preceding vehicle and its speed objective is
independent of the cars behind it. `wait_for_go:=true` also holds every vehicle until `/go` is sent.

To check free-road speed independently of lights and map obstacles, launch with both sources
disabled and set both speed targets to 0.8 m/s:

```bash
ros2 launch my_examples floor2.launch.py \
  track:=straight n_vehicles:=5 follow:=true wait_for_go:=true \
  lights:=false map_obstacle_stop:=false use_lidar:=false \
  target_velocity:=0.8 mpc:=true mpc_enabled:=true mpc_v_ref:=0.8
```

After startup, send `/go` and inspect the leader's speed requests and measured speed:

```bash
ros2 run my_examples go.py 5
ros2 topic echo /svea_a/idm/v_light
ros2 topic echo /svea_a/idm/v_follow
ros2 topic echo /svea_a/idm/v_des
ros2 topic echo /svea_a/mpc/cmd
ros2 topic echo /svea_a/odometry/local
```

`v_light` and `v_follow` show the two candidate limits, `v_des` is what the follower sends after
arbitration, `mpc/cmd` is the MPC request, and odometry is the measured speed. With lights and map
stops disabled, the three requested-speed topics should settle near 0.8 m/s. If `v_des` is near
0.8 but odometry remains near 0.3, the limit is downstream in actuation; if `v_follow` or
`mpc/cmd` is low, inspect `/mpc/status`, `/mpc/max_slack`, and the reported light states. Re-enable
lights and map stops after this check.

Useful launch parameters:

| Parameter | Default | Meaning |
|---|---:|---|
| `mpc` | `false` | Start the centralized straight MPC when `track:=straight` and `follow:=true` |
| `mpc_enabled` | `true` | Initial state of the `/mpc/enable` toggle |
| `mpc_v_ref` | `1.2` | MPC target speed in m/s |
| `mpc_gap_ref` | `1.5` | Desired bumper gap in m |
| `initial_gap` | `1.5` | Startup bumper gap for the straight-track platoon in m |
| `mpc_horizon` | `40` | Prediction horizon in 0.1 s steps |
| `mpc_latency` | `0.0` | Additional modeled command latency in seconds |
| `target_velocity` | `1.2` | Follower/IDM cruise speed in m/s; keep matched between comparison runs |
| `lights` | `true` | Start the traffic-light nodes |
| `map_obstacle_stop` | `true` | Stop followers near occupied map cells; disable for the isolated speed check above |

The primary MPC diagnostics are `/mpc/status`, `/mpc/solve_time` (ms), `/mpc/max_slack` (m),
`/mpc/gaps`, and `/mpc/cmds`. Commands to each car are published on `/<car>/mpc/cmd`.

## 4. Record a manual run and plot it

Start a bag recorder in a separate terminal before `/go`:

```bash
ros2 bag record -s mcap -o src/my_examples/analysis/bags/straight_manual \
  -e '/svea_[a-z]/(odometry/local|idm/.*|mpc/cmd)|/mpc/.*|/light_[a-z]/(state|time_left)'
```

Stop recording with Ctrl+C, then plot the recorded run:

```bash
python3 src/my_examples/analysis/straight_waves.py \
  src/my_examples/analysis/bags/straight_manual
```

The figure contains path-progress versus time (with stop lines and red/yellow intervals), speeds,
bumper gaps, and MPC solve-time/slack diagnostics when present. Override the output filename with
`--out`:

```bash
python3 src/my_examples/analysis/straight_waves.py \
  src/my_examples/analysis/bags/straight_manual --out /tmp/straight_manual.png
```


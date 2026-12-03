# Straight-track platooning MPC

This guide covers the open-path platoon in the `floor2` simulation, including the IDM baseline,
centralized MPC, traffic lights, bag recording, and plots. Run ROS commands **inside the SVEA
container**, from `/svea_ws`.

## 1. Build the package

The build needs the SVEA Jazzy underlay (`better_launch` is provided there) and the MPC Python
packages (`numpy`, `scipy`, and `osqp`). If those Python packages are missing from the container,
install them as described in the [ring MPC setup](ring_mpc/README.md#1-quick-start-inside-the-container).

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

The runner starts `track:=straight` with traffic lights enabled, waits for all cars, sends `/go`,
records an MCAP bag under `src/my_examples/analysis/bags/`, and makes the plots when the run ends.

```bash
# Baseline: IDM car following
bash src/my_examples/analysis/straight_test.sh 7 idm 90 straight_idm

# Centralized straight MPC
bash src/my_examples/analysis/straight_test.sh 7 mpc 90 straight_mpc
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
  mpc:=true mpc_enabled:=true mpc_v_ref:=1.2 mpc_gap_ref:=1.5
```

Wait for the final vehicle (`svea_g` for seven cars), then start the platoon:

```bash
ros2 run my_examples go.py 7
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

Useful launch parameters:

| Parameter | Default | Meaning |
|---|---:|---|
| `mpc` | `false` | Start the centralized straight MPC when `track:=straight` and `follow:=true` |
| `mpc_enabled` | `true` | Initial state of the `/mpc/enable` toggle |
| `mpc_v_ref` | `1.2` | MPC target speed in m/s |
| `mpc_gap_ref` | `1.5` | Desired bumper gap in m |
| `mpc_horizon` | `40` | Prediction horizon in 0.1 s steps |
| `mpc_latency` | `0.0` | Additional modeled command latency in seconds |
| `target_velocity` | `1.2` | Follower/IDM cruise speed in m/s; keep matched between comparison runs |
| `lights` | `true` | Start the traffic-light nodes |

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


# Red-to-green traffic-light run guide

This guide runs the Week 5 IDM red-to-green scenario on the `floor2` loop. The automated runner
queues the cars at `light_a`, starts only that light, records an MCAP, retries `/go`, and waits for
every car to clear the stop line before plotting. Run the ROS commands inside the SVEA container,
from `/svea_ws`.

## 1. Build and source

The scenario adds launch arguments for fixed light timings and a queued start pose, so rebuild both
packages and source the workspace:

```bash
cd /svea_ws
source /opt/svea/jazzy/setup.bash
colcon build --packages-select el2425 my_examples
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

The MPC run also needs SciPy and OSQP. If `straight_mpc_node` reports a missing solver import,
install compatible versions in the container (the workspace pins NumPy below 2):

```bash
python3 -m pip install --break-system-packages "scipy<1.16" "osqp<1"
```

## 2. Run the experiment

```bash
bash src/my_examples/analysis/red_green_test.sh red_green_idm_01
```

The optional arguments are `[run_name] [vehicle_count] [idm|mpc]`; the defaults are five vehicles
and IDM. The IDM run uses the Week 5 parameters:

| Setting | Value |
|---|---:|
| Track / following | `loop`, IDM followers |
| Actuation model | `real` |
| Target speed | 1.2 m/s |
| Leader speed cap | 1.0 m/s |
| IDM time gap / acceleration | 0.8 s / 1.0 m/s² |
| Initial bumper gap | 1.7 m |
| Light | `light_a` only; alpha 0 s |
| Red / yellow / green | 20 s / 2 s / 5 s |

The script waits for all car topics and for a red phase with at least 17 seconds remaining. It sends
repeated `/go` messages for eight seconds, then monitors progress until all vehicle bodies have
cleared the light. It can take more than one green phase for the queue to pass. It exits with an
error if a car does not clear within the timeout. Do not run `go.py` separately for this scenario.

To run the same signal scenario with the centralized straight platoon MPC, pass `mpc` as the third
argument:

```bash
bash src/my_examples/analysis/red_green_test.sh red_green_mpc_01 5 mpc
```

This selects `track:=straight`, seeds the cars in the same queue at `light_a`, and uses the same
`1.2 m/s` desired speed and `1.7 m` bumper gap as the IDM run. The speed-tracking weight is raised
to 1.5, predecessor speed matching is reduced to 0.75, and the command-change penalty is reduced
to 4.0 so followers can accelerate sooner. The MPC safety settings remain `d_min=0.3 m` and
`h_safe=0.4 s`; the plotter also reports measured minimum bumper gap, safety margin, solver status,
and maximum gap slack. The saved plot is labelled MPC and uses the same speed traces and phase
shading. Build the MPC package first as in section 1.

## 3. Find the bag and plot

The runner records the odometry, `light_a` phase, and scenario events in:

```text
src/my_examples/analysis/bags/<run_name>/
```

It then saves the speed plot beside the bag as `<run_name>.png` and prints each vehicle's light
clearance time. Red, yellow-transition, and green phases are shaded behind all vehicle speed traces;
the plot also marks `/go` and the first green onset. Launch and bag-recorder logs are in
`src/my_examples/analysis/bags/logs_<run_name>/`.

To regenerate the figure from a recorded bag:

```bash
python3 src/my_examples/analysis/red_green_plot.py \
  src/my_examples/analysis/bags/red_green_idm_01
```

Choose a new run name for each repetition. If the requested name already exists, the runner adds a
`_retryN` suffix and preserves the earlier bag and logs. A fresh launch is made automatically for
every run.

## 4. Check an incomplete run

If the runner reports that a vehicle did not clear the light, inspect the plot and logs. Confirm
that `light_a` is publishing state and time-left messages, all expected `/go` subscribers appeared,
and the cars started in a queue before the stop line. The runner publishes `go`, `green`, `end`, or
`timeout` on `/scenario/event`; these events are included in the MCAP.

## 5. Record the IDM and MPC runs in Foxglove

For a screen recording, launch the simulation by hand so Foxglove can connect before the scenario
starts. Run the IDM and MPC experiments one at a time; stop the first launch with `Ctrl+C` before
starting the second. These commands use the same five-car setup and red/green timings as the
automated run. The MPC command matches the useful `red_green_mpc_02` settings.

In every terminal inside the SVEA container, source ROS and the workspace and set the DDS
environment:

```bash
cd /svea_ws
source /opt/svea/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

### IDM recording

In terminal 1, start the five-car IDM simulation with Foxglove bridge enabled:

```bash
ros2 launch my_examples floor2.launch.py \
  track:=loop n_vehicles:=5 follow:=true actuation_model:=real \
  wait_for_go:=true use_foxglove:=true use_lidar:=false \
  lights:=true light_count:=1 light_alpha:=0.0 \
  light_red_time:=20.0 light_yellow_time:=2.0 light_green_time:=5.0 \
  start_at_light:=true light_stand_off:=0.60 spacing:=1.7 \
  target_velocity:=1.2 idm_time_gap:=0.8 idm_accel:=1.0 \
  lead_strategy:=minimum_time map_obstacle_stop:=false mpc:=false
```

Connect Foxglove to `ws://localhost:8765` (or `ws://<container-host-ip>:8765` if Foxglove runs on a
different computer). Start screen recording and arrange the panels before triggering the scenario.
Useful live topics are `/svea_a/odometry/local` through `/svea_e/odometry/local`,
`/light_a/state`, `/light_a/time_left`, and `/scenario/event`.
In a Plot panel, add each odometry `twist.twist.linear.x` field to compare car speeds; a 3D panel can
show the vehicle markers and traffic light while they queue and cross.

In terminal 2, run the same scenario driver used by the automated runner. It waits for the red
phase, applies the leader's 1.0 m/s cap, repeats `/go` for eight seconds, and exits after all cars
clear `light_a`:

```bash
python3 src/my_examples/analysis/red_green_scenario.py \
  --cars 5 --leader-cap 1.0 --red-min-left 17 \
  --phase-timeout 90 --go-repeat 0.5 --go-duration 8 --run-timeout 150
```

### MPC recording

After the IDM launch has stopped, start the MPC simulation in terminal 1. Keep Foxglove connected
or reconnect to the bridge, then start a fresh screen recording before running the scenario in
terminal 2.

```bash
ros2 launch my_examples floor2.launch.py \
  track:=straight n_vehicles:=5 follow:=true actuation_model:=real \
  wait_for_go:=true use_foxglove:=true use_lidar:=false \
  lights:=true light_count:=1 light_alpha:=0.0 \
  light_red_time:=20.0 light_yellow_time:=2.0 light_green_time:=5.0 \
  start_at_light:=true light_stand_off:=0.60 spacing:=1.7 \
  target_velocity:=1.2 idm_time_gap:=0.8 idm_accel:=1.0 \
  lead_strategy:=minimum_time map_obstacle_stop:=false \
  mpc:=true mpc_enabled:=true mpc_v_ref:=1.2 mpc_gap_ref:=1.7 \
  mpc_q_v:=1.5 mpc_q_g:=0.5 mpc_q_dv:=0.75 mpc_r_du:=4.0 \
  mpc_rho1:=1000.0 mpc_rho2:=1000.0
```

In terminal 2, run the same scenario command again:

```bash
python3 src/my_examples/analysis/red_green_scenario.py \
  --cars 5 --leader-cap 1.0 --red-min-left 17 \
  --phase-timeout 90 --go-repeat 0.5 --go-duration 8 --run-timeout 150
```

For the MPC video, add `/mpc/status`, `/mpc/solve_time`, `/mpc/max_slack`, `/mpc/gaps`, and
`/mpc/cmds` to Foxglove. The speed fields are `twist.twist.linear.x` under each car's
`/odometry/local` topic. The traffic signal state values are `Rd` (red), `YG` (red-to-green
yellow), `Gr` (green), and `YR` (green-to-red yellow). The scenario emits `go`, `green`, and `end`
events on `/scenario/event` for timing cues in the recording.

The scenario command exits when all five cars clear the light. Then stop the simulation with
`Ctrl+C` in terminal 1. Do not launch the IDM and MPC stacks together: both use the same car and
traffic-light topic names.

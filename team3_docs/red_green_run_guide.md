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

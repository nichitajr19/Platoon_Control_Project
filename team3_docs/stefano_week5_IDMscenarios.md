# IDM baseline: scenarios, tools and parameters

Baseline for the cooperative longitudinal MPC: every car follows the car ahead with the IDM, in the multi-vehicle simulator (5 cars on the floor2 loop). The same launch settings, scenario runners and metric scripts are meant to be reused for the MPC, so that the two controllers are compared under identical conditions. Simulation only.

## Files

| File | Where | What it does |
|---|---|---|
| `scenario_runner.py` | `src/my_examples/scripts/` | Drives the leader through **hard brake** or **stop-and-go**: caps its speed with `/svea_a/set_speed`, publishes the events on `/scenario/event` (`brake_on`, `brake_off`, `low_on`, `high_on`, `end`). |
| `red_green_runner.py` | `src/my_examples/scripts/` | **Red → green**: waits for the followers and for a fresh red on `light_a`, then publishes `/go` itself. Events: `go`, `green`, `end`. Do not run `go.py` for this scenario. |
| `mcap_min.py` | `src/my_examples/analysis/` | Small MCAP reader (no ROS needed) used by the evaluation scripts. |
| `eval_platoon.py` | `src/my_examples/analysis/` | Metrics for hard brake and stop-and-go from a rosbag. |
| `eval_red_green.py` | `src/my_examples/analysis/` | Metrics for red → green from a rosbag. |
| `floor2.launch.py` | `src/my_examples/launch/` | Modified: all cars use `strategy: IDM`, new `spacing` argument (initial gap), lights started with `alpha=0.0`. |
| `traffic_light.py` | `el2425` package | Modified: fixed durations, no randomness (see below). |

Build after adding the scripts (they must be executable):

```bash
chmod +x src/team3/src/my_examples/scripts/*.py
colcon build --symlink-install
source install/setup.bash
```

If the build fails with `can't copy '.../speed_policy.py'`, remove the stale build folder: `rm -rf build/my_examples install/my_examples` and build again.

## Parameters

**Launch** (same for all scenarios):

```bash
ros2 launch my_examples floor2.launch.py n_vehicles:=5 follow:=true actuation_model:=real \
    wait_for_go:=true use_lidar:=false lights:=false spacing:=1.7 idm_time_gap:=0.8
```

For red → green use `lights:=true` instead of `lights:=false`.

| Parameter | Value | Meaning |
|---|---|---|
| `n_vehicles` | 5 | cars on the floor2 loop (56.18 m) |
| `follow` | true | car i follows car i-1 with the IDM over the shared V2V messages |
| `actuation_model` | real | speed actuator with identified dead time (0.18 / 0.36 s), lag (0.33 s) and acceleration limits (-1.3 / +2.0 m/s²) |
| `spacing` | 1.7 m | initial bumper-to-bumper gap |
| `idm_time_gap` (T) | 0.8 s | IDM time gap (default 1.5 s) |
| `wait_for_go` | true | cars wait for `/go` |
| `lights` | false / true | traffic lights off (hard brake, stop-and-go) / on (red → green) |

**IDM** (`static_path_follower_yuhao.py`): `idm_accel` a = 1.0 m/s², comfortable deceleration b = 1.0 m/s², minimum distance s0 = 0.5 m, desired speed v0 = `target_velocity` = 1.2 m/s, car length 0.586 m, gap measured along the path, bumper to bumper. The leader's speed is capped at **1.0 m/s** by the runner, which gives an equilibrium gap of about 1.8 m for T = 0.8 s.

**Traffic lights** (`traffic_light.py`, el2425): `RED_TIME = 20 s`, `YELLOW_TIME = 2 s`, `GREEN_TIME = 5 s`, `alpha = 0` (no random jitter; the launch passes `alpha=0.0`). Fixed durations make the runs repeatable. Two lights: A (stop line at s = 8.04 m) and B (7.5 m further, same phase). The follower treats yellow after green as go.

**Scenarios** (all with the leader capped at 1.0 m/s):

| Scenario | Command | Settings |
|---|---|---|
| Hard brake | `scenario_runner.py hard_brake --pulses 3 --period 30` | leader stopped (0 m/s) for 2 s, 3 pulses, 15 s settling before the first, 30 s window per pulse |
| Stop-and-go | `scenario_runner.py stop_and_go` | leader alternates 0.4 and 1.0 m/s, 8 s per phase, 6 cycles |
| Red → green | `red_green_runner.py` | 5 cars queued at light A, starts at a fresh red (`--min-left 17`), ends 45 s after `/go` |

Hard brake and stop-and-go: start the runner, then `ros2 run my_examples go.py 6` (5 cars + the runner). Red → green: start only the runner.

## How to run a scenario

1. Launch (above), wait until the last car is up.
2. Record, in another terminal:
   ```bash
   ros2 bag record -s mcap -o bags/<name> -e '/svea_./odometry/local|/scenario/event'
   ```
   For red → green add the lights: `-e '/svea_./odometry/local|/scenario/event|/light_./state'`.
3. Start the runner (and `go.py 6` where needed). Stop the bag with Ctrl+C after the `end` event.
4. Evaluate, from `/svea_ws`:
   ```bash
   python3 src/team3/src/my_examples/analysis/eval_platoon.py bags/hard_brake_idm_01 --smin 0.5
   python3 src/team3/src/my_examples/analysis/eval_platoon.py bags/stop_and_go_idm_01 --smin 0.5 --skip 2
   python3 src/team3/src/my_examples/analysis/eval_red_green.py bags/red_green_idm_01 --smin 0.5
   ```
   Each script prints the metrics and saves `<bag>_metrics.json` and `<bag>_metrics.png` next to the bag. Copy the bag folder out of the container with `docker cp` before the container is removed. Do not commit `.mcap` files.

A relaunch is needed for every repetition (the cars have moved).

## Metrics

All distances are along the path and bumper to bumper (path distance minus the car length 0.586 m). Minimum distance: **0.5 m**. Speed is smoothed with a 0.25 s moving average before differentiating, identically for every controller.

| Metric | Definition | Scenario |
|---|---|---|
| min gap | smallest gap over all pairs and time in the window | all |
| ∫a² dt | integral of the squared acceleration of each car over the window, summed over the 5 cars | all |
| recovery time | from the release of the leader until all cars are within 0.15 m/s of their pre-disturbance cruise speed | hard brake |
| string ratio | oscillation amplitude of a car divided by that of the car ahead, (max − min)/2 per cycle; the reported value is the largest ratio over the cars, averaged over the cycles (above 1 = amplification) | stop-and-go |
| end-to-end | amplitude of the last car divided by that of the leader (the product of the car-to-car ratios) | stop-and-go |
| throughput | cars that cross the stop line of light A while it is green or yellow-after-green, out of 5 | red → green |
| clearance | green onset until the last car that got through crosses the line; plus `queue clearance`: until the last of all cars crosses, and the number of greens needed | red → green |
| start-up delay | delay with which each car starts moving (> 0.1 m/s) after the car ahead; the mean over the 4 followers | red → green |
| red violations | a car crossing the line while light A is red or yellow-before-green | red → green |

Hard brake: the string ratio is not meaningful (every car stops). Stop-and-go: the first 2 of 6 cycles are the transient and are left out of the mean (`--skip 2`).

## IDM baseline results (T = 0.8 s, spacing 1.7 m, 5 cars)

| Scenario | Metric | IDM |
|---|---|---|
| Hard brake (3 pulses) | min gap | 0.42 m |
| | ∫a² dt | 5.75 |
| | recovery time | 8 s |
| Stop-and-go (cycles 3 to 6) | string ratio (max) | 1.18 |
| | end-to-end | 1.39 |
| | min gap | 0.53 m |
| | ∫a² dt | 2.34 |

## Result files

Metrics and plots of the baseline runs are in `src/my_examples/analysis/tests_IDM/`
(one `_metrics.json` with all numbers and one `_metrics.png` per scenario):

| Scenario | Files |
|---|---|
| Hard brake | `hard_brake_idm_01_metrics.json`, `hard_brake_idm_01_metrics.png` |
| Stop-and-go | `stop_and_go_idm_01_metrics.json`, `stop_and_go_idm_01_metrics.png` |
| Red → green | `red_green_idm_01_metrics.json`, `red_green_idm_01_metrics.png` |

They are produced by `eval_platoon.py` / `eval_red_green.py` from the rosbags
`hard_brake_idm_01`, `stop_and_go_idm_01` and `red_green_idm_01` (not committed). Re-running the
scripts on a new bag overwrites the files with the same name, so use a different bag name for
a new run (e.g. `..._idm_02`, `..._mpc_01`).
| Red → green | throughput | 3 of 5 cars in the first green |
| | queue clearance | 33 s, 2 greens |
| | start-up delay | +1.6 s per car |
| | min gap in the queue | 0.29 m |
| | ∫a² dt | 4.48 |
| | red violations | 0 |

# Simulation Test Protocol (Week 2, Eco-Drive)

Common procedure to test the speed controllers in simulation, so that results
from different people and different controllers can be compared.

**Principle: everything that is "environment" or "measurement" is the same for
everyone. Only the speed controller changes.**

## 1. What is fixed

| Item | Value |
|---|---|
| Map and path | `floor2`, `POINTS = [-2.3, -7.1, 10.5, 11.7, 5.7, 15.0, -7.3, -4.3]`, fillet radius 1.5 m (as in `my_examples/launch/floor2.launch.py`) |
| Start pose | `x = -2.31`, `y = -6.49`, `yaw = 0.96` |
| Traffic lights | `light_a` at `(1.97, -0.83)`, `light_b` at `(6.23, 5.43)` (stop line positions) |
| Light timing | `el2425/scripts/traffic_light.py` **unmodified**: red 5 s, yellow 2 s, green 5 s, alpha = 1 |
| Speed limit | 1.2 m/s (command limit of the controller) |
| Lateral control | default pure pursuit (a different lateral controller changes the path and the lap time) |
| Simulator | `svea_core` from `main`, unmodified (speed noise included) |
| Acceleration measurement | `acc_estimator` node, `cutoff_hz = 1.0` |
| Recorded topics | list in section 4 |
| Length of a run | at least **5 complete laps** |
| Lap line | the point of the path closest to the start pose |
| Start | the car waits for `/go`, which is sent **after** the recording has started |
| Analysis | `my_examples/analysis/eval_run.py` (write down the Git commit you used) |

Check that the traffic light is unmodified (no output means OK):

```bash
git diff --stat -- src/el2425
```

## 2. What is free

The speed controller: its logic (min time, min energy, IDM, ...) and its own
parameters (`a_acc`, `a_dec`, margins, ...). Write them in the run notes.

Requirements for your controller node:

- it runs in the `svea_a` namespace (topics `/svea_a/...`);
- it does not move before receiving `/go` (`std_msgs/msg/Empty`);
- it uses the lights `light_a` and `light_b` at the positions above.

## 3. Runs to do

| Run | Who | Purpose |
|---|---|---|
| Baseline: `constant` at 1.2 m/s, ignores the lights | once, anyone | reference time; checks that red light crossings are detected |
| Your controller, 5 laps | everyone | the comparison |

## 4. Procedure

All commands inside the container, workspace sourced.

**1. Clean start.** No leftover processes from previous runs:

```bash
ros2 node list
```

Every name must appear once. If not, stop everything (or restart the container).

**2. Launch** (example with `my_examples`; lights and `acc_estimator` are started by the launch file):

```bash
ros2 launch my_examples floor2.launch.py speed_mode:=min_time wait_for_go:=true \
  initial_pose_x:=-2.31 initial_pose_y:=-6.49 initial_pose_a:=0.96
```

Baseline run: `speed_mode:=constant target_velocity:=1.2` instead of `speed_mode:=min_time`.

If you use your own launch file, it must start the same lights
(`ros2 launch el2425 traffic_light.xml name:=light_a pos_x:=1.97 pos_y:=-0.83`, same for `light_b`)
and the acceleration estimator:

```bash
ros2 run my_examples acc_estimator.py --ros-args -r __ns:=/svea_a -p cutoff_hz:=1.0
```

**3. Start the recording** (second terminal):

```bash
cd /svea_ws/src/my_examples/analysis
mkdir -p bags
ros2 bag record -s mcap -o bags/<controller>_sim_<nn> \
  /svea_a/odometry/local /svea_a/estimated_acc /svea_a/mavros/manual_control/send \
  /light_a/state /light_a/time_left /light_b/state /light_b/time_left
```

**4. Go** (third terminal), a few seconds after the recording started:

```bash
ros2 topic pub --once /go std_msgs/msg/Empty "{}"
```

**5. Wait for at least 5 complete laps** (the car passes the start position 5
times after leaving it; about 6-7 minutes). Then stop the recording with
`Ctrl+C`, then the launch with `Ctrl+C`. Never use `Ctrl+Z`.

**6. Write the notes** in `bags/<controller>_sim_<nn>.txt`:

```text
controller: min_time
parameters: a_acc=1.0 a_dec=1.0 stop_margin=0.5 v_max=1.2
git commit: <output of git rev-parse --short HEAD>
date: 2026-11-05
remarks: ...
```

Bags are **not** committed to Git (`analysis/bags/` is in `.gitignore`). Share
them through a shared folder if needed; commit only metrics and plots.

## 5. Analysis

```bash
cd /svea_ws/src/my_examples
python3 analysis/eval_run.py analysis/bags/<controller>_sim_<nn>
```

Metrics, computed on the first 5 complete laps:

| Metric | Meaning |
|---|---|
| Lap time `T` (mean ± std) | time between two passes on the lap line; first lap starts at the first motion |
| `int(a^2) dt` per lap | energy proxy: motor losses grow with current squared, i.e. with acceleration squared |
| `max abs(a)` | acceleration peak (comfort, battery stress) |
| Stops | number of times the car stops |
| Red light crossings | crossings of a stop line while the light is `Rd` or `YG`; must be **0** |

The plot `<bag>_report.png` shows speed (measured and commanded), acceleration
and the light phases.

Notes on the simulator, valid for every controller:

- the commanded speed is divided by 1.27 in the simulator and the command is
  limited to 1.2 m/s, so the real top speed is about 0.95 m/s;
- noise (std 0.05 m/s) is added to the applied speed, so the car moves slightly
  even with a zero command.

# Multi-vehicle simulation (N cars)

How to run N SVEAs at the same time in simulation on `floor2`, each one following the
path with its own `static_path_follower`. The cars are spread evenly along the path.

All commands are **inside the container**, from `/svea_ws`.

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
| `speed_mode`, `target_velocity`, ... | as before | same for every car |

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

`foxglove/Floor2 Pure Pursuit.json`: `/vehicle_markers` enabled in the 3D panel.

## Known limits

- No collisions between cars, and `sim_lidar` does not see the other cars.
- The IDM follower (`static_path_follower_yuhao.py`) and the V2V nodes still use `svea_b` as a
  fixed leader and one shared JSON topic: they are not N-car ready yet.

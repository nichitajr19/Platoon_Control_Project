# Speed Step Test on the Real Car

Goal: identify the longitudinal model of the SVEA (delay, acceleration limit,
static gain `v_real / v_cmd`) **in the operating range of the ACC**. The first
test (Week 2) only had steps from and to standstill, with large commands (0.6,
0.9, 1.2). This test adds:

| Program | What it measures | Duration (2 cycles) |
|---|---|---|
| `small_steps` | delay and dynamics **while moving**: 0.3 → 0.5 → 0.7 → 0.5 → 0.3 → 0.6 → 0.4, 3 s each | 51 s, about 30 m |
| `low_map` | dead zone and gain at low speed: 0.1 … 0.5 from standstill | 73 s, about 20 m |
| `brake` | maximum deceleration: 0.7 → 0, and 0.7 → −0.3 (with `allow_negative:=true`) | 41 s, about 20 m |
| `legacy` | the original test (rest → `v_step` → rest) | 14 s |
| `custom` | any list `levels:="0.2,0.4,0.6"`, each held `t_hold` s | — |

Speeds are **commands**. The real car goes about 1.3–1.6 times faster
(0.7 → about 1.05 m/s). Commands above 0.9 are clipped by the node
(`-p max_cmd:=1.2` to repeat the old 1.2 steps).

With `follow_path:=true` the car steers with pure pursuit along the floor2 path
(one lap is 55 m, the node stops at the end of two laps), so long programs
fit in the room. The speed is open loop: the node sends exactly the schedule.

Topic names: on the real car the namespace is **`self`**, in simulation it is
**`svea_a`**. The commands below are for the real car; for the simulation
replace `self` with `svea_a` and use `is_sim:=true`.

---

## 0. At home: dry run in simulation

Do this once before going to the car, to check that the build and the commands
work. Inside the container on your PC:

```bash
cd /svea_ws
colcon build --symlink-install --packages-select my_examples
source install/setup.bash
```

Terminal 1, start the simulator only (no test node):

```bash
ros2 launch my_examples step_test.launch.py is_sim:=true start_test:=false
```

Terminal 2, start the test node (it waits for `/go`):

```bash
ros2 run my_examples step_test.py --ros-args -r __ns:=/svea_a \
  -p localization/base_frame:=svea_a/base_link \
  -p program:=small_steps -p follow_path:=true
```

Terminal 3, recording (see section 3; replace `self` with `svea_a`), then go:

```bash
ros2 run my_examples go.py
```

In Foxglove plot `/svea_a/step/v_cmd` and `/svea_a/step/v_meas`. The car
should follow the path and change speed at every segment.

---

## 1. On the car: connect and build

Open a terminal on the car the usual way (FleetMQ). Replace `<repo>` with the
folder of the repository on the car (find it with `ls ~`). On the car, outside
the container:

```bash
cd ~/<repo>
git fetch
git checkout <your_branch>          # e.g. main, or your week branch
git pull
docker ps                     # is the container already running?
```

If the container runs, open a terminal in it with `util/exec`; otherwise start
it with `util/run`. Then, inside the container:

```bash
cd /svea_ws
colcon build --symlink-install --packages-select my_examples
source install/setup.bash
```

You need **4 terminals** in the container (for each one: open a terminal on
the car, then `cd ~/<repo> && util/exec`, then `source /svea_ws/install/setup.bash`):

| Terminal | Content |
|---|---|
| T1 | SVEA stack (stays on for the whole session) |
| T2 | rosbag |
| T3 | test node (one run per program) |
| T4 | `/go` and checks |

---

## 2. T1: start the stack

Put the car at the start pose of floor2 (same as Week 1), then:

```bash
ros2 launch my_examples step_test.launch.py is_sim:=false start_test:=false \
  initial_pose_x:=-2.31 initial_pose_y:=-6.49 initial_pose_a:=0.96
```

This starts the SVEA stack, the localization and `acc_estimator`, but **no**
test node: the car does not move. Leave it running. Between runs you do not
need to put the car back at the start, because localization keeps working.

Checks in T4:

```bash
ros2 topic list | grep -E "wheel_odometry|odometry/local|manual_control|imu/data|battery|estimated_acc"
ros2 topic hz /self/odometry/local                # should be about 10-50 Hz
ros2 topic echo --once /self/mavros/battery | grep voltage    # write it in the notes
```

---

## 3. T2: start the recording

Record **before** starting the test node. Each program gets its own bag.

```bash
cd /svea_ws/src/my_examples/analysis
mkdir -p bags
ros2 bag record -s mcap -o bags/step_small_steps_real_01 \
  -e '/self/(step/.*|odometry/local|mavros/wheel_odometry/.*|mavros/manual_control/send|mavros/imu/data|mavros/battery|estimated_acc|filtered_speed)'
```

`-e` is a regular expression, so topics that do not exist on this car are
simply skipped. What is recorded and why:

| Topic | Why |
|---|---|
| `/self/step/v_cmd` | commanded speed [m/s] (the input of the model) |
| `/self/step/segment` | index of the active segment, to cut the bag into steps |
| `/self/step/v_meas` | speed from localization, as seen by the controllers |
| `/self/odometry/local` | EKF output (pose and speed), with header stamps |
| `/self/mavros/wheel_odometry/...` | **raw encoder speed**: separates the actuator delay from the EKF delay |
| `/self/mavros/manual_control/send` | what is really sent to the low-level interface (20 Hz) |
| `/self/mavros/imu/data` | measured acceleration, to check the acceleration limit |
| `/self/mavros/battery` | battery voltage (the gain depends on it) |
| `/self/estimated_acc`, `/self/filtered_speed` | outputs of `acc_estimator` |

Change the bag name for every run: `step_<program>_real_<nn>`.

---

## 4. T3: run one program

The node waits for `/go`, so it can be started while the recording runs.

```bash
# A. small steps while moving (the most important)
ros2 run my_examples step_test.py --ros-args -r __ns:=/self \
  -p program:=small_steps -p follow_path:=true -p cycles:=2
```

Then in T4:

```bash
ros2 run my_examples go.py
```

T3 prints every segment change and finally `finished: stop the bag with Ctrl+C`.
Then:

1. `Ctrl+C` in T2 (bag);
2. `Ctrl+C` in T3 (test node);
3. write the notes (section 6);
4. start a new bag with a new name and the next program.

Other programs (same procedure, only the command in T3 changes):

```bash
# B. low speed map
ros2 run my_examples step_test.py --ros-args -r __ns:=/self \
  -p program:=low_map -p follow_path:=true -p cycles:=2

# C. braking, first without the negative command
ros2 run my_examples step_test.py --ros-args -r __ns:=/self \
  -p program:=brake -p follow_path:=true -p cycles:=2

# C2. braking with a negative command (ONLY after C went well, see safety)
ros2 run my_examples step_test.py --ros-args -r __ns:=/self \
  -p program:=brake -p follow_path:=true -p cycles:=1 -p allow_negative:=true

# custom levels, e.g. to repeat a step
ros2 run my_examples step_test.py --ros-args -r __ns:=/self \
  -p program:=custom -p levels:="[0.4, 0.6, 0.4]" -p t_hold:=3.0 -p follow_path:=true
```

Suggested order: `legacy` with `v_step:=0.3` (short check that the steering
works on the real car) → `small_steps` → `low_map` → `brake` → `brake` with
`allow_negative`. If time is left, repeat `small_steps` at the end: the
difference with the first run shows the effect of the battery.

---

## 5. Safety

- **Start with the short check** (`legacy`, `v_step:=0.3`, `cycles:=1`) and
  watch that pure pursuit follows the path. If the localization is wrong, the
  car steers off the path: stop.
- Someone stays near the car, with the remote controller if you use one in the lab.
- `Ctrl+C` on the test node stops the publication of commands. **Check
  during the first run** what the car does when the commands stop (it should
  stop; if it keeps the last command, lift it).
- `allow_negative:=true` sends −0.3 for 1 s: depending on the ESC it brakes
  or starts to reverse. Do it only with free space behind the car.
- Free space along the path: `small_steps` runs about 30 m with peaks at about 1 m/s.

---

## 6. Notes for each bag

File `bags/<bag_name>.txt` (on the car, next to the bag):

```text
program: small_steps   cycles: 2   follow_path: true   allow_negative: false
car: svea<N>
battery: 7.9 V at start, 7.7 V at end
git commit: <output of git rev-parse --short HEAD>
date: 2026-11-xx
remarks: ...
```

---

## 7. Copy the bags to your PC

The folder `src/` of the repository is mounted in the container, so a bag saved
in `/svea_ws/src/my_examples/analysis/bags` inside the container is on the car
at `~/<repo>/src/my_examples/analysis/bags`.

The bags go through GitHub on your branch `<name>_bags` (e.g. `nikita_bags`), which holds all your
real car bags, so they never end up in the code branches. `analysis/bags/` is
in `.gitignore`, hence the `-f`.

On the car, **outside the container**, after the last run (stop all the
nodes first: changing branch changes the files the container sees):

```bash
cd ~/<repo>
git fetch origin
git switch <name>_bags        # first time ever: git switch -c <name>_bags, and skip git pull
git pull
git add -f src/my_examples/analysis/bags/step_*
git commit -m "Real car bags: speed step test"
git push origin <name>_bags
git switch <your_branch>                           # back to the code branch
```

When you switch back, git removes the step bags from the working tree of the
car (they are tracked only in `<name>_bags`). That is fine: they are on GitHub.

On your PC (WSL, in the repository), take the bag files **without** changing
branch and without adding them to the index:

```bash
cd ~/projects/team3
git fetch origin <name>_bags
git restore --source origin/<name>_bags -- src/my_examples/analysis/bags
ls src/my_examples/analysis/bags
```

`git status` stays clean, because the folder is ignored.

Limits: GitHub refuses files over 100 MB. One program records a few MB, so this
is fine; do not add long bags with the lidar.

Check on the PC (inside the container, the folder is the same):

```bash
ros2 bag info /svea_ws/src/my_examples/analysis/bags/step_small_steps_real_01
```

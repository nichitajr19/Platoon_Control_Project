# Week 1 Cheat Sheet

A pure pursuit controller that follows the waypoint path of `floor2.launch.py`
with rounded corners (fillet radius 1.5 m, always on). It publishes the signed
cross-track error on the `tracking_error` topic.

## 1. Enter the container

```bash
docker attach svea          # attach to the main terminal
docker exec -it svea bash   # open a new terminal in the container
util/exec                   # same as above, using the repo helper script
docker ps                   # list running containers
```

All commands below are run **inside the container**.

## 2. Build

```bash
colcon build --symlink-install                              # all packages
colcon build --symlink-install --packages-select my_examples  # only my_examples
source install/setup.bash
```

- ROS 2 runs the *installed* files, not the ones in `src/`, so build after
  changing code. With `--symlink-install`, edits to existing files usually take
  effect without rebuilding, but new files need a build.
- Run `source install/setup.bash` in every new terminal.

## 3. What happens by default

```bash
ros2 launch my_examples floor2.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `is_sim` | `true` | Simulation, not the real vehicle |
| `ab_test` | `false` | **One** vehicle (`svea_a`) |
| `wait_for_go` | `false` | The vehicle **starts moving immediately**, no `/go` needed |
| `real_ld` | `false` | Original look-ahead distance: `Ld = 0.1·v + 0.6` |
| `target_velocity` | `0.4` | Target speed in m/s |
| `use_foxglove` | `true` | Starts the Foxglove bridge for visualization |
| `initial_pose_x`, `initial_pose_y`, `initial_pose_a` | `-7.4`, `-15.4`, `0.9` | Start pose on the `floor2` map |

The fillet (rounded corners) of the path is always on and has no flag.

## 4. Simulation

```bash
# default: one car, starts immediately, original look-ahead
ros2 launch my_examples floor2.launch.py

# two identical cars: svea_a and svea_b
ros2 launch my_examples floor2.launch.py ab_test:=true

# the car waits for the go signal before moving
ros2 launch my_examples floor2.launch.py wait_for_go:=true

# use the real distance to the target point as look-ahead
# (if false: original look-ahead distance)
ros2 launch my_examples floor2.launch.py real_ld:=true

# change the target speed
ros2 launch my_examples floor2.launch.py target_velocity:=1.0
```

Arguments can be combined, e.g. `ab_test:=true wait_for_go:=true`.
Every argument applies to **all** cars that are started.

## 5. Real vehicle

```bash
ros2 launch my_examples floor2.launch.py is_sim:=False initial_pose_x:=-2.31 initial_pose_y:=-6.49 initial_pose_a:=0.96 target_velocity:=0.7
```

- Set the initial pose to where the car actually is on the map.
- Because `wait_for_go` defaults to `false`, the car starts driving as soon as
  the node is up. For the real vehicle it is safer to add `wait_for_go:=true`
  and send the go signal when everything is clear.

## 6. Go signal

Only has an effect with `wait_for_go:=true`. One message on `/go` starts every
car that is waiting:

```bash
ros2 topic pub --once -w 1 /go std_msgs/msg/Empty "{}"
```

`-w 1` waits until one subscriber is connected before publishing.

## 7. Useful checks

```bash
ros2 topic list | grep svea   # which cars are running
ros2 topic list | grep tracking_error   # find the cross-track error topic
```

# Simulation Test Protocol (Week 2)

Goal: compare our speed controllers under the same conditions.
**Only the speed controller changes. Everything else is the same for everyone.**

## Fixed setup

| Item | Value |
|---|---|
| Map and path | `floor2`, `POINTS = [-2.3, -7.1, 10.5, 11.7, 5.7, 15.0, -7.3, -4.3]`, fillet radius 1.5 m |
| Start pose | `x = -2.31`, `y = -6.49`, `yaw = 0.96` |
| Traffic lights | `light_a` at `(1.97, -0.83)`, `light_b` at `(6.23, 5.43)` |
| Light timing | standard `el2425/scripts/traffic_light.py`, **not modified** (red 5 s, yellow 2 s, green 5 s) |
| Speed limit | 1.2 m/s |
| Lateral control | default pure pursuit |
| Simulator | `svea_core` unmodified |
| Run length | **at least 5 complete laps** (a lap ends when the car passes the start pose again) |

Free: your speed controller and its parameters.

## Procedure

All commands inside the container, workspace sourced.

**1. Check that nothing is left running** from previous runs. Every name must appear only once:

```bash
ros2 node list
```

**2. Start the recording first** (it waits for the topics and records them as soon as they appear):

```bash
cd /svea_ws/src/my_examples/analysis
mkdir -p bags
ros2 bag record -s mcap -o bags/<controller>_sim_<nn> \
  /svea_a/odometry/local /svea_a/estimated_acc /svea_a/mavros/manual_control/send \
  /light_a/state /light_a/time_left /light_b/state /light_b/time_left
```

**3. Launch the simulation with your controller** from the start pose:

```text
initial_pose_x:=-2.31 initial_pose_y:=-6.49 initial_pose_a:=0.96
```

If your launch file does not start them, also start the traffic lights and the acceleration estimator:

```bash
ros2 launch el2425 traffic_light.xml name:=light_a pos_x:=1.97 pos_y:=-0.83
ros2 launch el2425 traffic_light.xml name:=light_b pos_x:=6.23 pos_y:=5.43
ros2 run my_examples acc_estimator.py --ros-args -r __ns:=/svea_a -p cutoff_hz:=1.0
```

**4. Let the car drive at least 5 complete laps**, then stop the recording with `Ctrl+C`, then the launch.
Use `Ctrl+C`, never `Ctrl+Z`.

**5. Write a short note** next to the bag, `bags/<controller>_sim_<nn>.txt`:

```text
controller: <name>
parameters: <your parameters>
git branch and commit: <git rev-parse --abbrev-ref HEAD> <git rev-parse --short HEAD>
remarks: <anything unusual>
```

## What is recorded

| Topic | Content |
|---|---|
| `/svea_a/odometry/local` | position and measured speed |
| `/svea_a/estimated_acc` | filtered acceleration (from `acc_estimator`) |
| `/svea_a/mavros/manual_control/send` | speed and steering command sent to the car |
| `/light_a/state`, `/light_b/state` | light states (`Rd`, `YG`, `Gr`, `YR`) |
| `/light_a/time_left`, `/light_b/time_left` | seconds left in the current light state |

Bags are not committed to Git (`analysis/bags/` is ignored). Share them through a shared folder.

## Notes on the simulator

- The simulator divides the speed command by 1.27 and the command is limited to 1.2 m/s, so the real top speed is about 0.95 m/s.
- Noise (std 0.05 m/s) is added to the applied speed, so the car moves slightly even with a zero command.

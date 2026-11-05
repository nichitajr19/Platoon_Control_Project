## acc_estimator

Estimates the car's acceleration from the measured speed and publishes it, so
everyone measures acceleration **the same way**, whatever controller they use.

**What it does:** reads `<ns>/odometry/local`, takes the derivative of the speed
and smooths it with a first-order low-pass filter (the raw derivative is too
noisy to use).

| Published topic | Content |
|---|---|
| `<ns>/estimated_acc` | filtered acceleration [m/s²] (`std_msgs/Float32`) |
| `<ns>/filtered_speed` | filtered speed [m/s] (`std_msgs/Float32`) |

`<ns>` is the vehicle namespace: `/svea_a` in simulation, `/self` on the real car.

### Setup (once)

Get the latest `main` into your branch, then build in the container:

```bash
git fetch origin
git merge origin/main
```
```bash
cd /svea_ws
colcon build --symlink-install --packages-select my_examples
source install/setup.bash
```

### Run it

With the simulation (or the car) already running, in a new terminal:

```bash
ros2 run my_examples acc_estimator.py --ros-args -r __ns:=/svea_a -p cutoff_hz:=1.0
```

Or add it to your launch file, inside the vehicle group, next to your controller:

```python
bl.node("my_examples", "acc_estimator.py",
        name="acc_estimator",
        params={'cutoff_hz': 1.0})
```

**Keep `cutoff_hz = 1.0`** so that results are comparable.

### Check it works

```bash
ros2 topic hz /svea_a/estimated_acc      # about 40 Hz
```

In Foxglove, add a Plot panel with `/svea_a/estimated_acc.data`. Set the Y axis
to about -1.5 / 1.5 (not starting at 0), otherwise braking (negative values) is hidden.
Expected in simulation: about +0.8 m/s² when accelerating, -0.8 m/s² when braking,
small ripple (±0.2) at constant speed.

### If it does not start

- `Permission denied`: `chmod +x src/my_examples/scripts/acc_estimator.py`
- `python3\r: No such file or directory`: the file has Windows line endings; run
  `sed -i 's/\r$//' src/my_examples/scripts/acc_estimator.py`

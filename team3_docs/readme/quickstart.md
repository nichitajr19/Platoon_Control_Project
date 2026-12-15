# Quick start

[← Back to the main README](../../README.md)

## Environment

Run inside the SVEA container, from `/svea_ws`. In every terminal, set:

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

This is needed with three or more vehicles (see [`team3_docs/multi_vehicle_sim.md`](../multi_vehicle_sim.md)).

The MPC dependencies are:

```bash
pip install --break-system-packages "numpy<2" scipy "osqp<1"
```

unless the container image has already been rebuilt.

## Example: start a seven-vehicle ring experiment

```bash
# Launch seven vehicles with IDM, identified actuation delay and MPC initially disabled
ros2 launch my_examples floor2.launch.py n_vehicles:=7 track:=ring follow:=true \
    actuation_model:=real wait_for_go:=true use_lidar:=false \
    idm_accel:=0.5 idm_time_gap:=1.0 mpc:=true mpc_enabled:=false

# Start all vehicles together
ros2 run my_examples go.py 7

# Apply a 3-second disturbance to one vehicle
ros2 run my_examples set_speed.py svea_c 0.2 3

# Enable the MPC
ros2 topic pub --once /mpc/enable std_msgs/msg/Bool "{data: true}"
```

## Scheduled experiment and offline simulation

Run a complete scheduled experiment, including recording and analysis:

```bash
N=8 bash src/my_examples/analysis/ring_experiment_sim.sh ring_full my_run
```

Offline simulation, without ROS:

```bash
python3 src/my_examples/analysis/ring_mpc_sim.py --plot /tmp/ring_mpc
```

GIF generation is handled by `src/my_examples/analysis/ring_gifs.py`. The lab procedure is documented in [`team3_docs/lab_test_plan.md`](../lab_test_plan.md).

## Repository structure

| Path | Description |
|---|---|
| `src/my_examples/my_examples/` | MPC implementation, speed map and shared helpers |
| `src/my_examples/scripts/` | ROS 2 nodes: path follower, MPC, V2V and experiment runner |
| `src/my_examples/launch/` | Launch files for simulation, ring, V2V, MPC and real vehicles |
| `src/my_examples/experiments/` | Experiment schedules |
| `src/my_examples/analysis/` | Experiment scripts, model fitting, metrics, figures and GIFs |
| `src/svea_core/` | SVEA core and modified simulator actuation model |
| `team3_docs/` | Technical documentation, test plans and figures |

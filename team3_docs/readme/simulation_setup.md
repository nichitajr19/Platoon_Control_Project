# Simulation setup

[← Back to the main README](../../README.md)

## Platform and setup

<p align="center">
  <img src="../media/svea/svea_labeled.svg" width="820" alt="SVEA vehicle components">
</p>

| Component | Setup |
|---|---|
| Vehicles | SVEA, Traxxas TRX-4 1:10 chassis, on-board computer, PX4-based actuation board, LiDAR and wheel encoders |
| Software | ROS 2 Jazzy, Docker, Python and the KTH Smart Mobility Lab SVEA stack |
| Simulation | Up to 10 simulated SVEAs on one PC, with the identified actuation delay |
| Communication | V2V state exchange at 10 Hz; FleetMQ between machines |
| Visualization | Foxglove |
| Optimization | OSQP quadratic-programming solver |
| Data | MCAP recordings, analysed offline with Python |

## Simulation: setup

The experiments use a **2.5 m radius ring road** (15.7 m circumference) in both simulation and lab test, with 7 or 8 vehicles. The ring provides a closed traffic system in which a wave can circulate without a leading or trailing vehicle.

The simulator was modified to reproduce the actuation delay identified on the real SVEA. In the lab experiment, four real vehicles and four simulated vehicles share the same ring coordinates. This allows real and simulated vehicles to follow one another.

<p align="center">
  <img src="../sim_delay/fig1_sim_before_after.png" width="800" alt="Simulator step response before and after adding the identified actuation delay">
</p>

The same speed step in the simulator, before and after the change. Before (grey, dashed), the simulated car followed the command almost instantly, so the IDM never produced a ghost jam. Now (orange) it waits 0.18 s and then rises with a time constant of about 0.32 s, like the real SVEA. Model and comparison with the real car: [System identification and model](system_id_and_model.md#actuation-delay-in-simulation).

## Simulation: test conditions

All comparisons use 7 simulated vehicles with the identified actuation delay. One vehicle is slowed to 0.2 m/s for 3 s; the remaining vehicles use the IDM unless controlled by the MPC. For a fair comparison, the MPC uses the same desired time gap, minimum gap and acceleration limit as the IDM ($h=T$, $a_{\mathrm{acc}}=a$, $d_{\min}=g_0$).

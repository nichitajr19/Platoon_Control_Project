# More simulation and lab results

[← Back to the main README](../../README.md)

Setup and test conditions: [Simulation setup](simulation_setup.md).

## Simulation: full speed profiles

<p align="center">
  <img src="../ring_mpc/vs_idm_ros/idm.png" width="900" alt="IDM speed profiles">
  <img src="../ring_mpc/vs_idm_ros/mpc.png" width="900" alt="MPC speed profiles">
  <img src="../ring_mpc/vs_idm_ros/mpc_pf.png" width="900" alt="MPC with string-stability option">
  <img src="../ring_mpc/vs_idm_ros/mpc_3of7.png" width="900" alt="MPC controlling three of seven vehicles">
  <img src="../ring_mpc/vs_idm_ros/mpc_1of7.png" width="900" alt="MPC controlling one of seven vehicles">
</p>

Detailed metrics: [`team3_docs/ring_mpc/vs_idm_ros/metrics.md`](../ring_mpc/vs_idm_ros/metrics.md).

## Lab: braking disturbance

After a 3-second stop, the IDM produces stop-and-go waves among the real vehicles. The MPC absorbs the disturbance:

| Metric | IDM | MPC |
|---|---:|---:|
| Speed spread | 0.36 m/s | **0.07 m/s** |
| Time stopped | 14% | **1%** |

<p align="center">
  <img src="../media/lab_2026-12-09/full06_brake.png" width="900" alt="Lab vehicle speeds after a three-second braking disturbance">
</p>

## Lab: additional measurements

<p align="center">
  <img src="../media/lab_2026-12-09/startup.png" width="800" alt="Start-up delay at green by queue position">
</p>

With the IDM, the waiting cars start one after the other: each car waits for the gap in front of it to open, so the delay grows by about 1.4 s per position and the eighth car moves only after about 10.7 s. With the MPC, the whole queue starts together: every car moves within 0.5–2.7 s of the green, whatever its position.

## Simulation vs lab

<p align="center">
  <img src="../media/lab_2026-12-09/sim_vs_real_spread.png" width="800" alt="Speed spread in simulation and in the lab, IDM vs MPC, for the three tests">
</p>

The speed spread tells the same story in simulation and in the lab: the IDM stays around 0.35–0.47 m/s in all three tests, while the MPC keeps it below 0.15 m/s. The lab MPC is slightly less uniform than in simulation (0.07–0.08 vs 0.02–0.05 m/s after the brake and in the jam), most likely because of the hardware effects listed below.

<p align="center">
  <img src="../media/lab_2026-12-09/sim_vs_real_stops.png" width="800" alt="Time stopped and start of the last waiting car at green, simulation and lab">
</p>

With the IDM, cars stop more often in simulation (32–67%) than in the lab (15–55%), and the last car at the light starts later (15 s vs 10.6 s). With the MPC the two agree closely: almost no stops outside the light, and the last waiting car starts about 1 s after green in both.

The MPC cruises at 0.9 m/s in simulation and approximately 0.6 m/s in the lab. The difference is most likely because of the hardare effects listed below and due to the fact that we used 7 cars in simulation and 8 (4 real + 4 virtual) in the lab. Two real vehicles maintained large gaps (1.9 m and 2.4 m), reducing the available space for the others.

## Lab: hardware observations

- **Vehicle-specific speed maps:** the same command produced different speeds; reported V2V speeds also had constant scaling errors (approximately 0.6× for SVEA4 and 1.13× for SVEA1). Per-vehicle calibration would address this at the source.
- **Steering differences:** the same path follower produced different tracking behaviour across vehicles.
- **Localization drift:** LiDAR localization drift changed the estimated position along the ring and therefore the gaps used by the controller.
- **Lateral control:** the default lateral controller behaved differently on real vehicles and in simulation.
- **Clock synchronization:** machine clocks differed by up to 0.33 s, making a real vehicle appear approximately 0.4 m ahead to the MPC.
# Platoon Control: damping ghost jams in a fleet of small autonomous cars

Course project for **EL2425 Automatic Control, Project Course** at KTH (autumn 2026), team 3 of 4,
on the [SVEA](https://github.com/KTH-SML/svea) research vehicles (1:10 scale, ROS 2).

**The problem.** One car brakes a little, the car behind reacts late and brakes harder, and a
stop-and-go wave runs backwards through the traffic, even though there is no obstacle ahead
(*ghost jam*, Sugiyama et al. 2008). Our goal is a **centralized MPC** that uses vehicle-to-vehicle
(V2V) communication to damp these waves, compared against a human-like **IDM** baseline.

<!-- 🎬 MEDIA 1 (hero GIF, the most important one): the ring with 7 cars and the jam.
     Convert team3_docs/ring_ghost_jam/ring_ghost_jam.mp4 to a GIF, max ~10 MB, about 800 px wide:
       ffmpeg -i team3_docs/ring_ghost_jam/ring_ghost_jam.mp4 -vf "fps=12,scale=800:-1:flags=lanczos" -loop 0 team3_docs/media/ring_ghost_jam.gif
     Later: replace it with (or add) the same GIF with the MPC, side by side IDM vs MPC. -->
<p align="center">
  <img src="team3_docs/media/ring_ghost_jam.gif" width="700" alt="7 simulated SVEAs on a ring road: a ghost jam forms after one car slows down">
  <br><em>7 cars on a 15.7 m ring, IDM car following over V2V. One car slows down for 3 s: the stop-and-go wave never dies out.</em>
</p>

---

## Roadmap

| Status | Item |
|:---:|---|
| ✅ | Longitudinal model of the real car identified with step tests (dead time, lag, static gain) |
| ✅ | Same actuation delay in the simulator, validated against the real car |
| ✅ | N-car simulation (up to 10 cars) on a ring road, IDM car following over V2V |
| ✅ | Ghost jam reproduced in simulation and IDM baseline metrics |
| ✅ | V2V between cars (inter-team JSON over FleetMQ / Zenoh), tested on real cars |
| 🚧 | **Centralized longitudinal MPC** for all the cars of the ring |
| 🚧 | MPC with the actuation delay in its prediction model |
| ⬜ | **Mixed traffic:** MPC on only some of the cars, the others keep IDM (1/7 … 7/7 controlled) |
| ⬜ | Green-light start: N cars queued at a red light, shorter clearance time than IDM |
| ⬜ | Real-car demo |
| ⬜ | Extra: fall back to LiDAR when V2V is lost or wrong (V2V + LiDAR fusion) |

✅ done · 🚧 in progress · ⬜ planned

---

## Results so far

### 1. The simulator now has the delay of the real car

The SVEA does not react at once to a speed command. Fitted on 36 speed steps of the real car:

| Parameter | Value |
|---|---|
| dead time while moving | 0.18 s |
| dead time from standstill | 0.36 s |
| time constant (first-order lag) | 0.33 s |
| braking limit | 1.3 m/s² |

The original simulator had none of this, so it was too optimistic: an ideal car follows
perfectly, and ghost jams never appear. With `actuation_model:=real` the simulated car follows
the identified model, and its step response matches the real car.

<p align="center">
  <img src="team3_docs/sim_delay/fig2_vs_real_car.png" width="800" alt="Step response of the real car, the old simulator and the new simulator">
</p>

### 2. Ghost jam reproduced on a ring road

7 cars on a ring (radius 2.5 m), each following the car in front with the IDM over V2V,
desired speed 1.2 m/s. At t = 0 one car is slowed to 0.2 m/s for 3 s. In the space-time plot
each line is one car, and dark means slow: the wave travels backwards through the cars.

<p align="center">
  <img src="team3_docs/ring_ghost_jam/ring_spacetime.png" width="900" alt="Space-time diagram for three IDM settings">
</p>

The same three runs as the speed of each car over time (orange: the car that was slowed down):

<p align="center">
  <img src="team3_docs/ring_ghost_jam/ring_speeds.png" width="900" alt="Speed of each car over time for three IDM settings: the wave fades in about 40 s, fades after about 50 s, or never ends">
</p>

- **a = 1.0 m/s², T = 1.5 s: it fades.** Each car brakes a little less than the one ahead,
  and the wave is gone in about 40 s.
- **a = 1.0 m/s², T = 0.8 s: it fades later.** Every car stops once, then after about 50 s
  they all drive at the same speed again.
- **a = 0.5 m/s², T = 1.0 s: it never ends.** The cars keep stopping and restarting about
  every 15 s, still two minutes later (checked over 140 s).

The last case is a lazy human-like driver (a = IDM maximum acceleration, T = desired time
gap). It is the baseline the MPC must beat.

| IDM baseline, 4 runs | before the disturbance | after (jam) |
|---|---|---|
| mean speed | 0.87 m/s | 0.64 m/s (−26 %) |
| flow (cars per minute) | 23.9 | 17.7 (−26 %) |
| time the cars stand still | 0 % | 20 % |
| ∫a² dt per car per minute (comfort / energy) | 0.03 | 2.76 (×90) |
| minimum bumper-to-bumper gap | 1.5 m | 0.2 m |

<p align="center">
  <img src="team3_docs/ring_ghost_jam/ring_metrics_bars.png" width="700" alt="Baseline metrics before and after the disturbance">
</p>

<!-- 🎬 MEDIA 2 (optional): a short video or photo of the real SVEAs, e.g. the step test
     or two cars following each other over V2V. Real hardware is worth more than any plot.
     Put it in team3_docs/media/ and link it here. -->

### 3. The MPC (in progress)

<!-- 📈 MEDIA 3 (when ready): the same space-time plot and bars with the MPC,
     next to the IDM ones; then a plot "metric vs number of MPC-controlled cars". -->

- **Model:** longitudinal only (steering stays with the pure pursuit path follower);
  position, speed and the identified dead time + lag for each car.
- **Problem:** a quadratic program (QP); the constraints are speed, acceleration and
  minimum gap.
- **Mixed traffic:** the literature (Stern et al. 2018) shows that one well-controlled car
  can dissipate the waves of a whole ring. We want to measure how the metrics change with the
  share of controlled cars.

---

## My contributions

The whole team built the project. These are the parts I did:

- **System identification:** step-test programs for the real car, the fit of dead time,
  lag and static gain (`analysis/step_fit.py`), and an inverse speed map for the static gain.
- **Actuation delay in the simulator** (`svea_core/models/actuation.py`, `sim_svea.py`),
  checked against the real car.
- **N-car simulation and ring road:** N cars following each other over the shared V2V JSON,
  synchronized start (`go.py`), disturbances (`set_speed.py`), and fixes so that a
  saturated CPU does not add disturbances of its own.
- **Ghost jam study and baseline metrics:** the experiment script (`ring_test.sh`), the
  space-time plots, and the flow / speed / ∫a² / minimum gap metrics
  (`ring_waves.py`, `ring_metrics.py`).
- **Earlier weeks:** a minimum-time traffic-light speed planner with delay compensation,
  path filleting, the `acc_estimator` node, the evaluation script `eval_run.py`, and a test
  suite for the cooperative ACC with an RSS safety margin.

**Team:** Clemens Faller, Yuhao Gou, Stefano Maurini, Nichita Tabacaru.
The IDM follower is by Yuhao, the V2V nodes and the FleetMQ setup are by Stefano, and the
MPC prototype and LiDAR perception are by Clemens.

---

## Run it

Inside the SVEA container, from `/svea_ws` (setup and DDS settings in
[team3_docs/multi_vehicle_sim.md](team3_docs/multi_vehicle_sim.md)):

```bash
# 7 cars on the ring, IDM over V2V, real-car delay, ghost-jam settings
ros2 launch my_examples floor2.launch.py n_vehicles:=7 track:=ring follow:=true \
    actuation_model:=real wait_for_go:=true use_lidar:=false idm_accel:=0.5 idm_time_gap:=1.0

ros2 run my_examples go.py 7                      # start all the cars together
ros2 run my_examples set_speed.py svea_c 0.2 3    # the disturbance: svea_c at 0.2 m/s for 3 s

# or the whole experiment with a bag and the plot
bash src/my_examples/analysis/ring_test.sh 7 svea_c 0.2 3 my_run idm_accel:=0.5 idm_time_gap:=1.0
python3 src/my_examples/analysis/ring_waves.py src/my_examples/analysis/bags/my_run
```

## Repository layout

| Path | Content |
|---|---|
| `src/my_examples/` | our package: launch files, path follower, IDM follower, V2V nodes |
| `src/my_examples/analysis/` | experiment scripts, step-test fit, metrics and plots |
| `src/svea_core/` | SVEA core (KTH Smart Mobility Lab), with our actuation model in the simulator |
| `team3_docs/` | guides, test protocols, figures and the project plan |
| `src/team3/docs/` | weekly reports and design briefs |

## License and credits

MIT, see [LICENSE](LICENSE). Based on the [SVEA platform](https://github.com/KTH-SML/svea)
by the KTH Smart Mobility Lab.

# Damping ghost jams with a centralized MPC on small autonomous cars

Course project for **EL2425 Automatic Control, Project Course** at KTH (autumn 2026), on the
[SVEA](https://github.com/KTH-SML/svea) research vehicles (1:10 scale, ROS 2). Team 3: Clemens
Faller, Yuhao Gou, Stefano Maurini, Nichita Tabacaru.

<p align="center">
  <img src="team3_docs/media/gifs/hero.gif" width="800" alt="IDM vs MPC on a ring road: the same 3 s slowdown makes a lasting ghost jam with the IDM and fades in 11 s with the MPC">
</p>

One car brakes for 3 s on a ring road. With a human-like driver model (IDM, left) the slowdown
grows into a stop-and-go wave that never ends. A **centralized MPC** that sees every car over
**vehicle-to-vehicle (V2V)** communication (right) absorbs it in 11 s. We tested this in
simulation and in the lab with 4 real SVEAs and 4 simulated cars on the same ring.

| Result | IDM | MPC |
|---|---|---|
| Simulation, 7 cars, after a 3 s slowdown: time stopped | 22 % | **0 %** |
| Simulation: flow (cars passing a point per minute) | 17.4 | **31.3** |
| Simulation: back to uniform flow | never | **11 s** |
| Lab, 4 real + 4 simulated cars: speed spread after a 3 s stop | 0.35 m/s | **0.08 m/s** |
| Lab: time for the queue to start at a green light | ~10 s | **1–1.7 s** |

**Contents:**
[1. The problem](#1-the-problem-ghost-jams) ·
[2. Platform](#2-platform-and-setup) ·
[3. Vehicle model](#3-a-model-of-the-car) ·
[4. IDM baseline](#4-the-baseline-human-like-driving-with-the-idm) ·
[5. V2V](#5-v2v-across-machines) ·
[6. MPC](#6-the-centralized-mpc) ·
[7. Simulation results](#7-results-in-simulation) ·
[8. Lab test](#8-the-lab-test-with-real-sveas) ·
[9. Conclusions](#9-conclusions-and-lessons-learned) ·
[Run it](#run-it)

### My contributions

This was a team project. These are the parts I built:

- **The centralized ring MPC**: formulation, sparse QP on OSQP, ROS 2 node, string-stability and
  mixed-traffic options, the central / replicated multi-machine modes
  ([`ring_mpc.py`](src/my_examples/my_examples/ring_mpc.py),
  [`ring_mpc_node.py`](src/my_examples/scripts/ring_mpc_node.py)).
- **System identification** of the real car (step tests, dead time, lag, static speed map) and
  the **identified actuation delay in the simulator**.
- **The N-car ring scenario**: ring road, N cars following each other over V2V, synchronized
  start, disturbances, ghost-jam study and metrics.
- **V2V across machines**: per-machine topics, the V2V batcher, the bridge started by the launch,
  plans of the central MPC sent to the other machines, clock-offset estimation.
- **The experiment runner and the lab test**: one schedule that switches IDM/MPC, brakes and the
  traffic light on every machine, the lab layout, and all the analysis and figures.

From teammates: the IDM car follower (Yuhao), the first V2V nodes and the FleetMQ setup
(Stefano), the straight-road MPC with traffic lights and the LiDAR perception (Clemens).

---

## 1. The problem: ghost jams

A ghost jam is a traffic jam without a cause. One driver brakes a little; the driver behind
reacts late and brakes harder; the next one harder still. The slowdown travels **backwards**
through the traffic as a stop-and-go wave, long after the first driver is back to normal speed.
Sugiyama et al. (2008) showed it with 22 human drivers on a 230 m ring: with no obstacle at all,
a jam formed within minutes.

Why it matters:

- **Throughput**: in our simulation the flow drops by 26 % and the cars stand still 20 % of the
  time.
- **Energy and comfort**: every stop and restart costs energy; the integral of the squared
  acceleration grows about 90 times.
- **Safety**: the gaps shrink to 0.2 m during the waves.

The wave is a **coordination** problem: no single driver sees it coming. Stern et al. (2018)
showed on a real ring that one well-controlled car can dissipate the waves of about 20 human drivers.
Here we go one step further: a controller that sees **all** the cars through V2V and plans their
speeds together.

## 2. Platform and setup

<p align="center">
  <img src="team3_docs/media/svea/svea_labeled.svg" width="820" alt="Illustration of a SVEA with its components: Hokuyo LiDAR, antennas, ZED Box, battery, power board and Clicker 4, ZED camera, Traxxas TRX-4 chassis">
  <br><em>A SVEA (illustration from photos and the assembly guide).</em>
</p>

| | |
|---|---|
| **Cars** | SVEA: Traxxas TRX-4 1:10 chassis, on-board computer, PX4-based actuation board, LiDAR, wheel encoders |
| **Software** | ROS 2 Jazzy in Docker, Python; the SVEA core stack of the KTH Smart Mobility Lab |
| **Simulation** | up to 10 simulated SVEAs on one PC, with the actuation delay identified on the real car (section 3) |
| **V2V** | each car shares its state as JSON at 10 Hz; between machines through **FleetMQ** (section 5) |
| **Visualization** | **Foxglove**: all the cars, simulated and real, live on one map |
| **Solver** | **OSQP** for the MPC quadratic program |
| **Analysis** | every run recorded as an mcap bag, read without ROS by our Python scripts |

**Scope: longitudinal control only.** Each car keeps its lane with a pure pursuit path follower
(steering). Our controllers choose only its **speed**: ghost jams live in speeds and gaps, not in
steering.

The test track is a **ring road**, radius 2.5 m (15.7 m long), with 7 or 8 cars. A ring is the
classic ghost-jam setup: there is no first car, so a wave can travel around forever.

## 3. A model of the car

### Step responses and the speed map

We drove the real car through series of speed steps (`step_test.py`) and fitted a model to 36 of
them (`step_fit.py`). Two things came out.

**1. The car does not react at once.** After a step of the speed command, nothing happens for
a dead time θ, then the speed rises like a first-order system with time constant τ:

<p align="center">
  <img src="team3_docs/step_identification/fig1_one_step.png" width="700" alt="One speed step of the real car: dead time, then a first-order rise">
</p>

| Parameter | Value |
|---|---|
| dead time θ while moving | 0.18 s |
| dead time from standstill | 0.36 s |
| time constant τ | 0.33 s |
| braking limit | 1.3 m/s² |

**2. The command is not the speed.** The speed command is only a set-point for the motor
controller: the car settles at about 1.5 times the command, does not move below 0.15, and goes
6–11 % slower on a lower battery. We invert this static map (`speed_map.py`) so that the car
really drives at the speed the controller asks for.

<p align="center">
  <img src="team3_docs/step_identification/fig3_static_map.png" width="560" alt="Static map from speed command to steady-state speed">
</p>

### From a double integrator to the identified model

The simplest longitudinal model is a double integrator: position $s$, speed $v$, and an
acceleration $a$ as input:

$$\dot s = v, \qquad \dot v = a$$

On the SVEA the input is a **speed command** $u$, not an acceleration. The car turns it into
acceleration through the transfer function $G(s)$ we identified (new terms in red):

$$G(s) = \frac{V(s)}{U(s)} = \frac{{\color{red}K}\, e^{-{\color{red}\theta} s}}{{\color{red}\tau}\, s + 1}
\qquad\Longrightarrow\qquad
\dot s = v, \qquad \dot v = \frac{{\color{red}K}\, u(t - {\color{red}\theta}) - v}{{\color{red}\tau}}$$

$\theta$ is the dead time, $\tau$ the lag and $K$ the static gain. The speed map removes $K$
($K \approx 1$ after it), so the controllers work with $\dot v = \big(u(t-\theta) - v\big)/\tau$.

This is the model used everywhere below: in the simulator, in the IDM tests and inside the MPC.

### The simulator now has the delay

The original simulator applied every command instantly. An ideal car follows perfectly and
ghost jams never appear, so the results were too optimistic. With `actuation_model:=real` the
simulated car follows the identified model, and its step response matches the real car:

<p align="center">
  <img src="team3_docs/sim_delay/fig2_vs_real_car.png" width="800" alt="Step response of the real car, the old simulator and the new simulator">
</p>

## 4. The baseline: human-like driving with the IDM

### The model

The Intelligent Driver Model (Treiber et al., 2000) is the standard model of a human driver
following another car:

$$\dot v = a\left[\,1 - \left(\frac{v}{v_0}\right)^{4} - \left(\frac{s^*(v, \Delta v)}{s}\right)^{2}\,\right],
\qquad s^* = s_0 + v\,T + \frac{v\,\Delta v}{2\sqrt{a\,b}}$$

| Symbol | Meaning | Value |
|---|---|---|
| $v$, $s$ | own speed, bumper-to-bumper gap to the car in front | measured, gap from V2V |
| $\Delta v$ | own speed minus the speed of the car in front | from V2V |
| $v_0$ | desired speed | 1.2 m/s |
| $a$ | maximum acceleration: how eager the driver is | 0.5 or 1.0 m/s² |
| $T$ | desired time gap | 0.8–1.5 s |
| $s_0$, $b$ | minimum gap, comfortable deceleration | 0.5 m, 1.0 m/s² |

Why this shape:

- $1 - (v/v_0)^4$ is the **free-road** term: accelerate at up to $a$, gently less as $v$
  approaches $v_0$.
- $(s^*/s)^2$ is the **interaction** term: brake when the actual gap $s$ is smaller than the
  desired gap $s^*$.
- $s^*$ grows with speed ($vT$: keep a time gap) and with closing speed ($v\,\Delta v$ term:
  brake earlier when approaching fast).

### A disturbance and the ghost jam

7 simulated cars on the ring, all with the IDM, the identified delay, desired speed 1.2 m/s.
At t = 0 one car (orange) is slowed to 0.2 m/s for 3 s. Three drivers:

<p align="center">
  <img src="team3_docs/ring_ghost_jam/ring_speeds.png" width="900" alt="Speed of each car over time for three IDM settings">
</p>

- **a = 1.0, T = 1.5 s**: the wave fades in about 40 s. Each car brakes a little less than the
  one ahead.
- **a = 1.0, T = 0.8 s**: every car stops once; after about a minute they are uniform again.
- **a = 0.5, T = 1.0 s**: **it never ends.** A lazy driver with a short time gap: the cars keep
  stopping and restarting every ~15 s, still two minutes later. This is the baseline the MPC
  must beat.

<details>
<summary>The same runs as a space-time diagram</summary>

Position along the ring vs time, one line per car, darker = slower. The jam is the dark band
moving backwards.

<p align="center">
  <img src="team3_docs/ring_ghost_jam/ring_spacetime.png" width="900" alt="Space-time diagram for three IDM settings">
</p>
</details>

### String stability

A chain of cars is **string stable** if a disturbance shrinks as it travels backwards: each car
brakes less than the one in front. With spacing errors $e_i$ along the chain:

$$\|e_i\|_\infty \le \|e_{i-1}\|_\infty \qquad \text{for every car } i$$

The third IDM driver is string **unstable**: each car brakes harder than the one ahead. On a ring
the amplified wave comes back to where it started, so it never dies out. The MPC can enforce
string stability explicitly (section 6).

## 5. V2V across machines

Every car publishes its own state (position, speed, acceleration, sequence number, timestamp) as
JSON at 10 Hz. Each car reads the state of its leader, and the MPC reads all of them. Simulated
cars can run on different PCs and real SVEAs are separate machines, so the states travel through
**FleetMQ**, a service that carries ROS topics between machines over WebRTC.

<p align="center">
  <img src="team3_docs/media/diagrams/v2v_architecture.svg" width="900" alt="V2V architecture: two cars on two machines, the V2V nodes in orange, the ROS-FleetMQ bridge and FleetMQ">
</p>

- `v2v_gate`: the car's own state as JSON. `v2v_receiver`: the leader's state.
  `v2v_link_monitor`: stops the car if its leader is silent for more than 0.5 s.
- `v2v_batcher`: the FleetMQ publisher keeps only the latest message of a topic, so cars that
  publish within the same 5 ms overwrite each other. The batcher sends all the local states as one
  array every 20 ms. Losses between two PCs dropped from 5–87 % per car to 2 %.
- `ros_fmq_bridge`: ROS topics to and from FleetMQ.

Measured latency: about 27 ms one way between Italy and Sweden; a round trip of 4–11 ms between a
real SVEA and a PC in the lab.

## 6. The centralized MPC

One controller on one machine sees all the cars and, every 0.1 s, plans the speed of each of them
for the next 4 s. Only the first command of each plan is applied; then it plans again from new
measurements.

**From continuous to discrete time.** The model of section 3, sampled exactly with a zero-order
hold at $\Delta t = 0.1$ s, with $\alpha = e^{-\Delta t/\tau}$:

$$v[k+1] = \alpha\, v[k] + (1-\alpha)\, u[k-d]$$
$$s[k+1] = s[k] + \tau(1-\alpha)\, v[k] + \big(\Delta t - \tau(1-\alpha)\big)\, u[k-d]$$

with $d = \mathrm{round}\big((\theta + \text{latency})/\Delta t\big) = 2$ steps of dead time.

**Extended state.** The commands already sent but not yet applied become states (a shift
register), so the delayed model is an ordinary linear system:

$$x = [\,s,\ v,\ z_1,\ z_2\,]^\top,\quad z_1 = u[k-1],\ z_2 = u[k-2]
\qquad\Longrightarrow\qquad x[k+1] = A\,x[k] + B\,u[k]$$

**N cars.** The fleet state stacks the cars, $X = [x_1; \ldots; x_N]$, with block-diagonal
dynamics: the cars do not push each other. They are coupled only through the gaps, which enter
the cost and the constraints:

$$g_i = s_{i-1} - s_i - L_\text{car}, \qquad g_1 = s_N - s_1 - L_\text{car} + L_\text{ring}$$

**Cost** over the horizon $H = 40$ steps (4 s):

$$J = \sum_{j=1}^{H} w_j \sum_{i=1}^{N} \Big[ q_v (v_i - v_\text{ref})^2 + q_g (g_i - \bar g)^2 + q_{dv} (v_i - v_{i-1})^2 \Big]
  + r_{du} \sum_{j,i} \big(u_i[j] - u_i[j-1]\big)^2 + \sum \big(\rho_1 \varepsilon + \rho_2 \varepsilon^2\big)$$

| Term | Purpose |
|---|---|
| $q_v (v_i - v_\text{ref})^2$ | cruise at the reference speed |
| $q_g (g_i - \bar g)^2$ | equal gaps; $\bar g$ is the mean gap, fixed by the ring geometry |
| $q_{dv} (v_i - v_{i-1})^2$ | match the speed of the car in front: this term damps the waves |
| $r_{du} (\Delta u)^2$ | smooth commands |
| $\rho_1 \varepsilon + \rho_2 \varepsilon^2$ | heavy penalty on violating the minimum gap |

**Constraints:**

| Constraint | Form |
|---|---|
| dynamics | $x_i[j+1] = A x_i[j] + B u_i[j]$, starting from the measured state |
| command | $0 \le u_i \le 1.5$ m/s |
| acceleration | $-\tau a_\text{dec} \le u_i[j] - v_i[j+d] \le \tau a_\text{acc}$: a limit on how fast $v$ can follow, not on how fast $u$ changes |
| minimum gap (soft) | $g_i - h\,v_i + \varepsilon \ge d_\text{min}$, $\varepsilon \ge 0$, only after the dead time |

> **String stability** (option `mpc_string_stab`). Adapted from Wang et al., *Distributed MPC
> for Vehicle Platoon Control with String Stability* (CAC 2023): extra linear constraints bound
> the spacing error of each car by a fraction $\gamma$ of the error of the car in front, over the
> whole horizon. The bounds come from the previous plan, so the problem stays a QP.

> **MPC on only some cars** (option `mpc_controlled`). The other cars keep their IDM. The MPC
> does not command them and predicts them at constant speed: their command is fixed to their
> measured speed. The car that is braking, or stopping at a red light, is handled the same way,
> otherwise the MPC would simply cancel the disturbance.

<details>
<summary>Implementation notes: terminal weight, warm start, fallback, solver</summary>

- **Terminal weight**: the last step of the horizon weighs 5 times more ($w_H = 5$), a cheap
  substitute for a terminal constraint.
- **Solver**: everything above is a sparse convex QP: 1694 variables with 7 cars. The model is
  linear, so a nonlinear solver is not needed. **OSQP** is built for exactly this: sparse,
  first-order, warm-startable, and a small dependency. The matrices are built once; at every
  step only the vectors change (measured state, mean gap, last command, which cars are
  controlled).
- **Warm start**: each solve starts from the previous solution shifted by one step. A typical
  solve takes about 2 ms, within the 100 ms budget; the first one, cold, about 50 ms.
- **Safe fallback**: if OSQP fails, the previous plan shifted by one step is used. If a car's
  state is older than 0.5 s, nothing is published, and after 0.3 s every car falls back to its own
  IDM.
- **Positions re-anchored** at every step from the measured gaps: no laps to count, and a real
  radius slightly different from 2.5 m does not matter.
- **Several machines**: in `central` mode one machine solves and sends each other machine the next
  10 commands of its cars (1 s), so a late message is covered by the rest of the plan; in
  `replicated` mode every machine solves the same problem and applies its own cars' commands.

Full derivation, every parameter and the ROS interface:
[team3_docs/ring_mpc/README.md](team3_docs/ring_mpc/README.md).
</details>

## 7. Results in simulation

All runs: 7 simulated cars with the identified delay, one car slowed to 0.2 m/s for 3 s, the
other cars with the IDM unless the MPC controls them. For a fair comparison the MPC uses the same
spacing and acceleration as the IDM ($h = T$, $a_\text{acc} = a$).

**Metrics:** *time stopped* is the share of time with speed below 0.05 m/s; *fades in* is the
time from the slowdown until all cars stay within ±0.05 m/s of each other for 10 s; *speed
spread* is the standard deviation of the speeds of all cars, averaged over time.

**Switching the MPC on inside a ghost jam.** 54 s of IDM jam, then the MPC takes over all the
cars: uniform flow again 8 s later.

<p align="center">
  <img src="team3_docs/media/gifs/late.gif" width="520" alt="The MPC switched on inside an IDM ghost jam">
</p>

**How many cars need the MPC?** One controlled car out of 7 already prevents the jam, but slowly
(63 s); 3 of 7 take 28 s; all 7, 11 s.

<p align="center">
  <img src="team3_docs/media/gifs/share.gif" width="680" alt="MPC on 0, 7, 3 and 1 of the 7 cars after the same slowdown">
</p>

**Traffic light.** 25 s red, then green. With the IDM each car starts only when the gap in front
has opened, so the restart travels backwards through the queue: 8.5 s after the green, half the
cars are still standing. With the MPC the whole queue starts together.

<p align="center">
  <img src="team3_docs/media/gifs/lights.gif" width="800" alt="Red to green at a traffic light on the ring, IDM vs MPC">
</p>

**Every controller for every driver.** Each cell: time until the wave fades, and the mean speed
afterwards. The MPC wins in every column; string stability (`SS pf`) halves the recovery time.

<p align="center">
  <img src="team3_docs/ring_mpc/vs_idm_ros/summary.png" width="900" alt="Table: fade time and mean speed for IDM and MPC variants, for three IDM settings">
</p>

<details>
<summary>Speed of every car, for each controller and each (a, T)</summary>

<p align="center">
  <img src="team3_docs/ring_mpc/vs_idm_ros/idm.png" width="900" alt="IDM">
  <img src="team3_docs/ring_mpc/vs_idm_ros/mpc.png" width="900" alt="MPC on all 7 cars">
  <img src="team3_docs/ring_mpc/vs_idm_ros/mpc_pf.png" width="900" alt="MPC with string stability (pf)">
  <img src="team3_docs/ring_mpc/vs_idm_ros/mpc_paper.png" width="900" alt="MPC with string stability (paper)">
  <img src="team3_docs/ring_mpc/vs_idm_ros/mpc_3of7.png" width="900" alt="MPC on 3 of 7 cars">
  <img src="team3_docs/ring_mpc/vs_idm_ros/mpc_1of7.png" width="900" alt="MPC on 1 of 7 cars">
  <img src="team3_docs/ring_mpc/vs_idm_ros/mpc_late.png" width="900" alt="MPC switched on in the jam">
</p>

Numbers: [team3_docs/ring_mpc/vs_idm_ros/metrics.md](team3_docs/ring_mpc/vs_idm_ros/metrics.md).
</details>

## 8. The lab test with real SVEAs

<p align="center">
  <img src="team3_docs/media/diagrams/lab_setup.svg" width="900" alt="Lab setup: the ring with 4 simulated and 4 real SVEAs, the host PC with the central MPC, FleetMQ links to each real car">
</p>

8 cars on one ring: 4 simulated on the host PC and 4 real SVEAs (svea7, svea1, svea2, svea4). The
simulated cars drive in the same coordinates as the real ones, so a real car can follow a
simulated one. One schedule (`experiment.py`) runs the whole test on every machine: IDM and MPC
phases, a 3 s stop of one car, a jam rescued by the MPC, and red/green cycles of a virtual traffic
light.

<p align="center">
  <img src="team3_docs/media/gifs/lab.gif" width="800" alt="Lab run: the same brake with IDM and MPC, 4 real and 4 simulated cars">
</p>

<!-- VIDEO 1: phone video, IDM ghost jam, then the MPC is switched on and the jam dissolves.
     Convert it to a GIF (about 800 px wide, 12 fps, < 10 MB), save it as
     team3_docs/media/gifs/lab_video_jam.gif and remove the comment marks around the block below.
<p align="center">
  <img src="team3_docs/media/gifs/lab_video_jam.gif" width="700" alt="Lab video: IDM ghost jam, then the MPC switched on">
  <br><em>Real SVEAs: IDM ghost jam, then the MPC is switched on.</em>
</p>
-->

<!-- VIDEOS 2 and 3: phone videos of the IDM and of the MPC at the traffic light (red -> green).
     Save them as team3_docs/media/gifs/lab_video_light_idm.gif and lab_video_light_mpc.gif
     and remove the comment marks around the block below.
<table align="center">
  <tr>
    <td align="center"><img src="team3_docs/media/gifs/lab_video_light_idm.gif" width="400" alt="Lab video: IDM at the traffic light"><br><em>IDM at the light</em></td>
    <td align="center"><img src="team3_docs/media/gifs/lab_video_light_mpc.gif" width="400" alt="Lab video: MPC at the traffic light"><br><em>MPC at the light</em></td>
  </tr>
</table>
-->

**One car stops for 3 s.** With the IDM the real cars go through stop-and-go waves (speed spread
0.36 m/s, 14 % of the time stopped); with the MPC the wave is absorbed (0.07 m/s, 1 %).

<p align="center">
  <img src="team3_docs/media/lab_2026-12-09/full06_brake.png" width="900" alt="Lab: speeds after a 3 s stop, IDM vs MPC">
</p>

**All the tests, two complete runs.** The same picture for the jam and the traffic light: with
the MPC the speed spread is 3–5 times smaller and the cars almost never stop. At the green light
the MPC queue starts within 1–1.7 s, the IDM queue in about 10 s; the number of cars passing in a
10 s green is similar (3–4).

<p align="center">
  <img src="team3_docs/media/lab_2026-12-09/summary.png" width="900" alt="Lab: speed spread and time stopped, IDM vs MPC, for three tests">
</p>

<details>
<summary>More lab figures: string stability, start-up at green, simulation vs lab</summary>

<p align="center">
  <img src="team3_docs/media/lab_2026-12-09/string.png" width="800" alt="Speed drop by position behind the braked car">
  <img src="team3_docs/media/lab_2026-12-09/startup.png" width="800" alt="Start-up delay at green by position in the queue">
  <img src="team3_docs/media/lab_2026-12-09/sim_vs_real.png" width="800" alt="The same metrics in simulation and in the lab">
</p>

The same schedule in simulation gives the same qualitative result. The main difference: the MPC
cruises at 0.9 m/s in simulation and about 0.6 m/s in the lab, because two real cars kept large
gaps (1.9 and 2.4 m) and squeezed the others.
</details>

## 9. Conclusions and lessons learned

- A centralized MPC over V2V removes ghost jams that a human-like driver model cannot escape: in
  simulation the wave fades in 11 s instead of never, and in the lab with real SVEAs the speed
  spread drops 3–5 times.
- Modelling the **actuation delay** matters twice: without it the simulator never shows a jam,
  and an MPC without it brakes much harder than needed.
- **Not every car needs the MPC**: one controlled car out of 7 already prevents the jam, but the
  more cars are controlled, the faster the recovery.
- At a **traffic light** the MPC starts the whole queue together instead of one car at a time.

**What we did not expect on the real hardware:**

<!-- Check and complete these points with the details from the lab. -->
- **Every car has its own speed map.** The same command gives different speeds: svea7 drove
  12 % faster than commanded, and the speed some cars reported over V2V was off by a constant
  factor (svea4 about 0.6×, svea1 about 1.13×). The positions were right, so we rescaled the
  speeds in the analysis; per-car calibration would fix it at the source.
- **Steering differs from car to car**, so the same path follower tracks the ring differently on
  each car.
- **LiDAR localization drifts** during a run, which moves a car's position along the ring, and
  therefore the gaps the controller sees.
- **The default lateral controller** of the real cars behaved differently from the one in
  simulation.
- **Clocks.** The machines' clocks were 0.33 s apart, so the MPC saw a real car 0.4 m ahead of
  where it was. Fix: the MPC estimates the clock offset of each sender from its messages.
- **Stale states.** States of a real car could be about 1 s old on the MPC machine; the plans
  sent ahead (1 s of commands) and the IDM fallback kept the cars safe.
- **Lab time is precious**: only 2 of 6 runs were complete. One schedule that runs the whole test
  automatically, and a bag on every machine, made those two runs enough for the analysis.

**Next steps:** fuse V2V with the LiDAR to estimate the gap when V2V is late or lost; a
distributed version of the MPC; predict the uncontrolled cars with a linearized IDM instead of
constant speed; per-car speed maps.

---

## Run it

Inside the SVEA container, from `/svea_ws`, with
`export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in every terminal
(needed with 3 or more cars, see [team3_docs/multi_vehicle_sim.md](team3_docs/multi_vehicle_sim.md)).
The MPC needs `pip install --break-system-packages "numpy<2" scipy "osqp<1"` unless the image was
rebuilt.

```bash
# 7 cars on the ring, IDM over V2V, real-car delay, ghost-jam driver; the MPC ready but off
ros2 launch my_examples floor2.launch.py n_vehicles:=7 track:=ring follow:=true \
    actuation_model:=real wait_for_go:=true use_lidar:=false \
    idm_accel:=0.5 idm_time_gap:=1.0 mpc:=true mpc_enabled:=false

ros2 run my_examples go.py 7                      # start all the cars together
ros2 run my_examples set_speed.py svea_c 0.2 3    # svea_c at 0.2 m/s for 3 s: the jam starts
ros2 topic pub --once /mpc/enable std_msgs/msg/Bool "{data: true}"   # the MPC takes over

# or a whole experiment from a schedule, with a bag and the figures
N=8 bash src/my_examples/analysis/ring_experiment_sim.sh ring_full my_run
```

Offline, without ROS: `python3 src/my_examples/analysis/ring_mpc_sim.py --plot /tmp/ring_mpc`.
The GIFs come from `src/my_examples/analysis/ring_gifs.py`; the lab procedure is in
[team3_docs/lab_test_plan.md](team3_docs/lab_test_plan.md).

## Repository layout

| Path | Content |
|---|---|
| `src/my_examples/my_examples/` | the MPC (`ring_mpc.py`), the speed map, shared helpers |
| `src/my_examples/scripts/` | ROS 2 nodes: path follower with IDM, MPC node, V2V nodes, experiment runner |
| `src/my_examples/launch/` | `floor2.launch.py`: simulation, ring, V2V, MPC, real cars |
| `src/my_examples/experiments/` | schedules of the experiments (`ring_full.yaml`, ...) |
| `src/my_examples/analysis/` | experiment scripts, model fit, metrics, figures, GIFs |
| `src/svea_core/` | SVEA core (KTH Smart Mobility Lab), with our actuation model in the simulator |
| `team3_docs/` | guides, test plans, figures |

## References

- Sugiyama et al., *Traffic jams without bottlenecks: experimental evidence for the physical
  mechanism of the formation of a jam*, New Journal of Physics, 2008.
- Stern et al., *Dissipation of stop-and-go waves via control of autonomous vehicles: field
  experiments*, Transportation Research Part C, 2018.
- Treiber, Hennecke, Helbing, *Congested traffic states in empirical observations and microscopic
  simulations*, Physical Review E, 2000.
- Wang, Long, Luo, Li, Fang, *Distributed MPC for Vehicle Platoon Control with String Stability*,
  CAC 2023.

## License and credits

MIT, see [LICENSE](LICENSE). Based on the [SVEA platform](https://github.com/KTH-SML/svea) by the
KTH Smart Mobility Lab.

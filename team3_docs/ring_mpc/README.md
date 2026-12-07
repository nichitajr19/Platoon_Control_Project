# Centralized MPC on the ring road

One controller sees **all** the cars on the ring and chooses a speed for each of them, so that
a ghost jam either never forms or dies out within a few seconds. This file explains:

- how the MPC is built;
- how to run it in simulation on your own PC;
- what results to expect.

![IDM vs MPC in ROS](ring_mpc_ros_vs_idm_speeds.png)

*Seven cars in ROS simulation. svea_c is slowed down to 0.2 m/s for 3 s.*
*Left: IDM (`a=0.5`, `T=1.0`), a stop-and-go wave that never ends.*
*Right: the MPC, back to 1.2 m/s in about 10 s.*

---

## 1. Quick start (inside the container)

**One-time setup**

1. Install the Python dependencies.
   - The image does not have them unless it was rebuilt after this commit (`requirements.txt` now lists them).
   - A `pip install` inside the container is lost when the container is removed or rebuilt. To keep it permanently, rebuild the image with `util/build`.

   ```bash
   pip install --break-system-packages "numpy<2" scipy "osqp<1"
   ```

2. Build the package.
   - The underlay is `/opt/svea/jazzy`, because `better_launch` lives there.

   ```bash
   cd /svea_ws
   source /opt/svea/jazzy/setup.bash
   colcon build --packages-select my_examples && source install/setup.bash
   ```

**In every terminal**

You need this with 3 or more cars: see [multi_vehicle_sim.md](../multi_vehicle_sim.md), section 2.

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

**Fully automatic run**

This script does the whole experiment:

- launches 7 cars on the ring with the MPC on;
- sends `/go`;
- slows svea_c to 0.2 m/s for 3 s;
- records a bag and plots it.

```bash
bash src/my_examples/analysis/ring_test.sh 7 svea_c 0.2 3 mpc_run idm_accel:=0.5 idm_time_gap:=1.0 mpc:=true
```

The bag goes to `src/my_examples/analysis/bags/mpc_run`. To see the space-time plot again:

```bash
python3 src/my_examples/analysis/ring_waves.py src/my_examples/analysis/bags/mpc_run
```

**Run by hand, with Foxglove (one command per terminal)**

```bash
# T1: simulation + MPC (off at the start, so you first see the jam) + foxglove_bridge on :8765
ros2 launch my_examples floor2.launch.py n_vehicles:=7 track:=ring follow:=true actuation_model:=real \
    wait_for_go:=true use_lidar:=false idm_accel:=0.5 idm_time_gap:=1.0 \
    mpc:=true mpc_enabled:=false

# T2 (optional): bag
ros2 bag record -s mcap -o src/my_examples/analysis/bags/mpc_manual \
  -e '/svea_[a-z]/(odometry/local|idm/.*|v2v_link_monitor/link_ok|mpc/cmd)|/mpc/.*'

# T3: once the last car is up (svea_g): start, wait ~20 s, then the disturbance
ros2 run my_examples go.py 7
ros2 run my_examples set_speed.py svea_c 0.2 3

# T4: after 20-30 s of jam, switch the MPC on (and off again with false)
ros2 topic pub --once /mpc/enable std_msgs/msg/Bool "{data: true}"
```

**Foxglove**

1. Connect to `ws://localhost:8765` **before** `/go`. Connecting starts a burst of DDS traffic, and it is better while the cars stand still.
2. Add plots of:
   - `/svea_X/odometry/local.twist.twist.linear.x`: the speed of each car;
   - `/mpc/solve_time.data` [ms];
   - `/mpc/max_slack.data` [m], which should stay 0.
3. In the 3D panel, enable `/vehicle_markers`.

**Weaker PC: 6 cars**

With 6 cars there is more room per car (gap 2.0 m instead of 1.66 m), and with `a=0.5 T=1.0` the IDM damps the wave by itself. For a persistent jam with 6 cars, use a softer IDM:

```bash
... n_vehicles:=6 idm_accel:=0.3 idm_time_gap:=1.0 mpc:=true ...
ros2 run my_examples go.py 6
```

Offline, this setup gives:

| | IDM | MPC |
|---|---|---|
| time stopped | 10 % | 0 % |
| jam | never ends | gone in ~5.5 s |

**Offline, no ROS (fast, good for changing weights)**

```bash
python3 src/my_examples/analysis/ring_mpc_sim.py --plot /tmp/ring_mpc     # IDM vs MPC, 4 scenarios
python3 src/my_examples/analysis/ring_mpc_sim.py --n 6 --scenarios idm mpc_late
python3 -m pytest src/my_examples/test/test_ring_mpc.py                  # 5 tests
```

---

## 2. Files

| File | What it does |
|---|---|
| [`my_examples/ring_mpc.py`](../../src/my_examples/my_examples/ring_mpc.py) | **The MPC.** Pure Python (numpy, scipy, osqp), no ROS. It holds `MPCConfig` (all parameters), `car_model()` (the discrete model of one car), `ring_gaps_from_xy()` and the `RingMPC` class. `RingMPC` builds the QP once and solves it at every step. |
| [`scripts/ring_mpc_node.py`](../../src/my_examples/scripts/ring_mpc_node.py) | **ROS 2 wrapper, no math.** It reads the V2V JSON of all cars, computes the gaps and calls `RingMPC.solve()` at 10 Hz. Then it publishes one speed per car on `/<car>/mpc/cmd`. |
| [`scripts/static_path_follower_yuhao.py`](../../src/my_examples/scripts/static_path_follower_yuhao.py) | New parameter `speed_source` (`idm` by default, so nothing changes for existing launches). With `mpc`, the car drives at the MPC speed. If that command is older than 0.3 s, it falls back to its own IDM. Steering (pure pursuit), the `set_speed` cap and the V2V-loss stop are unchanged. |
| [`launch/floor2.launch.py`](../../src/my_examples/launch/floor2.launch.py) | New arguments `mpc`, `mpc_enabled`, `mpc_v_ref`, `mpc_horizon` and `mpc_latency`. `mpc:=true` starts the node and sets `speed_source:=mpc` on every follower. It needs `follow:=true track:=ring` in simulation. |
| [`analysis/ring_mpc_sim.py`](../../src/my_examples/analysis/ring_mpc_sim.py) | Offline simulation: the same plant as `ring_scan.py`, with the identified actuator and dead time. It compares the IDM and the MPC, with string stability (`mpc_paper`, `mpc_pf`, `late_*`) and on some cars only (`--controlled 0,3`). |
| [`analysis/straight_mpc_sim.py`](../../src/my_examples/analysis/straight_mpc_sim.py) | The same for a straight platoon and `StraightMPC` (leader slowed down): IDM / MPC / MPC + string stability. |
| [`scripts/mpc_io.py`](../../src/my_examples/scripts/mpc_io.py) | Inputs and outputs shared by the two MPC nodes: several JSON topics, `speed_cap` from the JSON, local commands, `central` / `replicated` (section 4). |
| [`my_examples/mpc_cmd.py`](../../src/my_examples/my_examples/mpc_cmd.py), [`scripts/mpc_cmd_relay.py`](../../src/my_examples/scripts/mpc_cmd_relay.py) | Central MPC over several machines: the plans of another machine's cars as one JSON message, and the relay that replays them there. |
| [`test/test_ring_mpc.py`](../../src/my_examples/test/test_ring_mpc.py) | Unit tests, covering: the model matches the actuator, gaps from x/y, the equilibrium is kept, the QP is feasible from a violated gap, an uncontrolled car keeps its speed, string stability. |
| [`test/test_mpc_cmd.py`](../../src/my_examples/test/test_mpc_cmd.py), [`test/test_mpc_nodes.py`](../../src/my_examples/test/test_mpc_nodes.py) | Plans and relay timing; the nodes with a fake rclpy (`test/fake_ros.py`). |
| `analysis/ring_test.sh`, `analysis/ring_waves.py` | Small changes: also record and stop the MPC topics and node. |

`ring_mpc.py` has no ROS dependency on purpose: the same code runs offline and in the node.

---

## 3. How the MPC works

### 3.1 Model of one car

Only the longitudinal motion is modeled: steering stays with the pure pursuit, and the ghost jam
depends only on speeds and gaps. The speed response of a SVEA was identified with step tests:

$$\dot s(t) = v(t), \qquad \dot v(t) = \frac{u(t-\theta) - v(t)}{\tau}$$

| Symbol | Meaning | Value |
|---|---|---|
| $u$ | commanded speed | — |
| $\theta$ | dead time while moving | 0.18 s |
| $\tau$ | lag of the speed response | 0.33 s |

This is the same model as `svea_core/models/actuation.py`, which the simulator uses.

**Discretization.** The model is sampled exactly (zero-order hold) at $\Delta t = 0.1$ s, not with Euler:

$$\alpha = e^{-\Delta t/\tau} = 0.739$$

$$v[k+1] = \alpha\, v[k] + (1-\alpha)\, w[k]$$

$$s[k+1] = s[k] + \tau(1-\alpha)\, v[k] + \big(\Delta t - \tau(1-\alpha)\big)\, w[k]$$

$$w[k] = u[k-d], \qquad d = \mathrm{round}\big((\theta + \text{latency})/\Delta t\big) = 2$$

**Dead time as state.** The commands already sent but not yet applied are kept in a shift register:

$$x = [\,s,\ v,\ z_1,\ z_2\,]^\top, \qquad z_1 = u[k-1], \qquad z_2 = u[k-2]$$

So there are 4 states per car, and $A$, $B$ come from `car_model(dt, tau, d)`. Because of the dead time, the first $d$ steps of every prediction are already decided by commands that were sent before.

### 3.2 The fleet

The fleet state stacks the 7 cars:

$$X = [x_1; \ldots; x_7] \in \mathbb{R}^{28}, \qquad \mathbf{A} = \mathrm{blkdiag}(A, \ldots, A)$$

The dynamics are block diagonal: cars do not push each other. They are coupled only through the gap to the car in front, which enters the cost and the constraints:

$$g_i = s_{i-1} - s_i - L_\text{car}, \qquad g_1 = s_N - s_1 - L_\text{car} + L_\text{ring}$$

Car 1 follows car N, so its gap gets $+L_\text{ring}$ instead of a modulo. The gap stays linear and the problem stays a convex QP.

### 3.3 Cost

The horizon is $H = 40$ steps (4 s):

$$
J = \sum_{j=1}^{H} w_j \sum_{i=1}^{N} \Big[ q_v (v_i - v_\text{ref})^2 + q_g (g_i - \bar g)^2 + q_{dv} (v_i - v_{i-1})^2 \Big]
  + r_{du} \sum_{j=0}^{H-1} \sum_{i=1}^{N} (u_i[j] - u_i[j-1])^2
  + \sum \big(\rho_1 \varepsilon + \rho_2 \varepsilon^2\big)
$$

| Term | Weight | Purpose |
|---|---|---|
| $(v_i - v_\text{ref})^2$ | $q_v = 1$ | cruise at 1.2 m/s |
| $(g_i - \bar g)^2$ | $q_g = 0.5$ | equal gaps; $\bar g$ = mean measured gap |
| $(v_i - v_{i-1})^2$ | $q_{dv} = 1$ | match the car in front, which damps the waves |
| $(u_i[j] - u_i[j-1])^2$ | $r_{du} = 5$ | smooth commands; $u_i[-1]$ = last command sent |
| $\rho_1\varepsilon + \rho_2\varepsilon^2$ | $10^3$, $10^3$ | violating the minimum gap is very expensive |

Two more details:

- $w_j = 1$, except $w_H = 5$ at the last step (terminal cost).
- $N$ is the number of cars, and $v_{i-1}$ is the speed of the car in front.

### 3.4 Constraints

| Constraint | Form | Applies to |
|---|---|---|
| dynamics | $x_i[j+1] = A x_i[j] + B u_i[j]$, $x_i[0]$ = measurement | all cars |
| command | $0 \le u_i[j] \le 1.5$ | controlled cars |
| acceleration | $-\tau a_\text{dec} \le u_i[j] - v_i[j+d] \le \tau a_\text{acc}$ | controlled cars |
| minimum gap (soft) | $g_i - h\,v_i + \varepsilon \ge d_\text{min}$, $\varepsilon \ge 0$ | steps $j \ge d+1$ |
| uncontrolled car | $u_i[j] = \hat v_i$ (measured speed, constant) | e.g. the car slowed by `set_speed` |

The constraint parameters are:

- $a_\text{dec} = 1.3$ m/s², $a_\text{acc} = 1.0$ m/s²;
- $h = 0.4$ s, $d_\text{min} = 0.3$ m.

### 3.5 QP and solver

Everything above is a sparse QP in the OSQP form:

$$\min_z\ \tfrac12 z^\top P z + q^\top z \quad \text{s.t.} \quad l \le A_c z \le u, \qquad z = [\,x[0..H];\ u[0..H-1];\ \varepsilon\,]$$

With 7 cars this is 1694 variables (1148 states, 280 commands, 266 slacks).

- **Built once.** $P$ and $A_c$ are built in `_build()`. At every step `solve()` only updates $q$, $l$ and $u$: the measured state, $\bar g$, the last command and which cars are controlled.
- **Warm start.** The solver starts from the previous solution shifted by one step.
- **Solve time.** About 2 ms per solve; the first one, without warm start, takes about 50 ms. The budget is 100 ms.
- **Fallback.** If OSQP fails, the controller uses the previous plan shifted by one step. If there is no previous plan, it keeps the current speeds.

Only the **first** command of the plan is sent. 0.1 s later everything is solved again from a new measurement (receding horizon).

### 3.6 Choices that differ from a textbook / first-draft formulation

1. **The gap target is the measured mean gap**, $\bar g = L_\text{ring}/N - L_\text{car}$, not $d_0 + h v$.
   - On a ring the mean gap is fixed by the geometry.
   - A speed-dependent target would imply a different equilibrium speed (1.45 m/s) than $v_\text{ref}$ (1.2 m/s), and the two terms would fight forever.
   - On an open lane `gap_ref` can be set instead.
2. **The acceleration limit is on $(u - v)/\tau$, not on $|u[k] - u[k-1]|$.**
   - The command may jump; the physical limit is on how fast $v$ follows.
   - A rate limit on $u$ stacks a ramp on top of the lag and makes the controller needlessly slow.
   - $\Delta u$ stays in the cost for comfort.
3. **The minimum gap is a soft constraint, and only after the dead time.**
   - In a jam the gap is already below $d_\text{min}$ (down to 0.2 m), and a hard constraint would make the QP infeasible.
   - The exact penalty $\rho_1\varepsilon$ keeps $\varepsilon = 0$ whenever a feasible plan exists.
   - Constraining the first $d$ steps is pointless, because they are already decided.
4. **Positions are re-anchored at every step from the measured gaps:**
   $s_1 = 0$, $s_i = s_{i-1} - (g_i + L_\text{car})$ and $L_\text{ring} = \sum g_i + N L_\text{car}$.
   - There are no laps to count and no modulo.
   - It also tolerates a real radius slightly different from 2.5 m.
5. **The disturbed car is not controlled.**
   - While `set_speed` caps it (the node reads `/<car>/idm/speed_cap`), the MPC predicts it at constant speed and does not command it.
   - Otherwise the MPC would simply cancel the disturbance.
   - It is also the first step towards mixed traffic.

---

## 4. The ROS node

```
 7 x V2V JSON (/team3/v2v/state_json, 10 Hz)  ─┐
 /<car>/idm/speed_cap  (>= 0 = capped)         ─┼─> ring_mpc_node ──> /<car>/mpc/cmd ──> follower (speed_source:=mpc)
 /mpc/enable (Bool), /go                       ─┘        │                                  └─ IDM if cmd older than 0.3 s
                                                         └─> /mpc/solve_time, /mpc/max_slack, /mpc/status, /mpc/gaps, /mpc/cmds
```

Every 0.1 s the node does the following:

1. Takes the last V2V state of every car and moves it forward to "now" along the circle ($v \cdot \text{age}$). The V2V messages have different ages.
2. Computes the gaps with `ring_gaps_from_xy()`, assuming counter-clockwise driving with car $i$ behind car $i-1$.
3. Solves and publishes.

If the state of any car is older than `max_state_age` (0.5 s), the node publishes nothing. The followers then fall back to the IDM, and the MPC restarts from scratch when the states come back.

The node logs once every 2 s:

```
solve 2.1 / 6.8 ms (mean / max), 0 failures, 1 capped
```

**Launch arguments** (`floor2.launch.py`):

| Argument | Default | Meaning |
|---|---|---|
| `mpc` | `false` | start `ring_mpc_node` and switch the followers to `speed_source:=mpc` |
| `mpc_enabled` | `true` | `false` = start with the IDM, switch on later with `/mpc/enable` |
| `mpc_v_ref` | `1.2` | cruise speed [m/s] |
| `mpc_horizon` | `40` | horizon in steps of 0.1 s |
| `mpc_latency` | `0.0` | extra loop delay [s], added to the dead time in the model (for the real cars, ~0.05) |
| `mpc_controlled` | `''` | cars the MPC commands, comma separated (`''` = all); the others keep the IDM |
| `mpc_string_stab` | `off` | `off`, `paper` or `pf` (section 5b); with `mpc_ss_gamma`, `mpc_ss_eps`, `mpc_ss_rho` |
| `mpc_max_state_age` | `0.5` | [s] no command when a car's state is older; 1.0 over FleetMQ |
| `mpc_mode` | `central` | `central`: one machine solves for every car; `replicated`: every machine solves and commands its own |
| `mpc_host` | `true` | `central`: `false` on the machines that only receive their plans (`mpc_cmd_relay.py`) |
| `mpc_vehicles` | `''` | all the cars in ring order, on every machine (`''` = this machine's) |
| `mpc_machines` | `''` | central host: `"svea7:svea7; stefano:stefano_a,stefano_b"` |
| `mpc_plan_len` | `10` | central: commands of the plan sent to the other machines (1 s) |

All the weights and limits of `MPCConfig` are also ROS parameters of the node: `q_v`, `q_g`, `q_dv`, `r_du`, `w_term`, `d_min`, `h_safe`, `a_acc`, `a_dec`, `v_max`, `theta`, `tau`, `rho1`, `rho2` and the `ss_*` ones.

**Several machines** ([v2v_two_pcs_summary.md](../v2v_two_pcs_summary.md) section 7):

```
 central:     machine A: ring_mpc_node ──/<car>/mpc/cmd──> A's followers
                   │ /<B>/mpc/cmd_json: [{vehicle_id, run, seq, stamp, dt, u: [u0..u9]}]  (FleetMQ)
                   └──────────────> machine B: mpc_cmd_relay (u[k], k = elapsed / dt) ──> /self/mpc/cmd
 replicated:  every machine: ring_mpc_node with all the states ──> only its own cars
```

Example of running the node alone:

```bash
ros2 run my_examples ring_mpc_node.py --ros-args -p n_vehicles:=6 -p q_dv:=2.0
```

---

## 5. Results so far

All runs: svea_c capped at 0.2 m/s for 3 s.

| | IDM `a=0.5 T=1.0` (ROS) | MPC (ROS) | MPC (offline) |
|---|---|---|---|
| mean speed after the disturbance | 0.65 m/s | 1.19 m/s | 1.18 m/s |
| time standing still | 20 % | 0 % | 0 % |
| minimum gap | 0.23 m | 1.28 m | 0.98 m |
| back to equilibrium | never | ~10 s | ~6 s |
| solver failures | – | 0 | 0 |

- The raw numbers are in [`ring_mpc_ros_metrics.json`](ring_mpc_ros_metrics.json).
- The offline scenarios (MPC from the start, MPC switched on during the jam, MPC without the dead-time model) are in [`ring_mpc_speeds_gaps.png`](ring_mpc_speeds_gaps.png).
- Without the dead-time model, the followers brake much harder (down to 0.10–0.17 m/s instead of 0.22–0.27 m/s). Modeling the delay matters.

---

## 5b. String stability (`mpc_string_stab:=off|paper|pf`)

Adapted from Wang, Long, Luo, Li, Fang, *Distributed MPC for Vehicle Platoon Control with
String Stability* (CAC 2023). The paper uses one MPC per car (predecessor + leader topology)
and two constraints on the spacing error $y_i = p_i - p_0 + d_i$ (with respect to a reference
car at constant speed), over the horizon $Y_i = [y_i(0) \dots y_i(N_p)]$:

- (6f) $\|Y_i^*(0)\|_\infty \le \gamma_i \|Y_1^*(0)\|_\infty$, only at the first step;
- (6g) $\|Y_i^p(t) - Y_i^a(t)\|_\infty \le \varepsilon_i \|Y_1^*(0)\|_\infty$, with $Y^a$ the
  previous plan moved one step forward (a trust region);
- $\gamma_i \in (0, 1)$ decreasing along the platoon, $\varepsilon_i = 0.5^i$,
  $\alpha_i = \gamma_i + \sum \varepsilon_i (1 + \varepsilon_1) < 1$ gives
  $\max|e_i| \le \alpha_i \max|e_1|$. It also uses a terminal constraint $x(N_p) = 0$; we keep
  the terminal weight instead.

**In our centralized QP** (`RingMPC`, `StraightMPC`, `ss_mode`):

| | |
|---|---|
| error | $e_i[j] = s_i[j] - s_\text{ref}[j] + k_i (g_\text{ref} + L_\text{car})$, $k_i$ = slots behind the reference |
| reference, ring | the disturbed car (the one with a `speed_cap`), predicted at its constant command; with no disturbed car, a virtual car at the mean speed with uniform spacing, and the chain starts at the most perturbed car |
| reference, straight | car 0, with `gap_ref` |
| chain | $c_1$ right behind the reference, $c_2$, ... |
| `paper` | (6g): $\lvert e_i[j] - e^a_i[j]\rvert \le \varepsilon^p M_1$ with $M_1 = \max\lvert e_{c_1}\rvert$ of the previous plan; (6f) at the first step only, $\lvert e_i[j]\rvert \le \gamma_p M_1$, $\gamma$ linear from `ss_gamma` (0.45) to `ss_gamma_min` (0.15) |
| `pf` | predecessor: $\lvert e_{c_p}[j]\rvert \le \gamma \max\lvert e_{c_{p-1}}\rvert$ of the previous plan, $\gamma$ = `ss_gamma` (0.9) |
| norms | each $\lvert\cdot\rvert \le b$ is two linear rows, for $j = d+1 \dots H$; the bounds are constants from the previous plan, so it stays a QP |
| soft | one slack per car and step, weight `ss_rho` (100), linear + quadratic: the paper has no disturbances, we do. $M_1$ and the predecessor bound are at least `ss_floor` (0.05 m) |

**Offline results** (`analysis/ring_mpc_sim.py`, 7 cars, IDM a = 0.5, T = 1.0, svea_c at
0.2 m/s for 3 s; MPC on from 10 s before the disturbance; window 40 s):

| | IDM | MPC | MPC + paper | MPC + pf |
|---|---|---|---|---|
| mean speed [m/s] | 0.69 | 1.18 | 1.18 | 1.16 |
| stopped [%] | 12.5 | 0 | 0 | 0 |
| min gap [m] | 0.32 | 0.98 | 1.11 | 1.19 |
| recovery [s] | never | 6.1 | 4.7 | 2.4 |
| speed amplification max | 1.00 | 0.96 | 0.92 | 1.08 |
| gap amplification max (c2.. vs c1) | 1.01 | 0.68 | 0.62 | **0.14** |
| solve mean / max [ms] | - | 1.6 / 4.4 | 2.2 / 69 | 2.8 / 87 |
| solver failures | - | 0 | 0 | 0 |

![string stability](ring_mpc_string_stability.png)

- **pf** keeps the gap errors behind the disturbed car small (0.14 of the first follower's),
  recovers fastest and keeps the largest minimum gap. In the figure the whole ring slows down
  to ~0.2 m/s together with the disturbed car, like a rigid platoon, and the followers copy its
  speed a little more (speed amplification 1.08): the price of holding the spacing.
- **paper with the paper's `eps = 0.5`** never settles (speed std 0.34 m/s after 100 s, also
  with `ss_rho` 1 or 10): the trust region $0.5^p M_1$ is a few mm for the last cars, so the
  plan cannot follow the model mismatch (real dead time, sampling) and the ring stays in a
  limit cycle. With `eps = 0.8` (the default here) it works, but adds little to the plain MPC.
- **MPC switched on in a jam** (`mpc_late`, `late_paper`, `late_pf`): same recovery (~42 s)
  for the three; string stability does not speed up leaving a jam.
- **MPC on 2 of 7 cars** (`--controlled 0,3`, the others IDM): mean speed 0.88 instead of 0.69,
  no stops, recovery ~20 s (pf 18 s), gap amplification 0.91 (pf 0.73). Solve max up to
  120-240 ms: more than one step; the mean is 5 ms.
- **Straight platoon** (`analysis/straight_mpc_sim.py`, 7 cars, the leader at 0.2 m/s for 3 s):
  largest gap error 1.86 m IDM, 0.61 m MPC, 0.53 m paper, **0.22 m pf**; gap amplification of
  the last car 0.44 / 0.17 / 0.29 / **0.08**; speed amplification 0.50 / 0.85 / 0.84 / 0.95
  (the IDM lets the gaps open instead).

Reproduce:

```bash
python3 analysis/ring_mpc_sim.py --scenarios idm mpc mpc_paper mpc_pf
python3 analysis/ring_mpc_sim.py --scenarios idm mpc mpc_paper mpc_pf --controlled 0,3
python3 analysis/ring_mpc_sim.py --scenarios mpc_late late_paper late_pf
python3 analysis/straight_mpc_sim.py
```

## 6. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `ModuleNotFoundError: osqp` | Install the dependencies (section 1) or rebuild the image. |
| `No module named 'better_launch'` while building | Source `/opt/svea/jazzy/setup.bash`, not `/opt/ros/jazzy`. |
| Cars stuck at (0, 0), nodes missing | The DDS `export` is missing in that terminal. |
| The node logs `MPC stopped (no fresh state of svea_X)` | A car's V2V state is older than 0.5 s, so the IDM drives meanwhile. The PC is probably overloaded: try fewer cars or fewer Foxglove panels. |
| `/mpc/max_slack` > 0 | The plan violates the minimum gap. A short, small value right after switching on in a jam is expected. |
| First solve ~50–130 ms | Cold start without a warm start; the following solves take a few ms. |

## 7. Known limits / next steps

- **Real cars.** `is_sim:=false follow:=true mpc:=true` is implemented but not tested on a
  car yet: [lab_test_plan.md](../lab_test_plan.md).
- **Solve time spikes.** Mean 2–5 ms, but up to 70–240 ms with string stability or few
  controlled cars (offline). A spike longer than 0.1 s only delays one step; an OSQP time limit
  would bound it.
- **Mixed traffic.** `mpc_controlled:=svea_a,svea_d` runs the MPC on those cars only; the others
  keep `speed_source:=idm` and the MPC predicts them at constant speed (offline:
  `ring_mpc_sim.py --controlled 0,3`, section 5b).
- **Uncontrolled cars.** They are predicted at constant speed. A linearized IDM prediction
  would be better (not done yet).
- **Traffic lights.** Not handled yet. A red light could be modeled as a virtual stopped car, which is one more linear constraint.
- **Real cars.** Measure the V2V latency (`v2v_age.py`, lab test 5) and pass it as `mpc_latency`.

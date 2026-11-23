# Project plan: Cooperative longitudinal control against ghost jams and slow green-light starts
Team 3, EL2425 main project. Last updated: 2026-11-19.
Tasks and board: see `tasks_notion.csv` (imported into Notion).


## 1. The problem

**Two things go wrong when cars follow each other in a city:**

1. **Ghost jams (string instability).** One car brakes a little; the car behind reacts late
   and brakes a bit harder; the next one even harder. A small disturbance grows along the
   line until someone stops, with no accident or bottleneck ahead. This was shown on a ring
   road with human drivers (Sugiyama et al., 2008).
2. **Slow starts at a green light (queue discharge).** When the light turns green, each car
   waits for the car ahead to move before starting. The delays add up: the last car of the
   queue starts several seconds after the first, and some cars do not make it through the
   green phase.

**Why our cars have the same problem:** the SVEA has an actuation dead time of 0.3–0.55 s
(measured with step tests), which acts like a human reaction time. Our current controller
(IDM) only looks at the car directly ahead, like a human driver.

**Who suffers:** the passengers (stop-and-go, discomfort), the city (less throughput at
intersections, congestion) and the environment (braking and re-accelerating wastes energy).


## 2. Why it is worth solving

- Connected cars can do something humans cannot: **share their state and plan together**.
  A controller that sees the whole group can react *before* the disturbance reaches it
  and start all cars at the same time when the light turns green.
- Literature reports large gains: platoons of connected vehicles can roughly double
  intersection throughput (Lioris et al., 2017), and even a single well-controlled
  vehicle can dissipate stop-and-go waves (Stern et al., 2018).
- It fits the city goals of the course: **safety, efficiency, sustainability**, all measurable.


## 3. Our approach

- **Main solution (core): centralized longitudinal MPC.** One optimization computes the
  accelerations of all cars in the group over a short horizon, with constraints on speed,
  acceleration, minimum gap and red lights. Lateral control stays with the existing path
  follower.
- **Baseline: IDM** (already implemented, tested with the ACC suite). It represents a
  human-like driver that only sees the car ahead.
- **Comparison (extra): CACC.** A simple distributed controller: each car uses the gap
  to the car ahead *plus* the acceleration of the car ahead received via V2V (feedforward).
  It is the "industry standard" cooperative solution and a natural middle point between
  IDM (no cooperation) and centralized MPC (full cooperation).
- **Simulation first**: N = 5 cars as the reference case, up to 10 to show scalability.
  Real cars (up to 4, shared with other teams) to validate.


## 4. Scenarios (the same for every controller)

| ID | Scenario | What it tests |
|----|----------|---------------|
| S1 | Leader brakes hard and accelerates again (N cars behind) | string stability, safety |
| S2 | Leader stop-and-go (periodic speed changes) | wave amplification, comfort, energy |
| S3 | N cars stopped at red, light turns green | queue discharge, throughput |
| S4 | N cars approach a light that turns red | stopping safely and smoothly |
| S5 | N cars on the floor2 loop, no leader, one car gets a short disturbance | does a ghost jam form? (demo) |
| S6 | Any of the above with V2V delay / packet loss | robustness (extra) |

All scenarios run in simulation **with the identified actuation delay** of the real car
(otherwise the simulation is too optimistic and ghost jams do not appear).


## 5. Metrics

| Metric | Definition | Scenarios |
|--------|------------|-----------|
| **String ratio** | for each pair (i−1, i): peak speed deviation of car i / peak speed deviation of car i−1 (also with deceleration peaks). Stable if ≤ 1 for every pair. | S1, S2 |
| **Minimum stable time gap T_min** | smallest time gap for which the string ratio is ≤ 1. Smaller = cars can drive closer = more throughput. | S1, S2 |
| **Clearance time** | from the green onset until the last car crosses the stop line | S3 |
| **Start-up delay** | time between the start of consecutive cars in the queue | S3 |
| **Throughput** | number of cars that cross the stop line in one green phase of fixed length | S3 |
| **Energy / comfort proxy** | ∫a² dt per car, peak jerk | all |
| **Safety** | minimum bumper-to-bumper gap, collisions, red-light violations | all |
| **Real time** | MPC solve time (mean and max) as a function of N | all |


## 6. Goals (success criteria)

Reference case: N = 5 cars in simulation with the identified delay, v ≤ 1.2 m/s.
The IDM baseline numbers are measured first (milestone M1); the targets are relative to it.

**Core goals**
1. **No ghost jams:** with the MPC, the string ratio is ≤ 1 for every pair in S1 and S2,
   at a time gap where the IDM has a ratio > 1.
2. **Faster green-light start:** clearance time in S3 at least **20 % shorter** than IDM.
3. **Smoother:** total ∫a² dt in S1–S2 at least **20 % lower** than IDM.
4. **Safe:** zero collisions and zero red-light violations; minimum gap ≥ s_min
   (proposal 0.3 m, to be confirmed with the delay).
5. **Real time:** MPC for N = 5 solves in < 50 ms (controller at 20 Hz); we report how it
   scales up to N = 10.
6. **Real cars:** the MPC drives at least 2 real SVEAs (or 1 real car inside a simulated
   platoon) through S1 and S3 safely.

**Extra goals (if time allows)**
- CACC on the same scenarios: three-way comparison IDM / CACC / MPC.
- Robustness: with 100 ms extra delay or 10 % packet loss, still zero collisions (S6).
- Fallback when V2V is lost or wrong: fusion of V2V and LiDAR (brief-01).
- Replicated onboard MPC (each car solves the same problem) vs. one central computer.

**Not goals**
- Lateral control (the existing path follower is used as it is).
- Lane changes, overtaking, multi-lane traffic.
- Controlling the traffic lights (their timing is given; the cars only read it).


## 7. Milestones

| Date | Milestone | Content |
|------|-----------|---------|
| Fri 20 Nov | M0 Plan | this plan, task board, N-car simulation started |
| Fri 27 Nov | M1 Unit demos | N cars in sim with delay, scenarios + metrics, IDM baseline numbers, single-car MPC follower working |
| Fri 4 Dec | M2 Integration demos | centralized MPC for N = 5 in all scenarios, first comparison table, first real-car test |
| Sun 13 Dec | M3 Final demo + video | tuned MPC, final comparison, real-car demo, video |
| 4–8 Jan | Examination demo | half-day demo for external guests |

```mermaid
gantt
    dateFormat  YYYY-MM-DD
    title Team 3 main project
    section Simulation
    N-car sim + delay            :s1, 2026-11-19, 6d
    Scenarios + platoon state    :s2, 2026-11-23, 4d
    section Evaluation
    Metrics + IDM baseline       :e1, 2026-11-23, 5d
    Batch runs + comparison      :e2, 2026-11-30, 10d
    section MPC
    Literature + model           :m1, 2026-11-19, 4d
    Single-car MPC               :m2, 2026-11-23, 5d
    Centralized N-car MPC        :m3, 2026-11-30, 5d
    Traffic light + green start  :m4, 2026-12-01, 5d
    Tuning                       :m5, 2026-12-07, 5d
    section Real cars
    Mixed real/sim test          :r1, 2026-12-01, 4d
    Real-car demo                :r2, 2026-12-07, 5d
    section Extra
    CACC comparison              :x1, 2026-12-01, 6d
    V2V + LiDAR fusion           :x2, 2026-12-07, 6d
    section Milestones
    M1 Unit demos                :milestone, 2026-11-27, 0d
    M2 Integration demos         :milestone, 2026-12-04, 0d
    M3 Final demo + video        :milestone, 2026-12-13, 0d
```


## 8. Literature to read (useful for us)

To be checked by whoever takes the literature task; links are easy to find by title.

**The problem**
- Sugiyama et al. (2008), *Traffic jams without bottlenecks: experimental evidence for the
  physical mechanism of the formation of a jam*, New Journal of Physics. The ring-road
  experiment: our scenario S5 and a good intro slide.
- Stern et al. (2018), *Dissipation of stop-and-go waves via control of autonomous vehicles:
  field experiments*, Transportation Research Part C. One controlled car dampens waves.
- Lioris et al. (2017), *Platoons of connected vehicles can double throughput in urban roads*,
  Transportation Research Part C. The motivation for the green-light start.

**String stability (how to measure it)**
- Feng, Zhang, Li, Zheng (2019), *String stability for vehicular platoon control: definitions
  and analysis methods*, Annual Reviews in Control. Review, start here.
- Ploeg, van de Wouw, Nijmeijer (2014), *Lp string stability of cascaded systems: application
  to vehicle platooning*, IEEE Trans. Control Systems Technology.
- Besselink, Johansson (2017), *String stability and a delay-based spacing policy for vehicle
  platoons subject to disturbances*, IEEE Trans. Automatic Control (KTH).

**MPC for platoons**
- Dunbar, Caveney (2012), *Distributed receding horizon control of vehicle platoons: stability
  and string stability*, IEEE Trans. Automatic Control.
- Zheng, Li, Li, Borrelli, Hedrick (2017), *Distributed model predictive control for
  heterogeneous vehicle platoons under unidirectional topologies*, IEEE TCST.
- Turri, Besselink, Johansson (2017), *Cooperative look-ahead control for fuel-efficient and
  safe heavy-duty vehicle platooning*, IEEE TCST (KTH). MPC with safety constraints.

**CACC and degraded communication (extra)**
- Naus et al. (2010), *String-stable CACC design and experimental validation: a
  frequency-domain approach*, IEEE Trans. Vehicular Technology.
- Ploeg et al. (2015), *Graceful degradation of cooperative adaptive cruise control*,
  IEEE Trans. Intelligent Transportation Systems. Directly related to brief-01.

**Baseline**
- Treiber, Hennecke, Helbing (2000), *Congested traffic states in empirical observations and
  microscopic simulations*, Physical Review E. The IDM.

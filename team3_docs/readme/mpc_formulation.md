# Centralized MPC: full formulation

[← Back to the main README](../../README.md)

A single controller receives the states of all vehicles and optimizes their speed trajectories every **0.1 s** over a **4 s prediction horizon**. Only the first control input is applied; the optimization is then repeated using updated measurements.

## Prediction model

The continuous-time vehicle model of [System identification → Model used](system_id_and_model.md#model-used) is discretized exactly under a zero-order hold, with sampling time $\Delta t=0.1$ s. Defining $\alpha=e^{-\Delta t/\tau}$, the discrete-time dynamics are

$$
\left\lbrace
\begin{aligned}
v[k+1] &=
\alpha v[k]+(1-\alpha)u[k-d]\\
s[k+1] &=
s[k]+\tau(1-\alpha)v[k] + \left[\Delta t-\tau(1-\alpha)\right]u[k-d]
\end{aligned}
\right.
$$

The input delay is represented by an integer number of samples $d$, obtained from the identified actuation delay $\theta$ and the communication latency:

$$
d = \mathrm{round}\left(\frac{\theta + {\text{latency}}}{\Delta t}\right) = \mathrm{round}\left(\frac{0.18 + 0.011}{0.1}\right) = 2
$$

## State augmentation and multi-vehicle formulation

**1. Extend the state with the delays**

The previous commands are included in the state as a shift register. For a two-step delay the state for the $i$-th vehicle becomes:

$$
x_i[k]=
\begin{bmatrix}
s_i[k] \\ v_i[k] \\ z_{1,i}[k] \\ z_{2,i}[k]
\end{bmatrix},
\qquad
\left\lbrace
\begin{aligned}
z_{1,i}[k] &= u_i[k-1] \\
z_{2,i}[k] &= u_i[k-2]
\end{aligned}
\right.
$$

The delayed model can then be written as an ordinary linear system:

$$
\boxed{x_i[k+1]=Ax_i[k]+Bu_i[k]}
$$

**2. Stacking the fleet**

For $N$ vehicles, the fleet state is

$$
X[k]=
\begin{bmatrix}
x_1[k] \\ x_2[k] \\ \vdots \\ x_N[k]
\end{bmatrix}
$$

The prediction dynamics are block diagonal: vehicles do not physically influence one another in the model. Their coupling enters through the cost function and inter-vehicle gap constraints.

For a ring, the gaps are

$$
\begin{aligned}
g_i &= s_{i-1}-s_i-L_{\mathrm{car}}\\
g_1 &= s_N-s_1-L_{\mathrm{car}}+L_{\mathrm{ring}}
\end{aligned}
$$

## Objective function

The MPC minimizes speed-tracking error, gap error, relative-speed error and control variation for all ($N$) cars over a horizon of $H=40$ steps.

$$
\boxed{
\begin{aligned}
J ={}&
\sum_{j=1}^{H} w_j\sum_{i=1}^{N}
\Big[
q_v(v_i[j]-v_{\mathrm{ref}})^2 + q_g(g_i[j]-\bar g)^2 + q_{dv}(v_i[j]-v_{i-1}[j])^2
\Big]+\\
&+r_{du}\sum_{j,i}(u_i[j]-u_i[j-1])^2 + \sum(\rho_1\varepsilon+\rho_2\varepsilon^2)
\end{aligned}
}
$$

| Term | Purpose |
|---|---|
| $q_v(v_i-v_{\mathrm{ref}})^2$ | Track the reference speed |
| $q_g(g_i-\bar g)^2$ | Maintain uniform gaps |
| $q_{dv}(v_i-v_{i-1})^2$ | Match the speed of the preceding vehicle and damp waves |
| $r_{du}(\Delta u)^2$ | Avoid abrupt command changes |
| $\rho_1\varepsilon+\rho_2\varepsilon^2$ | Penalize minimum-gap violations |

Here, $\bar g$ is the mean gap determined by the ring geometry, and $\varepsilon$ is a non-negative slack variable for the soft minimum-gap constraint.

## Constraints

| Constraint | Form |
|---|---|
| Vehicle dynamics | $x_i[k+1]=Ax_i[k]+Bu_i[k]$ |
| Speed command | $0\leq u_i\leq1.5$ m/s |
| Acceleration limits | $-\tau a_{\mathrm{dec}}\leq u_i[j]-v_i[j+d]\leq\tau a_{\mathrm{acc}}$ |
| Minimum gap (soft) | $g_i\geq d_{\min}+hv_i-\varepsilon,\quad\varepsilon\geq0$ |
| String stability (optional, soft) | $\lvert e_i[j]\rvert\leq\gamma\max_{l}\lvert\hat e_{i-1}[l]\rvert+\sigma_i,\quad\sigma_i\geq0$ |

## Constraint interpretation and MPC options

- **Dynamics:** every predicted state must satisfy the discrete-time vehicle model, starting from the measured state.
- **Command bounds:** the speed set-point is constrained between 0 and 1.5 m/s.
- **Acceleration:** the bound limits how quickly the vehicle speed can follow the delayed command; it does not directly limit changes in the command itself.
- **Minimum gap:** the time-headway constraint is softened using $\varepsilon$, and is applied only after the dead time.

**String-stability option (`mpc_string_stab`).** Inspired by Wang et al. (CAC 2023).The idea: a disturbance must shrink as it travels backwards through the fleet.

The spacing error $e_i$ is how far vehicle $i$ is from where it should be, measured from the disturbed vehicle (or from a virtual vehicle at the mean speed if none is disturbed):

$$
e_i[j] = s_i[j] - s_{\mathrm{ref}}[j] + k_i\left(\bar g + L_{\mathrm{car}}\right)
$$

where $k_i$ counts how many places vehicle $i$ is behind the reference, and $\bar g + L_{\mathrm{car}}$ is one ideal slot. The constraint then asks, for every vehicle except the one directly behind the reference, and for every prediction step after the dead time:

$$
\lvert e_i[j]\rvert \leq \gamma \max_{l}\lvert \hat e_{i-1}[l]\rvert + \sigma_i[j], \qquad \gamma = 0.9
$$

- $\hat e_{i-1}$ is the error of the vehicle ahead in the **previous** MPC plan: it is a known number, so the constraint stays linear and the problem stays a QP.
- $\gamma < 1$ makes the error shrink from one vehicle to the next, we used $\gamma=0.9$.
- $\sigma_i \geq 0$ is a penalized slack: when a vehicle is braked from outside, the constraint can be violated instead of making the problem infeasible.

**Mixed traffic (`mpc_controlled`).** The MPC always solves the problem for the **whole fleet**, but sends commands only to the selected vehicles. For the other vehicles (IDM drivers, a vehicle braked on purpose, or the vehicle stopped at a red light), the command in the QP is fixed to their measured speed: the MPC predicts them at constant speed and plans the controlled vehicles around them, without trying to steer them. Their acceleration and string-stability constraints are dropped, and no command is published for them.

## Numerical implementation, solver and safety mechanisms

- **Optimization problem:** a sparse, convex quadratic program (QP), with 1,694 variables for seven vehicles.
- **Solver:** OSQP. The matrices are built once; at each control step, only vectors such as the measured state, mean gap, previous command and controlled-vehicle selection are updated.
- **Warm start:** the previous solution is shifted by one step and used to initialize the next solve.
- **Solve time:** approximately 2 ms in a typical iteration; about 50 ms for the first cold solve, within the 100 ms control period.
- **Terminal weight:** the final prediction step is weighted five times more ($w_H=5$), as a lightweight alternative to a terminal constraint.
- **Fallback:** if OSQP fails, the previous plan shifted by one step is used. If a vehicle state is older than 0.5 s, no command is published; after 0.3 s, each vehicle falls back to its own IDM.

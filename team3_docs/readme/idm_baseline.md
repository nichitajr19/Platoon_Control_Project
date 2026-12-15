# Baseline: Intelligent Driver Model (IDM)

[← Back to the main README](../../README.md)

The **Intelligent Driver Model (IDM)** represents a human-like driver following the vehicle ahead. Each car computes its acceleration using its own speed, the gap and the relative speed to its leader.

$$
\left\lbrace
\begin{aligned}
\dot{s}_i &= v_i \\
\dot{v}_i &= a\left[1-\left(\frac{v_i}{v_0}\right)^4-\left(\frac{g_i^{\ast}}{g_i}\right)^2\right],
\qquad g_i^{\ast} = g_0+v_iT+\frac{v_i\Delta v_i}{2\sqrt{ab}}
\end{aligned}
\right.
$$

| Parameter | Meaning | Value |
|---|---|---:|
| $s_i$ | Vehicle position along the ring | Measured |
| $v_i$, $g_i$ | Vehicle speed and bumper-to-bumper gap | Measured |
| $\Delta v_i$ | Own speed minus leader speed | V2V |
| $v_0$ | Desired speed | 1.2 m/s |
| $a$ | Maximum acceleration | 0.5 or 1.0 m/s² |
| $T$ | Desired time gap | 0.8–1.5 s |
| $g_0$, $b$ | Minimum gap and comfortable deceleration | 0.5 m, 1.0 m/s² |

## Interpreting the IDM equation

- The free-road term $1-(v_i/v_0)^4$ drives the vehicle towards its desired speed.
- The interaction term $(g_i^{\ast}/g_i)^2$ reduces acceleration when the actual gap is smaller than the desired gap.
- The desired gap $g_i^{\ast}$ increases with speed through $v_iT$, and with closing speed through the relative-speed term.

## Ghost-jam experiment

We simulated seven IDM-controlled vehicles on the ring, all with the identified actuation delay. One vehicle was slowed to **0.2 m/s for 3 seconds**.

<p align="center">
  <img src="../ring_ghost_jam/ring_speeds_a10_T15.png" width="32%" alt="Vehicle speeds over time, a = 1.0, T = 1.5 s">
  <img src="../ring_ghost_jam/ring_speeds_a10_T08.png" width="32%" alt="Vehicle speeds over time, a = 1.0, T = 0.8 s">
  <img src="../ring_ghost_jam/ring_speeds_a05_T10.png" width="32%" alt="Vehicle speeds over time, a = 0.5, T = 1.0 s">
</p>

The outcome depends on the driver parameters:

- $a=1.0,\ T=1.5$ s: the wave fades in approximately 40 s.
- $a=1.0,\ T=0.8$ s: every vehicle stops once; uniform flow returns after about one minute.
- $a=0.5,\ T=1.0$ s: the wave persists, with vehicles repeatedly stopping and restarting.

## Space-time diagram

The diagram shows position along the ring over time. The dark band moving backwards represents the propagating traffic jam.

<p align="center">
  <img src="../ring_ghost_jam/ring_spacetime.png" width="900" alt="Space-time diagram of the three IDM scenarios">
</p>

## String stability

A vehicle string is **string stable** when a disturbance does not grow as it propagates through the vehicle chain. In terms of spacing errors $e_i$, the desired condition is

$$
\Vert e_i\Vert _\infty \leq \Vert e_{i-1}\Vert _\infty,
\qquad \forall i
$$

**Notice that:** vehicle $i-1$ is the one directly ahead of vehicle $i$

The third IDM configuration is **string unstable**: each vehicle brakes harder than the one ahead. On a ring, the amplified wave circulates and persists. The MPC includes an optional set of constraints to promote string stability (see [MPC formulation](mpc_formulation.md#constraint-interpretation-and-mpc-options)).

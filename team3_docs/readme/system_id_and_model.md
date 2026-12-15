# System identification and vehicle model

[← Back to the main README](../../README.md)

The SVEA does not receive acceleration commands directly. Its input is a **speed set-point**, which is followed with a delay and first-order actuator dynamics. We identified these dynamics from step-response experiments on the real vehicle and reproduced them in simulation.

## Identified actuator dynamics

<p align="center">
  <img src="../step_identification/fig1_one_step.png" width="700" alt="Real SVEA speed step response showing dead time and first-order rise">
</p>

| Parameter | Identified value |
|---|---:|
| Dead time while moving: [ $\theta$ ] | 0.18 s |
| Dead time from standstill: [ $\theta$ ] | 0.36 s |
| Time constant: [ $\tau$ ] | 0.33 s |
| Braking limit | 1.3 m/s² |

## Identified actuator static speed map

The speed command also differs from the achieved steady-state speed. The static speed map compensates for this nonlinearity: the vehicle settles at approximately 1.5 times the raw command, does not move below a command of 0.15, and can be 6–11% slower with a lower battery.

<p align="center">
  <img src="../step_identification/fig3_static_map.png" width="560" alt="Static map between speed command and steady-state speed">
</p>

## Model derivation: from a double integrator to the identified dynamics

A basic longitudinal model uses position $s$, speed $v$, and acceleration $a$:

$$
\left\lbrace
\begin{aligned}
\dot{s}(t) &= v(t) \\
\dot{v}(t) &= a(t)
\end{aligned}
\right.
$$

For the SVEA, the input is a speed command $u$, not acceleration. The identified transfer function from command to vehicle speed is

$$
G(s)=\frac{V(s)}{U(s)}
=\frac{K }{\tau s+1}e^{-\theta s}
$$

where $K$ is the static gain, $\theta$ the dead time and $\tau$ the time constant. The corresponding time-domain model is

$$
\left\lbrace
\begin{aligned}
\dot{s}(t) &= v(t) \\
\dot{v}(t) &= \frac{K u(t-\theta)-v(t)}{\tau}
\end{aligned}
\right.
$$

The static speed map compensates for $K$, making the effective gain approximately one: this gives the model used below.

## Model used

With the static speed map compensating the gain ($K \approx 1$), each vehicle is modelled as a first-order lag with dead time on the speed command:

$$
\left\lbrace
\begin{aligned}
\dot{s}(t) &= v(t) \\
\dot{v}(t) &= \frac{u(t-\theta)-v(t)}{\tau}
\end{aligned}
\right.
$$

with $\theta = 0.18$ s while moving (0.36 s from standstill) and $\tau = 0.33$ s. This model is used in the simulator, in the IDM experiments and in the MPC prediction model ([MPC formulation](mpc_formulation.md)).

## Actuation delay in simulation

The original simulator applied speed commands instantaneously, producing unrealistically ideal vehicle behaviour and preventing ghost jams from emerging. With `actuation_model:=real`, the simulated vehicle follows the identified first-order model and delay.

<p align="center">
  <img src="../sim_delay/fig2_vs_real_car.png" width="800" alt="Step response comparison between real SVEA, original simulator and modified simulator">
</p>

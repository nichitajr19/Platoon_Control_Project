| scenario | a | T | after the slowdown | speed [m/s] | flow [cars/min] | stopped [%] | a² [/car/min] | min gap [m] |
|---|---|---|---|---|---|---|---|---|
| IDM | 1.0 | 1.5 | fades in 40 s | 0.69 | 19.0 | 0.0 | 0.04 | 1.34 |
| IDM | 1.0 | 0.8 | fades in 64 s | 0.90 | 24.8 | 1.3 | 1.43 | 0.42 |
| IDM | 0.5 | 1.0 | never ends | 0.64 | 17.4 | 21.6 | 2.71 | 0.21 |
| MPC, all 7 | 1.0 | 1.5 | fades in 12 s | 0.77 | 21.2 | 0.0 | 0.07 | 1.53 |
| MPC, all 7 | 1.0 | 0.8 | fades in 15 s | 1.19 | 32.1 | 0.0 | 0.05 | 1.30 |
| MPC, all 7 | 0.5 | 1.0 | fades in 11 s | 1.14 | 31.3 | 0.0 | 0.44 | 0.74 |
| MPC + SS pf | 1.0 | 1.5 | fades in 5 s | 0.77 | 21.2 | 0.0 | 0.06 | 1.55 |
| MPC + SS pf | 1.0 | 0.8 | fades in 6 s | 1.18 | 32.2 | 0.0 | 0.18 | 1.25 |
| MPC + SS pf | 0.5 | 1.0 | fades in 5 s | 1.15 | 31.4 | 0.0 | 0.08 | 1.41 |
| MPC + SS paper | 1.0 | 1.5 | fades in 11 s | 0.77 | 21.2 | 0.0 | 0.08 | 1.51 |
| MPC + SS paper | 1.0 | 0.8 | fades in 7 s | 1.20 | 32.7 | 0.0 | 0.04 | 1.30 |
| MPC + SS paper | 0.5 | 1.0 | fades in 12 s | 1.15 | 31.6 | 0.0 | 0.08 | 1.49 |
| MPC on 3 of 7 | 1.0 | 1.5 | fades in 24 s | 0.70 | 19.2 | 0.0 | 0.05 | 1.41 |
| MPC on 3 of 7 | 1.0 | 0.8 | fades in 19 s | 0.95 | 26.1 | 0.0 | 0.05 | 1.42 |
| MPC on 3 of 7 | 0.5 | 1.0 | fades in 28 s | 0.89 | 24.4 | 0.0 | 0.06 | 1.20 |
| MPC on 1 of 7 | 1.0 | 1.5 | fades in 30 s | 0.69 | 19.1 | 0.0 | 0.05 | 1.43 |
| MPC on 1 of 7 | 1.0 | 0.8 | fades in 27 s | 0.95 | 25.9 | 0.0 | 0.04 | 1.39 |
| MPC on 1 of 7 | 0.5 | 1.0 | fades in 63 s | 0.84 | 23.2 | 0.0 | 0.39 | 0.54 |
| MPC on in the jam | 1.0 | 1.5 | fades in 36 s | 0.73 | 19.4 | 0.3 | 0.46 | 0.87 |
| MPC on in the jam | 1.0 | 0.8 | fades in 53 s | 1.07 | 28.5 | 0.5 | 1.03 | 0.48 |
| MPC on in the jam | 0.5 | 1.0 | fades in 62 s | 0.92 | 24.7 | 8.5 | 1.40 | 0.23 |

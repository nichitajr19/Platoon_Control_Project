# Design Brief: Combining V2V and LiDAR to follow the car ahead
Last updated: 2026-11-17


## Problem
Our follower car (IDM car following) knows where the car ahead is **only from V2V**:
the leader sends its position and speed, and the follower computes the gap from them.
If V2V fails, the follower is blind:
- **Lost messages:** after 0.5 s without messages the follower assumes the leader has
  stopped and brakes, even if the leader is still driving.
- **Wrong messages:** if the leader sends a wrong position (e.g. bad localization),
  the follower trusts it anyway.

The car also has a front LiDAR, which measures the distance to the car ahead directly.
It does not depend on communication, but it is noisy and can lose the target (e.g. in curves).

The two sources fail in different situations, so using both should give a follower
that is more accurate and keeps working when one of them fails.


## Context
- SVEA cars on floor2, speed ≤ 3 m/s, one lane, traffic lights.
- V2V already works (`fleet_publisher`: position, speed and acceleration of each car).
- A LiDAR perception node exists (Clemens' `perception.py`) but has not been tested
  on the real car yet.


## Goals
Measured first in simulation, then on the real car.

1. **Better gap estimate.** With both sources working, the estimated gap is closer to the
   real one than with V2V alone or LiDAR alone (target: error ≤ 0.1 m on average).
2. **No unnecessary stops when V2V is lost.** If V2V stops working for a few seconds while
   the leader keeps driving, the follower keeps following using the LiDAR and does not stop.
3. **Safe with wrong V2V data.** If V2V sends a wrong position, the follower notices that it
   disagrees with the LiDAR and never gets closer than the minimum gap (0.8 m).
4. **Works on the real car** at the same rate as the controller (≥ 20 Hz).
5. **Closer following when the estimate is good.** The follower uses the uncertainty of the
   estimate to choose its distance: with both sources it keeps a smaller time gap than with
   V2V alone, with the same minimum gap.
6. **Objects without V2V.** If an object without V2V gets between the follower and the
   leader (cut-in), the follower brakes for the object and does not trust the V2V gap.


**Not goals:**
- tracking many objects or obstacles all around the car (only the car ahead);


## Initial Ideas
- A **Kalman filter** that estimates the gap and the leader speed, updated by two
  measurements: the gap from the LiDAR and the gap/speed from V2V.
- The uncertainty of the Kalman filter sets the time gap: small when both sources agree,
  larger when only one is available.
- Stretch: use the leader's acceleration from V2V (CACC), or let the leader share what its
  LiDAR sees, so the follower knows about obstacles it cannot see.
- If one source is missing, the filter simply continues with the other one.
- If the two sources disagree too much for a while, trust the LiDAR (it measures directly).
- Test everything in simulation first by adding noise, delay and message loss on purpose.


## Open Questions
- How well does the LiDAR see another SVEA, and up to what distance?
- How large is the real V2V delay?
- What can we use as the "true" gap on the real car to measure the error?
- Does the LiDAR keep seeing the leader in the curves of floor2?

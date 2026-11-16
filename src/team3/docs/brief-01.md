# Design Brief: [working title]
Last updated: 2026-11-16

## Problem
What problem are we solving? What is wrong or uncertain? Who experiences it?

In urban multi-vehicle traffic, human-like car-following behavior amplifies small speed perturbations upstream—creating "ghost" traffic jams—and introduces cumulative reaction delays when a queue of vehicles accelerates from a standstill after a red traffic light turns green. Both the individual vehicles (experiencing unnecessary braking, stop-and-go discomfort, and higher energy consumption) and the broader smart-city transport network (suffering reduced intersection throughput and congestion) are negatively affected.

## Context
Where is this happening, and what limits do we face? Include relevant background,
constraints, or related systems. Avoid writing a textbook-like background.

* **Existing Baseline:** We currently have a static path follower for lateral guidance, an Intelligent Driver Model (IDM) longitudinal controller capable of stopping at red lights and following a lead vehicle via V2V communication (in a human manner).

* **System Constraints:** Vehicles must operate safely within limitations through dead times in the SVEAs actuators, actuator limits, grip limits, ...

## Goals
What outcomes would define success? What’s explicitly *not* a goal?

**Success Criteria (Measurable Behaviors):**
1. **Prevent Ghost Jams (String Stability):** Attenuate upstream velocity disturbances across a group of more than 2 vehicles such that the peak deceleration and velocity overshoot of each following vehicle is strictly smaller than that of its predecessor during sudden lead-vehicle braking events.
2. **Improve Traffic Light Launch Efficiency:** Reduce total group clearance time through a traffic light intersection by at least 20% compared to our baseline sequential IDM controller when starting from a full stop at a red-to-green transition.
3. **Enhance Traffic Fluidity & Comfort:** Attenuate upstream velocity disturbances across a group of more than 2 vehicles such that the peak acceleration and velocity undershoot of each following vehicle is strictly smaller than that of its predecessor during sudden lead-vehicle acceleration events. (same as goal1 but for acceleration scenarios)
4. **Guarantee Safety Under Imperfections:** Maintain a minimum safe inter-vehicle distance ($> 0.2\text{ m}$) with zero collisions or red-light violations

** *not* a goal is this: **
1. implement longitudinal mpc
2. use a decentralized controller that gives an acceleration input to every vehicle


## Initial Ideas
A few bullets of early thoughts or directions to explore.

* **Centralized / Cooperative Multi-Vehicle Longitudinal MPC:** Develop a dedicated longitudinal Model Predictive Controller from scratch that optimizes the velocity profiles of the entire vehicle group rather than controlling each car in isolation. By formulating a coupled multi-vehicle longitudinal dynamics model over a prediction horizon, the controller takes in the current velocities and inter-vehicle distances of all participating cars and computes optimal acceleration commands for the group simultaneously. The cost function balances tracking each vehicle's desired cruising velocity against maintaining safe, target inter-vehicle headway distances (and penalizing excessive acceleration/jerk), naturally damping velocity waves before they form ghost jams and synchronizing the group's launch when transitioning from a red to a green light—while leaving lateral steering to our existing path follower and building upon our current traffic-light handling.

## Open Questions
What do we need to learn or validate next?

* **Centralized vs. Replicated Onboard Execution:** Is it better to run the multi-vehicle MPC centrally (on a base-station laptop or a designated leader car) and broadcast optimal velocity commands to the rest of the group, or to run identical instances of the MPC onboard each vehicle? Running replicated controllers locally avoids broadcasting control commands, though minor state-synchronization discrepancies between cars could cause slight divergence in their computed plans.

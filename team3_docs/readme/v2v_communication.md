# Vehicle-to-vehicle communication

[← Back to the main README](../../README.md)

Each vehicle publishes its state as a JSON message at **10 Hz**, including position, speed, acceleration, sequence number and timestamp. The IDM uses the leader's state, while the centralized MPC receives the states of the whole fleet.

Vehicles can run on separate PCs. **FleetMQ** transports ROS topics between machines over WebRTC.

<p align="center">
  <img src="../media/diagrams/v2v_architecture.svg" width="100%" alt="V2V architecture: the leader state goes from PC A through FleetMQ to the follower on PC B; the central MPC receives all states">
</p>

## Communication architecture and implementation

- `v2v_gate` publishes the vehicle's own state.
- `v2v_receiver` receives the leader's state.
- `v2v_link_monitor` stops a vehicle if its leader's state has been missing for more than 0.5 s.
- `v2v_batcher` aggregates local states into one array every 20 ms. This avoids message overwriting when several vehicles publish within the same 5 ms window. Losses between PCs decreased from 5–87% per vehicle to 2%.
- `ros_fmq_bridge` forwards ROS topics to and from FleetMQ.

## Latency

Measured one-way latency was approximately 27 ms between Italy and Sweden, and 4–11 ms between a real SVEA and a lab PC.

> **Curiosity:** I do not have a desktop PC in Sweden. My PC stayed at home in Italy, and I used it remotely from an iPad over a VPN. That is why there is an Italy–Sweden latency figure: in some early test part of the fleet was literally running in another country.

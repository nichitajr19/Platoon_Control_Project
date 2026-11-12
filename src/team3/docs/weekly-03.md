# Week 3

## Updates (Required for each member)

- [Stefano] worked on the V2V communication between vehicles: wrote three ROS 2 nodes (`v2v_gate`, `v2v_receiver`, `v2v_link_monitor`) that send the leader's state as the JSON agreed with      the other teams, unpack it for the IDM and detect a loss of communication; set up the FleetMQ bridge on the real car and tested the exchange with Team 4 in both directions.
- [Yuhao] worked on implementing IDM following algorithm on ACC tasks and test it.
- [Clemens] worked on obstacle detection and Obstacle Velocity Estimation
- [Nichita] worked on testing the Cooperative ACC and on its safety analysis
    - fixed the static gain, both in simulation and real car by inverting speed map from a more extensive step-response analysis
    - test suite in simulation: 5 edge scenarios
    - safety metric: RSS margin, safe = m ≥ 0 at every instant

## Blockers

- [Stefano] spent a lot of time getting the FleetMQ communication to start on the real car. The bridge was installed in the container (after finding out which Dockerfile the build actually   uses), but `bridge_node` waited forever for the datastreamer: only the Node for the terminal (`access`) was running, and the data Node (`stream`) had no data configuration and was not      started. Solved with the professor's hint: `fleetmq config set svea7` and `fleetmq start stream`.
- [Stefano] The exchange with Team 4 did not work at first: our JSON was published at 10 Hz but they did not receive it. It worked once both cars used the same FleetMQ data configuration.  
- [Stefano] The instructions to set up FleetMQ data communication on the cars were unclear and incomplete. I had to spend a lot of time to undestand how to set up and how to make the         bridge and the node work. A short step-by-step guide would have saved most of the time.
- [Clemens] spent two days on writing the perception, then testing failed since the network was not working and thus foxglove was not working
- [Clemens] also had other assignments thus was not able to work more than 20h on the project this week.
- [Nichita] the ACC works on the real car, but the edge cases (hard brake, V2V loss, red light) have been measured only in simulation
- [Nichita] no formal stability analysis yet: the IDM is nonlinear and the loop has delays, so stability and safety are only shown by tests, not proven (no phase/gain margin, root locus or invariant-set argument)

## Team Solutions

- [Nichita] run the full test suite on the real car and compare the safety margin with simulation
- [Nichita] ask for guidance on the theoretical stability analysis: which approach fits our setup best (phase/gain margins and root locus on the linearized loop, or invariant sets / control barrier functions...)
- [Name #3] will help [Name #4] with Python
- [Name #2] will allocate more time this week

## Extra resources 

### Writing GitHub Markdown

It's just like normal markdown, but with extra stuff that integrates well with
GitHub (mentioning commits, issues, etc)!

See more [here](https://docs.github.com/en/get-started/writing-on-github/getting-started-with-writing-and-formatting-on-github/basic-writing-and-formatting-syntax).

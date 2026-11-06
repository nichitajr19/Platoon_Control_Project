# Week 2

## Updates (Required for each member)

- [Name #1] worked on ...
- [Yuhao] worked on IDM method mainly
    - implement a minimum-time method (not used in group solution)
    - implement IDM method
- [Nichita] worked on the minimum-time speed planner and on shared test tools
    - implemented a min_time speed planner: stop/go decision from the light state and time left, braking curve v = √(2a(d − margin)) with a rate limiter
    - helped [Stefano] identify the real car with step tests: ≈ 0.55 s delay when braking, static gain ×1.3–1.56 (not constant); the simulator has no delay and gain ×0.79
    - added actuation-delay compensation to the braking curve (v = √(2a(d − margin − v·t_lag))), switchable with the launch flag `delay_comp`
    - real car: without compensation the car runs the red light; with t_lag = 0.3 s it stops (15 stops in 10 min) but right on the line, so t_lag = 0.6 s is the next test
    - shared tools for the team: `acc_estimator` node (filtered acceleration), `eval_run.py` (lap time, ∫a² dt, stops, red-light crossings, stop distance) and the simulation test protocol (`team3_docs/sim_protocol.md`)
    - prepared the plots and slides for the presentation
- [Clemens] worked mainly on MPC implementation this week
    - deep reading of the mpc code in svea_examples
    - adapting existing mpc, first only path tracking, later implementing traffic light logic from the static_path_follower
    - Also did some git cleanup on monday to set a level playing field for everyone
    - Preperation of Plots for the slides
    - still have to ask TA's if the mpc will also run in non-sim enviroment, it looks a bit as if it utilizes some kind of motion capture
    - The MPC startet working pretty much last minute and I had to rush to make everything work for the presentation, there will be cleanup and further tuning needed!

## Blockers
- [Nichita] svea7 stopped localizing during the last tests (AMCL does not activate, also after a full power cycle), so the t_lag = 0.6 s test on the real car is not done yet
- [Nichita] the simulator does not model the actuation delay and the real static gain, so results in simulation are too optimistic for braking
- [Clemens] I got blocked by plenty of MPC infeasibility errors during implementation, I now found a way how to avoid it, it might be a bit too restrictive for the future (hard constraint max-velocity)
- 

## Team Solutions
- [Nichita] the TAs will check the hardware/localization on svea7; then repeat the real-car test with t_lag = 0.6 s
- [Nichita] next: calibrate the static gain (map requested speed → command) and add the same delay and gain to the simulation tests
- [Name #3] will help [Name #4] with Python
- [Name #2] will allocate more time this week

## Extra resources 

### Writing GitHub Markdown

It's just like normal markdown, but with extra stuff that integrates well with
GitHub (mentioning commits, issues, etc)!

See more [here](https://docs.github.com/en/get-started/writing-on-github/getting-started-with-writing-and-formatting-on-github/basic-writing-and-formatting-syntax).

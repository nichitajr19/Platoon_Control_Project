# Week 1

## Updates (Required for each member)

- [Clemens] worked on introduction Tasks
    - realized the path planning is the main cause of overshoot
    - implemented path smoothing
    - tried to implement adaptive lookahead depending on error, without success 
- [Yuhao] worked on introduction Tasks
    - implement some practice on reducing overshoot while turning (changing goals)
    - implement some practice on dealing with obstcales
    - tried to implement the parking, which is not success and still in progress.
- [Nichita] worked on introduction Tasks
    - implemented path filleting: each 90° corner of the waypoint path is replaced by a tangent circular arc
    - implemented a tracking-error metric: published as a `std_msgs/Float64` topic and plotted live in Foxglove
    - set up an A/B comparison in simulation (`svea_a` improved vs `svea_b` original)
- [Name #4] worked on ...

## Blockers

- [Clemens] had to familiarize himself with wsl and docker as he never used it before
    - also rosonic is just confusing me right now, since I never used it before
- [Clemens] Main Problem: Bad Task description, what are we supposed to do right now? What is our Goal? 
- [Yuhao] spending much time on familiarizing the tutorial and code (mainly interfaces)
- [Nichita] on svea7 the vehicle does not localize: the wheel odometry topics stay silent while the wheels turn, so the demo on the real vehicle is not working yet
- [Nichita] spent time on Docker/WSL and Foxglove connectivity (host network does not work on Docker Desktop)

## Team Solutions

- [Nichita] will ask the course staff about the wheel odometry on svea7 (or try another vehicle)
- [Name #2] will allocate more time this week

## Extra resources 

### Writing GitHub Markdown

It's just like normal markdown, but with extra stuff that integrates well with
GitHub (mentioning commits, issues, etc)!

See more [here](https://docs.github.com/en/get-started/writing-on-github/getting-started-with-writing-and-formatting-on-github/basic-writing-and-formatting-syntax).

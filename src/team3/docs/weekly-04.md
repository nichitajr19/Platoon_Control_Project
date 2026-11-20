# Week 4

## Updates (Required for each member)

- [Stefano] worked on:
  - Brief 01 (combining V2V and LiDAR to follow the car ahead), together with [Nichita]
  - His own proposal of the implementation plan for brief 00 (ordered steps, weekly schedule with a plan A and a plan B, metrics, what to cut if time runs short, and open questions)
  - Presenting the plan to the team, to be merged with the others' plans into the final team plan
  - Slides on the metrics, scenarios and goals of brief 00 for the team presentation
- [Yuhao] worked on:
  - Merging week 3's outcome into main branch for further development.
  - Try to add more vehicles into simulation as team's plan, but failed for now.
  - Slides on the timetable of project work for the team presentation
  - Brief 00, with main contribution from [Clemens]
- [Nichita] worked on:
  - Brief 01 (combining V2V and LiDAR to follow the car ahead), together with [Stefano]; after the workshop feedback it became an add-on of brief 00: the fallback of the cooperative MPC when V2V is lost or wrong
  - Project planning with the team: the problem (ghost jams and slow starts at green), the test scenarios, the metrics (string stability, clearance time, ∫a², minimum gap) and the goals
  - The roadmap of the project as an XMind map (macro goals and tasks, core vs extra, status of each task)
  - A first literature list for the literature review (string stability, MPC for platoons, CACC, graceful degradation of CACC)
  - Slides on brief 01 and on the roadmap for the team presentation
- [Name #4] worked on ...

## Blockers

- [Nichita] the simulator still has no actuation delay (real car: 0.3–0.55 s dead time), so ghost jams may not appear in simulation and the IDM baseline would look better than on the real car

- [Name #4] had trouble with Python
- [Name #2] did not have much time this week

## Team Solutions

- [Nichita] will add the identified dead time and first-order lag to the simulated car (switchable) and check it with a step test against the real car

- [Name #3] will help [Name #4] with Python
- [Name #2] will allocate more time this week

## Extra resources 

### Writing GitHub Markdown

It's just like normal markdown, but with extra stuff that integrates well with
GitHub (mentioning commits, issues, etc)!

See more [here](https://docs.github.com/en/get-started/writing-on-github/getting-started-with-writing-and-formatting-on-github/basic-writing-and-formatting-syntax).

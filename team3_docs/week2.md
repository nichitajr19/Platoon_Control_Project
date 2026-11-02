This is a prototype that minimally implements the `minimum_time` method. The scenario is the full loop containing two traffic lights. 

*Created and modified on 11.2.*

**Before running:** Make not change files in the svea_examples package, the changed files should be in the my_examples package 

**How to run:**
* Terminal 1: `ros2 launch el2425 traffic_light.xml`
* Terminal 2: `ros2 launch my_examples floor2.launch.py`

**Modified and task-related contents:**

1. `src/el2425/launch/traffic_light.xml`: Lines 5-6 modified the traffic light's position to place it on the driving trajectory for easier visualization.
2. `src/my_examples/scripts/static_path_follower.py`: added traffic light logic, target speed is set to 1.2 usually, but if the traffic light is red and if we are in proximity to that traffic light then we will set target speed to zero.
Other modifications are not important.
This is a prototype that minimally implements the `minimum_time` method. The scenario is the first edge, containing only one traffic light and one robot.

*Created and modified on 11.2.*

**Before running:** Make sure you have switched to the `yuhao_week_2` branch.

**How to run:**
* Terminal 1: `ros2 launch el2425 traffic_light.xml`
* Terminal 2: `ros2 launch svea_examples floor2.launch.py`

**Modified and task-related contents:**

1. `src/el2425/launch/traffic_light.xml`: Lines 5-6 modified the traffic light's position to place it on the driving trajectory for easier visualization.
2. `src/svea_examples/launch/floor2.launch.py`: Line 6 retains only the first edge of the trajectory; Lines 43-44 retain only the `svea_a` vehicle.
3. `src/svea_examples/launch/static_path_follower.py`: Line 154 added a hardcoded traffic light position; Lines 157-158 initialize the traffic light state and remaining time; Lines 161-185 added Subscriber functions for `/light_a/state` and `/light_a/time_left`; Lines 209-212 stop before red lights and maintain a speed of 1.2 m/s at all other times.

Other modifications are not important.
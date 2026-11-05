This is a prototype that implements the `minimum_time` and `IDM` (Intelligent Driver Model) methods. This edition uses Nikita's trajectory and has two lights.

*Created and modified on 11.2.*
*Modified on 11.3.*

**Before running:** Make sure you have switched to the `yuhao_week_2` branch.

**How to run:**
* Terminal 1: `ros2 launch el2425 traffic_light.xml`
* Terminal 2: `ros2 launch my_examples floor2_yuhao.launch.py`

**Modified and task-related contents:**

**11.3 Modifications:**
* Completed the IDM (Intelligent Driver Model) method and refactored the code structure and some code files.
* Added a `strategy` parameter in `src/my_examples/launch/floor2_yuhao.launch.py` and `src/my_examples/launch/static_path_follower_yuhao.py`. It now supports two strategies: `"minimum_time"` and `"IDM"`. To switch strategies, modify the `strategy` parameter on Line 18 of `floor2_yuhao.launch.py` to the desired strategy.
* In `static_path_follower_yuhao.py`: 
   * Line 251 added a state variable to record the previous velocity and initialized it.
   * Line 336 updates this state variable.
   * Line 329 replaced the inline velocity decision logic with a call to the function `self.velocity_control`, which is defined at Line 339.
   * Lines 349-383 implemented the IDM method, with some parameters can be tuned.

**11.2 Modifications (Prior implementations):**
1. `src/el2425/launch/traffic_light.xml`: Lines 5-6 modified the traffic light's position to place it on the driving trajectory for easier visualization. Lines 14-23 added a new traffic light.
2. `static_path_follower_yuhao.py`: 
   * Line 241-242 added two hardcoded traffic light positions.
   * Lines 245-248 initialize the traffic light state and remaining time.
   * Lines 260-310 added subscriber callbacks for `/light_x/state` and `/light_x/time_left`, where `x` can be `a` or `b`.
   * Lines 341-347 (inside `velocity_control`) stop before red lights and maintain the target speed at all other times.

Other modifications are not important.

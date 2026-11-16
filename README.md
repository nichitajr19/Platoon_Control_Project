This is a prototype that implements the IDM follower over the model of the second week.

*Created on 11.9.*

**Before running:** Make sure you are on the `yuhao_week_3` branch, and uncomment the `svea_a` part of `INITIAL_POSES` at Line 64 (already uncommented in the current version).

**How to run:**
* Terminal 1: `ros2 launch my_examples floor2_yuhao.launch.py`

**Modified and task-related contents:**

* **`src/my_examples/launch/floor2_yuhao.launch.py`**
  * Lines 55-72 (`not is_sim` branch): Added a fake robot (`svea_b`, using my `minimum_time` method) for real-system testing, but this feature is currently under testing.
  * Lines 126-157 (`is_sim` branch): Added a second robot `svea_b`. `svea_a` uses the IDM method to follow `svea_b` and handles traffic light-related logic with the IDM method. Whether to follow is determined by the `follow_mode` parameter in `static_path_follower_yuhao.py`. Currently, only robots with `follow_mode = True` are supported to follow robots with `follow_mode = False`.

* **`src/my_examples/scripts/static_path_follower_yuhao.py`**
  * Lines 257-264, 323-347, 388-398: Provided the odometry publisher and subscriber related logic and functions.
  * Lines 369-378: Completed the speed control logic of the following module, and took the minimum value with the speed of the traffic light module to ensure safety.
  * Lines 441-464: Provided the specific implementation of the following module's speed control.
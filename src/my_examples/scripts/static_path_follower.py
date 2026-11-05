#! /usr/bin/env python3

import numpy as np

from svea_core.interfaces import LocalizationInterface
from my_examples.controllers.pure_pursuit import PurePursuitController
from svea_core.interfaces import ActuationInterface, ShowMarker, ShowPath
from svea_core import rosonic as rx

from functools import partial
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Float32, Float64, Empty
from rclpy.qos import QoSProfile, DurabilityPolicy
from my_examples.path_utils import fillet_path, cross_track_error, distance_along_path
from my_examples.controllers.speed_planner import SpeedPlanner



class static_path_follower(rx.Node):

    r"""Pure Pursuit example script for SVEA.

    #**Background**

    This script implements a Pure Pursuit controller that follows a rounded,
    closed path. The path is defined by a set of points, and the controller
    computes steering and velocity while respecting traffic lights and nearby
    map obstacles.

    The script also includes visualization of the goal and the path being
    followed.

    #**Preparation**

    TODO: Add instructions for setting up the teleoperation environment.

    #**Simulation**

    To run the Pure Pursuit example in simulation, you can use the following command:
    ```bash
    ros2 launch svea_examples floor2.launch.py is_sim:=true
    ```
    This launch file includes the following components, with example parameters:

        # Initial state of the robot (x, y, yaw, velocity)
        state:=[-7.4, -15.3, 0.9, 0.0] 
        # Points defining the path to follow. Each point is a string representation of a list.
        points:=['[-2.3,-7.1]','[10.5,11.7]','[5.7,15.0]','[-7.0,-4.0]'] 

    Attributes:
        points: List of points defining the path to follow.
        actuation: Actuation interface for sending control commands.
        localizer: Localization interface for receiving state information.
        goal_mark: ShowMarker for visualizing the goal.
        path: ShowPath for visualizing the path.
    """

    map_qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL
    )

    DELTA_TIME = 0.1

    points = rx.Parameter([-2.3, -7.1, 10.5, 11.7, 5.7, 15.0, -7.3, -4.3])
    target_velocity = rx.Parameter(1.2)
    fillet_radius = rx.Parameter(0.8)
    real_ld = rx.Parameter(False)
    wait_for_go = rx.Parameter(False)
    speed_mode = rx.Parameter('constant')   # 'constant' | 'min_time' | 'min_energy'
    is_sim = rx.Parameter(True)
    light_names = rx.Parameter(['light_a', 'light_b'])   # traffic light nodes: topics /<name>/state and /<name>/time_left
    light_pos = rx.Parameter([0.0, 0.0, 0.0, 0.0])        # stop lines as [x1, y1, x2, y2, ...], same order as light_names
    v_max = rx.Parameter(1.2)         # [m/s] speed limit
    a_acc = rx.Parameter(1.0)         # [m/s^2] maximum acceleration allowed to the planner
    a_dec = rx.Parameter(1.0)         # [m/s^2] design deceleration used to brake
    stop_margin = rx.Parameter(0.5)   # [m] distance to keep before the stop line


    
    # Interfaces
    
    actuation = ActuationInterface()
    localizer = LocalizationInterface()
    
    goal_marker = ShowMarker() # for goal visualization
    path = ShowPath() # for path visualization

    def on_light_state(self, i, msg):
        self.light_states[i] = msg.data               # 'Rd', 'YG', 'Gr', 'YR'

    def on_light_time(self, i, msg):
        if msg.data > 0:                              # discard the stale sample sent at each transition
            self.light_times[i] = msg.data

    obstacle_list = []

    # Map Subscriber
    map_sub = rx.Subscriber(OccupancyGrid, "/map", qos_profile=map_qos)

    # Traffic Light Subscriber
    # traffic_light_state_sub = rx.Subscriber(String, "/traffic_light/state", callback=lambda msg: self.get_logger().info(f"Traffic light state: {msg.data}"))

    @map_sub
    def map_callback(self, msg):

        # Only extrace once, since the map is static
        if len(self.obstacle_list) > 0:
            return

        self.get_logger().info("Received map, extracting obstacles...")
        
        resolution = msg.info.resolution
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y
        width = msg.info.width
        height = msg.info.height

        self.get_logger().info(f"Map info: resolution={resolution}, origin=({origin_x}, {origin_y}), width={width}, height={height}")
        
        grid = np.array(msg.data).reshape((height, width))
        
        temp_obstacles = []
        # Downsample with 5
        step = 5 
        for y in range(0, height, step):
            for x in range(0, width, step):
                # Occupied cells extraction
                if grid[y, x] == 100:
                    wx = origin_x + (x + 0.5) * resolution
                    wy = origin_y + (y + 0.5) * resolution
                    temp_obstacles.append((wx, wy))
                    
        self.obstacle_list = temp_obstacles
        self.get_logger().info(f"Extracted {len(self.obstacle_list)} obstacle points.")


    def on_startup(self):
        """
        Initialize the Pure Pursuit controller and set up the path and goal.
        Controller is initialized with the target velocity and the points
        provided in the parameters. The current state is obtained from the
        localization interface, and the goal is set to the first point in the
        path.
        The trajectory is updated based on the current state and the goal.
        The controller is set to not finished initially, and a timer is created
        to call the loop method at regular intervals.
        """
        # Convert parameter to numerical list
        self._points = np.array(self.points).reshape(-1, 2).tolist()
        self.ref_path = fillet_path(self._points, float(self.fillet_radius))
        self.ref_pub = self.create_publisher(Path, 'fillet_path', 10)

        self.controller = PurePursuitController()
        self.controller.target_velocity = self.target_velocity
        self.controller.termination_distance = 0.5      # quello di svea_core
        self.controller.real_ld = self.real_ld
        self.controller.is_looping = True

        assert self.speed_mode in ('constant', 'min_time', 'min_energy'), \
            f"speed_mode sconosciuto: {self.speed_mode}"
        self.get_logger().info(f"speed_mode = {self.speed_mode}")

        self.light_xy = np.array(self.light_pos).reshape(-1, 2)    # one row [x, y] per light
        assert len(self.light_xy) == len(self.light_names), \
            "light_pos needs two values (x, y) for each entry of light_names"
        n = len(self.light_names)
        self.light_states = [None] * n                # None = nothing received yet
        self.light_times = [0.0] * n
        for i, name in enumerate(self.light_names):
            # partial(f, i) fixes the first argument, so the callback receives (i, msg)
            self.create_subscription(String, f'/{name}/state', partial(self.on_light_state, i), 10)
            self.create_subscription(Float32, f'/{name}/time_left', partial(self.on_light_time, i), 10)

        self.planner = SpeedPlanner(v_max=self.v_max, a_acc=self.a_acc, a_dec=self.a_dec,
                                    margin=self.stop_margin, dt=self.DELTA_TIME)
        # the controller saturated the speed command at 1.0 m/s; raise it to the speed limit
        self.controller.max_velocity = self.v_max
        # never command a negative speed (reverse) while braking to a stop
        self.controller.min_velocity = 0.0
        self.controller.traj_x = self.ref_path[:, 0].tolist()
        self.controller.traj_y = self.ref_path[:, 1].tolist()

        self.curr = 0
        self.goal = self._points[self.curr]
        self.actuation.enable_difflock() 

        self.err_pub = self.create_publisher(Float64, 'tracking_error', 10)
        self.started = not self.wait_for_go
        if self.wait_for_go:
            self.create_subscription(Empty, '/go', self.on_go, 10)

        def logger():
            self.goal_marker.place([*self.goal, 0.5], color='blue')
            self.path.publish_path(self.controller.traj_x,
                                   self.controller.traj_y)
            self.ref_pub.publish(self.make_path_msg(self.ref_path))
            self.get_logger().info(f"lights={self.light_states} time_left={[round(t, 1) for t in self.light_times]} "
                                   f"target_v={self.controller.target_velocity:.2f}")
        self.create_timer(1, logger)

        if "obstacle_list" not in self.__dict__:
            self.obstacle_list = []

        # Acquire the position of the traffic light, for now it is pre-defined
        self.traffic_light_pos_a = np.array([1.731, -1.179])  # Position of the traffic light
        self.traffic_light_pos_b = np.array([8.0, 8.028])  # Position of the second traffic light

        # Initialize traffic light state and time left
        self.traffic_light_state_a = 0                    # 0: Red, 1: Yellow with next Green, 2: Green, 3: Yellow with next Red
        self.traffic_light_state_b = 0                    # 0: Red, 1: Yellow with next Green, 2: Green, 3: Yellow with next Red
        self.traffic_light_time_left_a = 0.0                # Time left until the traffic light changes
        self.traffic_light_time_left_b = 0.0                # Time left until the traffic light changes

        self.create_timer(self.DELTA_TIME, self.loop)

    def on_go(self, _msg):
        self.started = True
        self.get_logger().info("GO")


    @rx.Subscriber(String, "/light_a/state")
    def traffic_light_state_callback_a(self, msg):
        """
        Callback function for the traffic light state subscriber. It updates the
        traffic light state based on the received message.
        """
        if msg.data == 'Rd':
            self.traffic_light_state_a = 0
        elif msg.data == 'YG':
            self.traffic_light_state_a = 1
        elif msg.data == 'Gr':
            self.traffic_light_state_a = 2
        elif msg.data == 'YR':
            self.traffic_light_state_a = 3

        # self.get_logger().info(f"Current traffic light state: {msg.data}, internal state: {self.traffic_light_state_a}")

    @rx.Subscriber(Float32, "/light_a/time_left")
    def traffic_light_time_left_callback_a(self, msg):
        """
        Callback function for the traffic light time left subscriber. It updates the
        time left until the traffic light changes based on the received message.
        """
        self.traffic_light_time_left_a = msg.data
        # self.get_logger().info(f"Time left until traffic light changes: {self.traffic_light_time_left_a}")

    @rx.Subscriber(String, "/light_b/state")
    def traffic_light_state_callback_b(self, msg):
        """
        Callback function for the traffic light state subscriber. It updates the
        traffic light state based on the received message.
        """
        if msg.data == 'Rd':
            self.traffic_light_state_b = 0
        elif msg.data == 'YG':
            self.traffic_light_state_b = 1
        elif msg.data == 'Gr':
            self.traffic_light_state_b = 2
        elif msg.data == 'YR':
            self.traffic_light_state_b = 3

        # self.get_logger().info(f"Current traffic light state: {msg.data}, internal state: {self.traffic_light_state_b}")

    @rx.Subscriber(Float32, "/light_b/time_left")
    def traffic_light_time_left_callback_b(self, msg):
        """
        Callback function for the traffic light time left subscriber. It updates the
        time left until the traffic light changes based on the received message.
        """
        self.traffic_light_time_left_b = msg.data
        # self.get_logger().info(f"Time left until traffic light changes: {self.traffic_light_time_left_b}")

    def loop(self):
        """
        Main loop of the Pure Pursuit controller. It retrieves the current state
        from the localization interface, computes the steering and velocity
        commands using the controller, and sends these commands to the actuation
        interface.
        If the controller has finished following the path, it updates the goal
        and trajectory based on the next point in the path.
        """
        if not self.started:
            self.actuation.send_control(0.0, 0.0)
            return

        state = self.localizer.get_state()
        x, y, _, vel = state

        if self.speed_mode == 'min_time':
            # meters to travel along the path to reach each stop line
            ds = [distance_along_path(self.ref_path, x, y, sx, sy) for sx, sy in self.light_xy]
            self.controller.target_velocity = self.planner.target(
                vel, list(zip(ds, self.light_states, self.light_times)))
        else:
            self.controller.target_velocity = self.target_velocity

        steering, velocity = self.controller.compute_control(state)

        if self.traffic_light_state_a == 0 and np.linalg.norm(
            np.array([x, y]) - self.traffic_light_pos_a
        ) < 0.8 and x < self.traffic_light_pos_a[0]:
            velocity = 0.0
        elif self.traffic_light_state_b == 0 and np.linalg.norm(
            np.array([x, y]) - self.traffic_light_pos_b
        ) < 0.8 and x < self.traffic_light_pos_b[0]:
            velocity = 0.0
        else:
            velocity = self.target_velocity

        if self.obstacle_avoidance(x, y, threshold=0.3):
            velocity = 0.0
            self.get_logger().warn("Obstacle detected! Stopping.")
        self.actuation.send_control(steering, velocity)
        self.err_pub.publish(Float64(data=self.tracking_error(x, y)))

    def tracking_error(self, x, y):
        return cross_track_error(self.ref_path, x, y)

    def make_path_msg(self, points):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(px)
            pose.pose.position.y = float(py)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        return msg

    def obstacle_avoidance(self, x, y, threshold=0.3):
        # Only check if there are obstacles nearby, actual control is handled in the loop
        for obs in self.obstacle_list:
            obs_x, obs_y = obs
            distance = np.sqrt((x - obs_x) ** 2 + (y - obs_y) ** 2)
            if distance < threshold:  # Threshold distance for obstacle avoidance
                # self.get_logger().warn(f"Obstacle detected at ({obs_x}, {obs_y})! Stopping.")
                return True
        return False
    
    def parking(self, state):
        # A simple practice parking behavior: turning left and stay aligned with the wall
        yaw_init = state[2]
        
        while True:  # Rotate until facing left (90 degrees)
            
            state = self.localizer.get_state()
            yaw = state[2]
            yaw_increment = yaw_init - yaw

            if yaw_increment < 1.4:
                # Simple proportional controller for parking
                steering = 0.5 * (1.4 - yaw_increment)  # Turn left
                velocity = 0.25  # Slowly move forward while turning 
                
                self.actuation.send_control(steering, velocity)
            
            else:
                self.get_logger().info("Parking complete.")
                self.actuation.send_control(0.0, 0.0)  # Stop the vehicle
                break


if __name__ == '__main__':
    static_path_follower.main()

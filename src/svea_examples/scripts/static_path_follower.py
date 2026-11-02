#! /usr/bin/env python3

import numpy as np

from svea_core.interfaces import LocalizationInterface
from svea_core.controllers.pure_pursuit import PurePursuitController
from svea_core.interfaces import ActuationInterface, ShowMarker, ShowPath
from svea_core import rosonic as rx

from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String, Float32
from rclpy.qos import QoSProfile, DurabilityPolicy



class static_path_follower(rx.Node):

    r"""Pure Pursuit example script for SVEA.

    #**Background**

    This script implements a simple Pure Pursuit controller that follows a
    predefined path. The path is defined by a set of points, and the controller
    computes the steering angle and velocity to follow the path.

    The script also includes visualization of the goal and the path being
    followed.

    #**Preparation**

    TODO: Add instructions for setting up the teleoperation environment.

    #**Simulation**

    To run the Pure Pursuit example in simulation, you can use the following command:
    ```bash
    ros2 launch svea_examples floor2.xml is_sim:=true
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
    TRAJ_LEN = 40 # default value is 20

    points = rx.Parameter([1.0, 0.0, 0.62, 0.78, -0.22, 0.98, -0.9, 0.44, -0.9, -0.43, -0.22, -0.97, 0.62, -0.78, 1.0, -0.0])
    target_velocity = rx.Parameter(0.4)
    is_sim = rx.Parameter(True)
    
    # Interfaces
    
    actuation = ActuationInterface()
    localizer = LocalizationInterface()
    
    goal_marker = ShowMarker() # for goal visualization
    path = ShowPath() # for path visualization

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

        self.controller = PurePursuitController()
        self.controller.target_velocity = self.target_velocity
        self.controller.termination_distance = 0.8 # default value is 0.5

        state = self.localizer.get_state()
        x, y, yaw, vel = state

        self.curr = 0
        self.goal = self._points[self.curr]
        self.update_traj(x, y)
        self.actuation.enable_difflock() 

        self.create_timer(self.DELTA_TIME, self.loop)

        self.obstacle_list = []  # Initialize the obstacle list
        
        def logger():
            self.goal_marker.place([*self.goal, 0.5], color='blue')
            self.path.publish_path(self.controller.traj_x,
                                   self.controller.traj_y)
        self.create_timer(1, logger)

        # Acquire the position of the traffic light, for now it is pre-defined
        self.traffic_light_pos_a = np.array([1.731, -1.179])  # Position of the traffic light
        self.traffic_light_pos_b = np.array([8.0, 8.028])  # Position of the second traffic light

        # Initialize traffic light state and time left
        self.traffic_light_state_a = 0                    # 0: Red, 1: Yellow with next Green, 2: Green, 3: Yellow with next Red
        self.traffic_light_state_b = 0                    # 0: Red, 1: Yellow with next Green, 2: Green, 3: Yellow with next Red
        self.traffic_light_time_left_a = 0.0                # Time left until the traffic light changes
        self.traffic_light_time_left_b = 0.0                # Time left until the traffic light changes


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
        if not self.controller.is_all_goals_finished:
            state = self.localizer.get_state()
            x, y, yaw, vel = state

            if self.controller.is_finished:
                self.update_goal()
                if not self.controller.is_all_goals_finished:
                    self.update_traj(x, y)

            steering, velocity = self.controller.compute_control(state)
            # self.get_logger().info(f"Steering: {steering}, Velocity: {velocity}")

            # Crazy test: Giving 1.2 velocity to robot with all non-Red light states, and 0.0 velocity with Red light state
            if self.traffic_light_state_a == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_a) < 0.8 and x < self.traffic_light_pos_a[0]:  # Red light, near the traffic light, and approaching it instead of moving away
                velocity = 0.0
            else:
                if self.traffic_light_state_b == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_b) < 0.8 and x < self.traffic_light_pos_b[0]:  # Red light, near the traffic light, and approaching it instead of moving away
                    velocity = 0.0
                else:
                    velocity = 1.2

            if self.obstacle_avoidance(x, y, threshold = 0.3):
                velocity = 0.0
                self.get_logger().warn("Obstacle detected! Stopping.")

        
        # Parking behaviour, not completed and not involved in the task
        else:
            # TODO: Parking behavior
            # self.parking(self.localizer.get_state())
            velocity = 0.0
            steering = 0.0

        self.actuation.send_control(steering, velocity)

    def update_goal(self):
        """
        Update the goal to the next point in the path. If the end of the path
        is reached, it wraps around to the beginning. The current index is
        incremented, and the goal marker is updated.
        """
        self.curr += 1
        if self.curr == len(self._points):
            self.curr = 0
            self.goal = self._points[0]
            self.controller.is_finished = False
            self.controller.is_all_goals_finished = True
            return

        # if self.curr > len(self._points):
        #     self.controller.is_all_goals_finished = True
        #     self.get_logger().info("Start parking behavior.")
        #     return
            
        self.goal = self._points[self.curr]
        self.controller.is_finished = False
        

    def update_traj(self, x, y):
        """
        Update the trajectory based on the current state and the goal. It
        generates a linear trajectory from the current position to the goal
        position, and updates the controller's trajectory points.
        The trajectory is visualized using the ShowPath interface.
        """
        # Using last goal as the starting point of new trajectory
        last_goal = self._points[self.curr - 1]
        xs = np.linspace(last_goal[0], self.goal[0], self.TRAJ_LEN)
        ys = np.linspace(last_goal[1], self.goal[1], self.TRAJ_LEN)


        # Generate a linear trajectory from the current position to the goal position
        # xs = np.linspace(x, self.goal[0], self.TRAJ_LEN)
        # ys = np.linspace(y, self.goal[1], self.TRAJ_LEN)



        self.controller.traj_x = xs
        self.controller.traj_y = ys

    def obstacle_avoidance(self, x, y, threshold=0.3):
        # Only check if there are obstacles nearby, actual control is handled in the loop
        for obs in self.obstacle_list:
            obs_x, obs_y = obs
            distance = np.sqrt((x - obs_x) ** 2 + (y - obs_y) ** 2)
            if distance < threshold:  # Threshold distance for obstacle avoidance
                # self.get_logger().warn(f"Obstacle detected at ({obs_x}, {obs_y})! Stopping.")
                return True
    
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

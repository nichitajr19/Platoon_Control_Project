#! /usr/bin/env python3

import numpy as np

from svea_core.interfaces import LocalizationInterface
from svea_core.controllers.pure_pursuit import PurePursuitController
from svea_core.interfaces import ActuationInterface, ShowMarker, ShowPath
from svea_core import rosonic as rx

from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String, Float32, Float64, Empty
from rclpy.qos import QoSProfile, DurabilityPolicy



def fillet_path(waypoints, radius, step=0.1):
    """Create a dense closed path with rounded corners."""
    points = np.asarray(waypoints, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("Waypoints must be a sequence of 2D coordinates.")
    if len(points) > 3 and np.allclose(points[0], points[-1]):
        points = points[:-1]
    if len(points) < 3:
        raise ValueError("A closed path requires at least three 2D waypoints.")
    if radius <= 0:
        raise ValueError("The fillet radius must be positive.")
    if np.any(np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1) == 0):
        raise ValueError("Consecutive waypoints must be distinct.")

    corners = []
    for i in range(len(points)):
        p0, p1, p2 = points[i - 1], points[i], points[(i + 1) % len(points)]
        u1 = (p0 - p1) / np.linalg.norm(p0 - p1)
        u2 = (p2 - p1) / np.linalg.norm(p2 - p1)
        theta = np.arccos(np.clip(u1 @ u2, -1.0, 1.0))
        if np.isclose(theta, 0.0) or np.isclose(theta, np.pi):
            raise ValueError("Waypoints must form non-degenerate corners.")
        distance = radius / np.tan(theta / 2)
        bisector = (u1 + u2) / np.linalg.norm(u1 + u2)
        center = p1 + bisector * radius / np.sin(theta / 2)
        corners.append((p1 + u1 * distance, p1 + u2 * distance, center, distance))

    for i in range(len(points)):
        side_length = np.linalg.norm(points[(i + 1) % len(points)] - points[i])
        if corners[i][3] + corners[(i + 1) % len(points)][3] > side_length:
            raise ValueError(f"Fillet radius {radius} is too large for side {i}.")

    path = []
    for i, (start, end, center, _) in enumerate(corners):
        start_angle = np.arctan2(*(start - center)[::-1])
        end_angle = np.arctan2(*(end - center)[::-1])
        angle_delta = (end_angle - start_angle + np.pi) % (2 * np.pi) - np.pi
        count = max(2, int(abs(angle_delta) * radius / step))
        angles = np.linspace(start_angle, start_angle + angle_delta, count)
        path.extend(
            center + radius * np.stack((np.cos(angles), np.sin(angles)), axis=1)
        )

        next_start = corners[(i + 1) % len(points)][0]
        count = max(2, int(np.linalg.norm(next_start - end) / step))
        path.extend(np.linspace(end, next_start, count))
    return np.asarray(path)


def cross_track_error(path, x, y):
    """Return signed distance from a point to a closed polyline."""
    distances = np.hypot(path[:, 0] - x, path[:, 1] - y)
    nearest = int(np.argmin(distances))
    best = None
    for start, end in (
        (path[nearest - 1], path[nearest]),
        (path[nearest], path[(nearest + 1) % len(path)]),
    ):
        segment = end - start
        fraction = np.clip(
            ((x - start[0]) * segment[0] + (y - start[1]) * segment[1])
            / max(segment @ segment, 1e-12),
            0.0,
            1.0,
        )
        projection = start + fraction * segment
        distance = np.hypot(x - projection[0], y - projection[1])
        side = segment[0] * (y - start[1]) - segment[1] * (x - start[0])
        if best is None or distance < best[0]:
            best = (distance, 1.0 if side >= 0 else -1.0)
    return best[0] * best[1]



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
    is_sim = rx.Parameter(True)
    strategy = rx.Parameter("minimum_time")
    light_names = rx.Parameter(['light_a', 'light_b'])
    light_pos = rx.Parameter([1.97, -0.83, 6.23, 5.43])
    follow_mode = rx.Parameter(False)   # If true, the robot will follow the other robot in front of it, otherwise it will follow the path defined by points.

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
        self.ref_path = fillet_path(self._points, float(self.fillet_radius))
        self.ref_pub = self.create_publisher(Path, 'fillet_path', 10)

        self.controller = PurePursuitController()
        self.controller.target_velocity = self.target_velocity
        self.controller.termination_distance = 0.8 # default value is 0.5
        self.controller.real_ld = self.real_ld
        self.controller.is_looping = True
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
        self.create_timer(1, logger)

        if "obstacle_list" not in self.__dict__:
            self.obstacle_list = []

        # Acquire the position of the traffic light, for now it is pre-defined
        self.traffic_light_pos_a = np.array(self.light_pos[0:2])  # Position of the traffic light
        self.traffic_light_pos_b = np.array(self.light_pos[2:4])  # Position of the second traffic light

        # Initialize traffic light state and time left
        self.traffic_light_state_a = 0                    # 0: Red, 1: Yellow with next Green, 2: Green, 3: Yellow with next Red
        self.traffic_light_state_b = 0                    # 0: Red, 1: Yellow with next Green, 2: Green, 3: Yellow with next Red
        self.traffic_light_time_left_a = 0.0                # Time left until the traffic light changes
        self.traffic_light_time_left_b = 0.0                # Time left until the traffic light changes

        # Records last velocity for IDM strategy
        self.last_velocity = 0.0

        # Create a Publisher for odometry data TODO: Used for tests
        if not self.follow_mode:
            self.pose_pub = self.create_publisher(PoseStamped, 'leader/pose', 10)
            self.vel_pub = self.create_publisher(Twist, 'leader/velocity', 10)
            self.acc_pub = self.create_publisher(Float32, 'leader/acc', 10)
            self.actual_vel = 0.0
            self.actual_acc = 0.0
        else:
            # Create a Subscriber for the pose of the robot in front
            self.robot_in_front_pos = None  # Initialize position of the robot in front
            self.robot_in_front_vel = 0.0                   # Initialize velocity of the robot in front
            self.robot_in_front_acc = 0.0                   # Initialize acceleration of the robot in front

            # Create a Publisher for broadcasting the pose and velocity of our robot for other groups
            self.pose_pub = self.create_publisher(PoseStamped, 'leader/pose', 10)
            self.vel_pub = self.create_publisher(Twist, 'leader/velocity', 10)
            self.acc_pub = self.create_publisher(Float32, 'leader/acc', 10)
            self.actual_vel = 0.0
            self.actual_acc = 0.0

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
        if msg.data == 'Rd' or msg.data == 'YG':
            self.traffic_light_state_a = 0
        elif msg.data == 'Gr':
            self.traffic_light_state_a = 1
        elif msg.data == 'YR':
            self.traffic_light_state_a = 2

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
        if msg.data == 'Rd' or msg.data == 'YG':
            self.traffic_light_state_b = 0
        elif msg.data == 'Gr':
            self.traffic_light_state_b = 1
        elif msg.data == 'YR':
            self.traffic_light_state_b = 0

        # self.get_logger().info(f"Current traffic light state: {msg.data}, internal state: {self.traffic_light_state_b}")

    @rx.Subscriber(Float32, "/light_b/time_left")
    def traffic_light_time_left_callback_b(self, msg):
        """
        Callback function for the traffic light time left subscriber. It updates the
        time left until the traffic light changes based on the received message.
        """
        self.traffic_light_time_left_b = msg.data
        # self.get_logger().info(f"Time left until traffic light changes: {self.traffic_light_time_left_b}")

    @rx.Subscriber(PoseStamped, "/svea_b/leader/pose")
    def pose_callback(self, msg):
        """
        Callback function for the pose subscriber. It updates the position of the
        robot in front based on the received message.
        """
        self.robot_in_front_pos = np.array([msg.pose.position.x, msg.pose.position.y])
        # self.get_logger().info(f"Position of robot in front: {self.robot_in_front_pos}")

    @rx.Subscriber(Twist, "/svea_b/leader/velocity")
    def velocity_callback(self, msg):
        """
        Callback function for the velocity subscriber. It updates the velocity of the
        robot in front based on the received message.
        """
        self.robot_in_front_vel = msg.linear.x
        # self.get_logger().info(f"Velocity of robot in front: {self.robot_in_front_vel}")

    @rx.Subscriber(Float32, "/svea_b/leader/acc")
    def acceleration_callback(self, msg):
        """
        Callback function for the acceleration subscriber. It updates the acceleration of the
        robot in front based on the received message.
        """
        self.robot_in_front_acc = msg.data
        self.get_logger().info("Acceleration received.")
        # self.get_logger().info(f"Acceleration of robot in front: {self.robot_in_front_acc}")

    # Subscriber of the odometry of other robot, to get the actual velocity for testing
    @rx.Subscriber(Odometry, "/svea_b/odometry/local")
    def odometry_callback(self, msg):
        """
        Callback function for the odometry subscriber. It updates the actual velocity of the robot based on the received message.
        """
        self.actual_vel = msg.twist.twist.linear.x
        # self.get_logger().info(f"Actual velocity of robot: {self.actual_vel}")

    # Subscriber of the odometry of our robot, to get the actual velocity for broadcasting to other groups
    @rx.Subscriber(Odometry, "/svea_a/odometry/local")
    def odometry_callback(self, msg):
        """
        Callback function for the odometry subscriber. It updates the actual velocity of the robot based on the received message.
        """
        self.actual_vel = msg.twist.twist.linear.x
        # self.get_logger().info(f"Actual velocity of robot: {self.actual_vel}")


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
        x, y, _, _ = state
        steering, _ = self.controller.compute_control(state)

        velocity_light = self.velocity_control(self.strategy, x, y, None, None, None)  # For now, we don't consider the robot in front for traffic light control

        if self.follow_mode:
            if self.robot_in_front_pos is None:
                velocity_follow = self.target_velocity  # If no robot in front, just use the target velocity
            else:
                x_front, y_front = self.robot_in_front_pos
                velocity_follow = self.velocity_control("follow", x, y, x_front, y_front, self.robot_in_front_vel) 
        else:
            velocity_follow = self.target_velocity
        
        velocity = min(velocity_light, velocity_follow)

        if self.obstacle_avoidance(x, y, threshold=0.3):
            velocity = 0.0
            self.get_logger().warn("Obstacle detected! Stopping.")

        self.actuation.send_control(steering, velocity)
        self.last_velocity = velocity
        self.err_pub.publish(Float64(data=self.tracking_error(x, y)))

        # Publish the pose and velocity of the robot we need to follow for testing
        if not self.follow_mode:
            pose_msg = PoseStamped()
            pose_msg.header.frame_id = 'map'
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.pose.position.x = float(x)
            pose_msg.pose.position.y = float(y)
            self.pose_pub.publish(pose_msg)

            vel_msg = Twist()
            vel_msg.linear.x = float(self.actual_vel)  # Use the actual velocity from odometry
            self.vel_pub.publish(vel_msg)

            acc_msg = Float32()
            acc_msg.data = float()  # Use the actual acceleration from acc_estimator.py
            self.acc_pub.publish(acc_msg)
        else:
            # Publish the pose and velocity of our robot for other groups to follow
            pose_msg = PoseStamped()
            pose_msg.header.frame_id = 'map'
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.pose.position.x = float(x)
            pose_msg.pose.position.y = float(y)
            self.pose_pub.publish(pose_msg)

            vel_msg = Twist()
            vel_msg.linear.x = float(self.actual_vel)  # Use the actual velocity from odometry
            self.vel_pub.publish(vel_msg)

    def velocity_control(self, strategy, x, y, x_front, y_front, v_front):
        # Output the target velocity based on the selected strategy
        if strategy == "minimum_time":
            if self.traffic_light_state_a == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_a) < 0.8 and x < self.traffic_light_pos_a[0]:
                velocity = 0.0
            elif self.traffic_light_state_b == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_b) < 0.8 and x < self.traffic_light_pos_b[0]:
                velocity = 0.0
            else:
                velocity = self.target_velocity

        elif strategy == "IDM":
            # TODO: All parameters except target_velocity can be tweaked for better performance
            """
            IDM (Intelligent Driver Model) is a car-following model that describes how a driver adjusts their speed based on the distance and speed of the vehicle in front of them.
            Red light mechanism: If the traffic light is red and the vehicle is within 2 meters of the traffic light, 
            the vehicle will decelerate to a stop before the traffic light. The deceleration is calculated using the IDM model, 
            which takes into account the current velocity, desired velocity, safe distance, reaction time, and comfortable deceleration.
            """
            acceleration = 1.0      
            desired_velocity = self.target_velocity
            safe_distance = 0.5  # Minimum safe distance to the traffic light
            working_distance = 4.0  # Distance within which the vehicle starts to decelerate for the traffic light
            reaction_time = 1.0  # Time to react to the traffic light
            b = 1.0  # Comfortable deceleration 

            first_term_acceleration = acceleration * (1 - (self.last_velocity / desired_velocity) ** 4)

            if self.traffic_light_state_a == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_a) < working_distance and x < self.traffic_light_pos_a[0]:
                distance_to_light = np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_a)
                s_star = safe_distance + (self.last_velocity * reaction_time) + (self.last_velocity ** 2) / (2 * np.sqrt(acceleration * b))
                second_term_acceleration = -acceleration * (s_star / max(distance_to_light, 1e-6)) ** 2
            elif self.traffic_light_state_b == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_b) < working_distance and x < self.traffic_light_pos_b[0]:
                distance_to_light = np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_b)
                s_star = safe_distance + (self.last_velocity * reaction_time) + (self.last_velocity ** 2) / (2 * np.sqrt(acceleration * b))
                second_term_acceleration = -acceleration * (s_star / max(distance_to_light, 1e-6)) ** 2
            else:
                second_term_acceleration = 0.0

            velocity = self.last_velocity + (first_term_acceleration + second_term_acceleration) * self.DELTA_TIME
            velocity = max(0.0, min(velocity, self.target_velocity))

        elif strategy == "follow":
            """
            Uses IDM method to control the velocity of the robot based on the distance and velocity to the robot in front of it.
            """
            acceleration = 1.0      
            desired_velocity = self.target_velocity
            safe_distance = 0.5  # Minimum safe distance to the robot in front
            working_distance = 5.0  # Distance within which the vehicle starts to decelerate for the robot in front
            reaction_time = 1.5  # Time to react to the robot in front
            b = 1.0  # Comfortable deceleration 

            first_term_acceleration = acceleration * (1 - (self.last_velocity / desired_velocity) ** 4)
            
            distance_to_robot = np.linalg.norm(np.array([x, y]) - np.array([x_front, y_front]))

            if distance_to_robot < working_distance:
                s_star = safe_distance + (self.last_velocity * reaction_time) + (self.last_velocity * (self.last_velocity - v_front)) / (2 * np.sqrt(acceleration * b))

                second_term_acceleration = -acceleration * (s_star / max(distance_to_robot, 1e-6)) ** 2
            else:
                second_term_acceleration = 0.0

            velocity = self.last_velocity + min((first_term_acceleration + second_term_acceleration), acceleration) * self.DELTA_TIME
            velocity = max(0.0, min(velocity, self.target_velocity))
            
        return velocity
            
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

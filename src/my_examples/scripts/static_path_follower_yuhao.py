#! /usr/bin/env python3

import numpy as np

from svea_core.interfaces import LocalizationInterface
from svea_core.controllers.pure_pursuit import PurePursuitController
from svea_core.interfaces import ActuationInterface, ShowMarker, ShowPath
from svea_core import rosonic as rx

from my_examples.speed_map import SpeedMap
from my_examples.path_utils import circle_path

from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String, Float32, Float64, Empty, Bool
from visualization_msgs.msg import Marker
from rclpy.qos import QoSProfile, DurabilityPolicy

LIGHT_S0 = 0.2      # [m] ring light: front bumper to stop line when stopped
LIGHT_RANGE = 5.0   # [m] ring light: the red light counts within this distance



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
    calibrated_speed = rx.Parameter(True)  # If true, the robot will use the calibrated speed map to convert velocity to command, otherwise it will use the raw velocity as command.

    # --- N vehicles (platoon / ring road). The defaults keep the original 2-car setup.
    # Leader data, written by v2v_receiver.py. Relative names (no leading '/') are
    # resolved in the namespace of the car, e.g. leader/pose -> /svea_c/leader/pose.
    leader_pose_topic = rx.Parameter('/svea_b/leader/pose')
    leader_vel_topic = rx.Parameter('/svea_b/leader/velocity')
    leader_acc_topic = rx.Parameter('/svea_b/leader/acc')
    link_ok_topic = rx.Parameter('/v2v_link_monitor/link_ok')
    gap_mode = rx.Parameter('euclidean')     # euclidean: straight line | path: arc length along the path, forward
    idm_accel = rx.Parameter(1.0)            # [m/s^2] IDM maximum acceleration a (car following)
    time_gap = rx.Parameter(1.5)             # [s] IDM desired time gap T to the car in front
    min_gap = rx.Parameter(0.5)              # [m] IDM minimum gap s0 to the car in front (bumper to bumper)
    idm_decel = rx.Parameter(1.0)            # [m/s^2] IDM comfortable deceleration b
    max_decel = rx.Parameter(-1.0)           # [m/s^2] braking limit of the IDM output; <= 0 = none
    car_length = rx.Parameter(0.0)           # [m] subtracted from the centre distance: the IDM gap is bumper to bumper
    use_lights = rx.Parameter(True)          # False: ignore the traffic lights (no light = red otherwise)
    ring = rx.Parameter([0.0, 0.0, 0.0])     # [cx, cy, radius]: radius > 0 = drive on this circle (ccw) instead of `points`
    map_obstacle_stop = rx.Parameter(True)   # stop when the car is < 0.3 m from an occupied cell of /map
    # speed of the car: 'idm' (the IDM above) | 'mpc' (desired speed from the centralized MPC,
    # ring_mpc_node.py, on mpc_cmd_topic; older than mpc_timeout s -> back to the IDM)
    speed_source = rx.Parameter('idm')
    mpc_cmd_topic = rx.Parameter('mpc/cmd')  # std_msgs/Float32 [m/s], relative = in the car namespace
    mpc_timeout = rx.Parameter(0.3)          # [s]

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
        cx, cy, radius = (float(v) for v in self.ring)
        if radius > 0:
            self.ref_path = circle_path(cx, cy, radius)
            self._points = self.ref_path[::max(1, len(self.ref_path) // 4)].tolist()
            self.get_logger().info(f"ring road: centre ({cx:.2f}, {cy:.2f}), radius {radius:.2f} m")
        else:
            self.ref_path = fillet_path(self._points, float(self.fillet_radius))
        # arc length of every path point, for the gap along the path
        seg = np.hypot(*np.diff(self.ref_path, axis=0, append=self.ref_path[:1]).T)
        self.path_s = np.concatenate(([0.0], np.cumsum(seg)))[:-1]
        self.path_length = float(seg.sum())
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
        # ring road with a light (floor2 ring_light:=true): light_a stands ON the ring, its stop
        # line at the arc length of light_pos[0:2]; the stop logic follows the path
        self.ring_light = radius > 0 and bool(self.use_lights)
        if self.ring_light:
            self.ring_light_s = self.arc_length(*self.traffic_light_pos_a)
            self.get_logger().info(f"light_a on the ring at s = {self.ring_light_s:.2f} m "
                                   f"of {self.path_length:.2f} m")
        self.traffic_light_pos_b = np.array(self.light_pos[2:4])  # Position of the second traffic light

        # Initialize traffic light state and time left
        self.traffic_light_state_a = 0                    # 0: Red, 1: Yellow with next Green, 2: Green, 3: Yellow with next Red
        self.traffic_light_state_b = 0                    # 0: Red, 1: Yellow with next Green, 2: Green, 3: Yellow with next Red
        self.traffic_light_time_left_a = 0.0                # Time left until the traffic light changes
        self.traffic_light_time_left_b = 0.0                # Time left until the traffic light changes

        # Records last velocity for IDM strategy
        self.last_velocity = 0.0

        # Initialize the speed map for vehicles
        self.speed_map = (SpeedMap.for_vehicle(self.is_sim) if self.calibrated_speed else None)

        # Records V2V link status for follow mode
        self.v2v_link_ok = False

        # Create a Subscriber for the pose of the robot in front
        if self.follow_mode:
            self.robot_in_front_pos = None  # Initialize position of the robot in front
            self.robot_in_front_vel = 0.0                   # Initialize velocity of the robot in front
            self.robot_in_front_acc = 0.0                   # Initialize acceleration of the robot in front
            self.create_subscription(PoseStamped, self.leader_pose_topic, self.pose_callback, 10)
            self.create_subscription(Twist, self.leader_vel_topic, self.velocity_callback, 10)
            self.create_subscription(Float32, self.leader_acc_topic, self.acceleration_callback, 10)
            self.create_subscription(Bool, self.link_ok_topic, self.v2v_link_callback, 10)
            self.get_logger().info(f"follow mode: leader {self.leader_pose_topic}, link {self.link_ok_topic}, "
                                   f"gap {self.gap_mode}, car length {float(self.car_length):.2f} m")

        # runtime speed change (disturbance): Float32 on <ns>/set_speed, >= 0 = speed cap [m/s]
        # (real speed if calibrated_speed), < 0 = back to target_velocity. See scripts/set_speed.py.
        self.speed_override = None
        self.create_subscription(Float32, 'set_speed', self.on_set_speed, 10)
        # target speed of the whole fleet, from fleet_relay.py (scripts/experiment.py)
        self.create_subscription(Float32, '/fleet/v_ref', self.on_fleet_v_ref,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # centralized MPC (speed_source = mpc): last command and when it arrived
        assert self.speed_source in ('idm', 'mpc'), f"speed_source must be idm or mpc, not {self.speed_source!r}"
        self.mpc_cmd = None
        self.mpc_stamp = None
        self.mpc_active = False
        if self.speed_source == 'mpc':
            self.create_subscription(Float32, self.mpc_cmd_topic, self.on_mpc_cmd, 10)
            self.get_logger().info(f"speed from the MPC on {self.mpc_cmd_topic} "
                                   f"(IDM if older than {float(self.mpc_timeout):.2f} s)")
        # IDM gap actually used [m] (bumper to bumper), for the metrics; -1 = no leader
        self.gap_pub = self.create_publisher(Float32, 'idm/gap', 10)
        self.vlight_pub = self.create_publisher(Float32, 'idm/v_light', 10)
        self.vfollow_pub = self.create_publisher(Float32, 'idm/v_follow', 10)
        self.gap = -1.0
        # active speed cap from set_speed [m/s], -1 = none (to see the disturbance in the bags)
        self.cap_pub = self.create_publisher(Float32, 'idm/speed_cap', 10)
        # desired speed of the controller [m/s], before the speed map (the command is speed_map(v_des))
        self.vdes_pub = self.create_publisher(Float32, 'idm/v_des', 10)
        # car body + name on one topic shared by all cars (Foxglove: enable /vehicle_markers)
        self.vehicle_name = self.get_namespace().strip('/') or 'self'
        self.vehicle_marker_pub = self.create_publisher(Marker, '/vehicle_markers', 10)

        self.create_timer(self.DELTA_TIME, self.loop)



    def on_set_speed(self, msg):
        self.speed_override = None if msg.data < 0 else float(msg.data)
        self.get_logger().info("speed back to target_velocity" if self.speed_override is None
                               else f"speed capped at {self.speed_override:.2f} m/s")

    def on_fleet_v_ref(self, msg):
        v = float(msg.data)
        if v < 0.0 or v == float(self.target_velocity):
            return
        # the instance attribute hides the rx.Parameter from here on
        self.target_velocity = v
        self.controller.target_velocity = v
        self.get_logger().info(f"target speed {v:.2f} m/s")

    def on_mpc_cmd(self, msg):
        self.mpc_cmd = float(msg.data)
        self.mpc_stamp = self.get_clock().now()

    def mpc_velocity(self):
        """MPC command [m/s] if fresh, else None (the IDM drives). Logs every switch."""
        fresh = (self.mpc_stamp is not None and
                 (self.get_clock().now() - self.mpc_stamp).nanoseconds * 1e-9 < float(self.mpc_timeout))
        if fresh != self.mpc_active:
            self.mpc_active = fresh
            self.get_logger().info("MPC drives" if fresh else "no MPC command: IDM drives")
        return self.mpc_cmd if fresh else None

    def on_go(self, _msg):
        if not self.started:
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

    def pose_callback(self, msg):
            """
            Callback function for the pose subscriber. It updates the position of the
            robot in front based on the received message.
            """
            self.robot_in_front_pos = np.array([msg.pose.position.x, msg.pose.position.y])
            # self.get_logger().info(f"Position of robot in front: {self.robot_in_front_pos}")

    def velocity_callback(self, msg):
            """
            Callback function for the velocity subscriber. It updates the velocity of the
            robot in front based on the received message.
            """
            self.robot_in_front_vel = msg.linear.x
            # self.get_logger().info(f"Velocity of robot in front: {self.robot_in_front_vel}")

    def acceleration_callback(self, msg):
            """
            Callback function for the acceleration subscriber. It updates the acceleration of the
            robot in front based on the received message.
            """
            self.robot_in_front_acc = msg.data
            # self.get_logger().info("Acceleration received.")
            # self.get_logger().info(f"Acceleration of robot in front: {self.robot_in_front_acc}")

    def v2v_link_callback(self, msg):
            """
            Callback function for the V2V link status subscriber. It updates the link status based on the received message.
            """
            self.v2v_link_ok = msg.data
            # self.get_logger().info(f"V2V link status: {self.v2v_link_ok}")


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
        x, y, yaw, _ = state
        self.publish_vehicle_marker(x, y, yaw)
        steering, _ = self.controller.compute_control(state)

        if self.ring_light:
            velocity_light = self.ring_light_velocity(x, y)
        elif self.use_lights:
            velocity_light = self.velocity_control(self.strategy, x, y, None, None, None)
        else:
            velocity_light = self.target_velocity  # For now, we don't consider the robot in front for traffic light control

        if self.follow_mode:
            if self.robot_in_front_pos is None:
                velocity_follow = self.target_velocity  # If no robot in front, just use the target velocity
            else:
                x_front, y_front = self.robot_in_front_pos
                velocity_follow = self.velocity_control("follow", x, y, x_front, y_front, self.robot_in_front_vel) 
        else:
            velocity_follow = self.target_velocity

        if self.speed_source == 'mpc':          # the MPC replaces the IDM while its command is fresh
            v_mpc = self.mpc_velocity()
            if v_mpc is not None:
                velocity_follow = v_mpc

        self.vlight_pub.publish(Float32(data=float(velocity_light)))
        self.vfollow_pub.publish(Float32(data=float(velocity_follow)))
        velocity = min(velocity_light, velocity_follow)
        if self.speed_override is not None:
            velocity = min(velocity, self.speed_override)

        if self.map_obstacle_stop and self.obstacle_avoidance(x, y, threshold=0.3):
            velocity = 0.0
            self.get_logger().warn("Obstacle detected! Stopping.")

        if not self.v2v_link_ok and self.follow_mode:
            velocity = 0.0
            # self.get_logger().warn("V2V link lost! Stopping.")

        # if self.follow_mode:
        #     self.get_logger().info(
        #         f"v2v={self.v2v_link_ok}, "
        #         f"velocity={velocity:.3f}, "
        #         f"velocity_light={velocity_light:.3f}, "
        #         f"velocity_follow={velocity_follow:.3f}"
        #     )

        # the IDM integrates the desired SPEED: remember it before the conversion to a command
        self.last_velocity = velocity
        command = self.speed_map.command(velocity) if self.calibrated_speed else velocity

        self.actuation.send_control(steering, command)
        if self.follow_mode:
            self.gap_pub.publish(Float32(data=float(self.gap)))
        self.vdes_pub.publish(Float32(data=float(velocity)))
        cap = -1.0 if self.speed_override is None else self.speed_override
        # only while the red light binds: v_light = target_velocity otherwise, and an MPC
        # command above a lowered v_ref must not look like a light cap
        if (self.ring_light and velocity_light < velocity_follow - 1e-3
                and velocity_light < float(self.target_velocity) - 1e-3):
            # the red light, not the car in front, sets the speed: published as a cap, so a
            # central MPC stops commanding this car (as for set_speed) until the light binds no more
            cap = velocity_light if cap < 0 else min(cap, velocity_light)
        self.cap_pub.publish(Float32(data=float(cap)))
        self.err_pub.publish(Float64(data=self.tracking_error(x, y)))


    def velocity_control(self, strategy, x, y, x_front, y_front, v_front):
        # Output the target velocity based on the selected strategy
        if strategy == "minimum_time":
            if "light_a" in self.light_names and self.traffic_light_state_a == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_a) < 0.8 and x < self.traffic_light_pos_a[0]:
                velocity = 0.0
            elif "light_b" in self.light_names and self.traffic_light_state_b == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_b) < 0.8 and x < self.traffic_light_pos_b[0]:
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
            working_distance = 5.0  # Distance within which the vehicle starts to decelerate for the traffic light
            reaction_time = 1.5  # Time to react to the traffic light
            b = 1.0  # Comfortable deceleration 

            first_term_acceleration = acceleration * (1 - (self.last_velocity / desired_velocity) ** 4)

            if "light_a" in self.light_names and self.traffic_light_state_a == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_a) < working_distance and x < self.traffic_light_pos_a[0]:
                distance_to_light = np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_a)
                s_star = safe_distance + (self.last_velocity * reaction_time) + (self.last_velocity ** 2) / (2 * np.sqrt(acceleration * b))
                second_term_acceleration = -acceleration * (s_star / max(distance_to_light, 1e-6)) ** 2
            elif "light_b" in self.light_names and self.traffic_light_state_b == 0 and np.linalg.norm(np.array([x, y]) - self.traffic_light_pos_b) < working_distance and x < self.traffic_light_pos_b[0]:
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
            acceleration = float(self.idm_accel)      
            desired_velocity = self.target_velocity
            safe_distance = float(self.min_gap)  # minimum gap s0 to the robot in front
            working_distance = 5.0  # Distance within which the vehicle starts to decelerate for the robot in front
            reaction_time = float(self.time_gap)  # desired time gap T to the robot in front
            b = float(self.idm_decel)  # comfortable deceleration

            first_term_acceleration = acceleration * (1 - (self.last_velocity / desired_velocity) ** 4)
            
            distance_to_robot = self.gap_to(x, y, x_front, y_front)
            self.gap = distance_to_robot

            if distance_to_robot < working_distance:
                s_star = safe_distance + (self.last_velocity * reaction_time) + (self.last_velocity * (self.last_velocity - v_front)) / (2 * np.sqrt(acceleration * b))

                second_term_acceleration = -acceleration * (s_star / max(distance_to_robot, 1e-6)) ** 2
            else:
                second_term_acceleration = 0.0

            accel = min(first_term_acceleration + second_term_acceleration, acceleration)
            if float(self.max_decel) > 0.0:           # same braking limit as the MPC (a_dec)
                accel = max(accel, -float(self.max_decel))
            velocity = self.last_velocity + accel * self.DELTA_TIME
            velocity = max(0.0, min(velocity, self.target_velocity))
            
        return velocity
            
    def ring_light_velocity(self, x, y):
        """Speed for light_a on the ring: IDM toward its stop line, the line as a standing car.

        target_velocity when the light is not red, the line is behind or more than
        LIGHT_RANGE ahead, or the car can no longer stop before it (braking above
        max_decel, or 1.5 m/s^2 if none): then it drives through. Same a, T, b as the
        car following; the car stops with its front bumper LIGHT_S0 before the line.
        """
        v0 = float(self.target_velocity)
        if self.traffic_light_state_a != 0:
            return v0
        d = (self.ring_light_s - self.arc_length(x, y)) % self.path_length \
            - 0.5 * float(self.car_length)                       # front bumper -> stop line
        if d <= 0.0 or d > LIGHT_RANGE:
            return v0
        v = self.last_velocity
        b_stop = float(self.max_decel) if float(self.max_decel) > 0.0 else 1.5
        if v * v / (2.0 * b_stop) > d:                           # too late to stop: go
            return v0
        a, b, T = float(self.idm_accel), float(self.idm_decel), float(self.time_gap)
        s_star = LIGHT_S0 + v * T + v * v / (2.0 * np.sqrt(a * b))
        acc = min(a * (1.0 - (v / v0) ** 4) - a * (s_star / max(d, 1e-6)) ** 2, a)
        if float(self.max_decel) > 0.0:
            acc = max(acc, -float(self.max_decel))
        return max(0.0, min(v + acc * self.DELTA_TIME, v0))

    def gap_to(self, x, y, x_front, y_front):
        """Bumper-to-bumper distance to the car in front [m]."""
        if self.gap_mode == 'path':
            d = (self.arc_length(x_front, y_front) - self.arc_length(x, y)) % self.path_length
        else:
            d = float(np.hypot(x - x_front, y - y_front))
        return max(d - float(self.car_length), 0.0)

    def publish_vehicle_marker(self, x, y, yaw):
        """Publish an oriented box (the car) and a text label on /vehicle_markers."""
        stamp = self.get_clock().now().to_msg()
        for marker_id, shape in ((0, Marker.CUBE), (1, Marker.TEXT_VIEW_FACING)):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns = self.vehicle_name
            m.id = marker_id
            m.type = shape
            m.action = Marker.ADD
            m.pose.position.x = float(x)
            m.pose.position.y = float(y)
            m.pose.orientation.z = float(np.sin(yaw / 2))
            m.pose.orientation.w = float(np.cos(yaw / 2))
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.1, 1.0
            if shape == Marker.CUBE:
                m.pose.position.z = 0.1
                m.scale.x, m.scale.y, m.scale.z = 0.5, 0.25, 0.2      # ~SVEA size [m]
            else:
                m.pose.position.z = 0.6
                m.scale.z = 0.3                                       # text height [m]
                m.color.r, m.color.g, m.color.b = 1.0, 1.0, 1.0
                m.text = self.vehicle_name
            self.vehicle_marker_pub.publish(m)

    def arc_length(self, x, y):
        """Arc length [m] along ref_path of the projection of (x, y): continuous, not
        rounded to the 0.1 m spacing of the path points."""
        path, n = self.ref_path, len(self.ref_path)
        i = int(np.argmin(np.hypot(path[:, 0] - x, path[:, 1] - y)))
        best = None
        for a in (i - 1, i):                     # the two segments around the nearest point
            p0, p1 = path[a % n], path[(a + 1) % n]
            seg = p1 - p0
            f = float(np.clip(((x - p0[0]) * seg[0] + (y - p0[1]) * seg[1]) / max(seg @ seg, 1e-12), 0, 1))
            dist = np.hypot(x - p0[0] - f * seg[0], y - p0[1] - f * seg[1])
            if best is None or dist < best[0]:
                best = (dist, self.path_s[a % n] + f * np.hypot(*seg))
        return best[1] % self.path_length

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


    def run(self):
        """Spin with rclpy's EventsExecutor (much less CPU per message: matters with
        5-7 simulated cars on one PC); the default executor if it is not available."""
        try:
            from rclpy.experimental import EventsExecutor
        except ImportError:
            return super().run()
        ex = EventsExecutor()
        ex.add_node(self)
        ex.spin()


if __name__ == '__main__':
    static_path_follower.main()

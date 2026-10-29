#! /usr/bin/env python3

import numpy as np

from svea_core.interfaces import LocalizationInterface
from my_examples.controllers.pure_pursuit import PurePursuitController
from svea_core.interfaces import ActuationInterface, ShowMarker, ShowPath
from svea_core import rosonic as rx

import math
from std_msgs.msg import Float64, Empty

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from my_examples.path_utils import fillet_path, cross_track_error

from svea_core.controllers.pure_pursuit import PurePursuitController as OriginalController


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

    DELTA_TIME = 0.1
    TRAJ_LEN = 20

    points = rx.Parameter([1.0, 0.0, 0.62, 0.78, -0.22, 0.98, -0.9, 0.44, -0.9, -0.43, -0.22, -0.97, 0.62, -0.78, 1.0, -0.0])
    target_velocity = rx.Parameter(0.4)
    fillet_radius = rx.Parameter(1.5) 
    improved = rx.Parameter(True)
    is_sim = rx.Parameter(True)
    
    # Interfaces
    
    actuation = ActuationInterface()
    localizer = LocalizationInterface()
    
    goal_marker = ShowMarker() # for goal visualization
    path = ShowPath() # for path visualization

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

        self.ref_path = fillet_path(self._points, self.fillet_radius)
        self.ref_pub = self.create_publisher(Path, 'fillet_path', 10)

        if self.improved:
            self.controller = PurePursuitController()        # il tuo, in my_examples
        else:
            self.controller = OriginalController()           # quello di svea_core
    
        self.controller.target_velocity = self.target_velocity
        self.controller.termination_distance = 0.5

        state = self.localizer.get_state()
        x, y, yaw, vel = state

        self.curr = 0
        self.goal = self._points[self.curr]
        
        if self.improved:
            loop2 = np.vstack([self.ref_path, self.ref_path]).tolist()
            self.controller.traj_x = [p[0] for p in loop2]
            self.controller.traj_y = [p[1] for p in loop2]
        else:
            self.update_traj(x, y)        # la riga che avevi cancellato
                
        self.actuation.enable_difflock() 

        self.err_pub = self.create_publisher(Float64, 'tracking_error', 10)

        self.started = False
        self.create_subscription(Empty, '/go', self.on_go, 10)

        self.create_timer(self.DELTA_TIME, self.loop)
        
        def logger():
            self.goal_marker.place([*self.goal, 0.5], color='blue')
            self.path.publish_path(self.controller.traj_x,
                                   self.controller.traj_y)
            
            self.ref_pub.publish(self.make_path_msg(self.ref_path))
        
        self.create_timer(1, logger)

    def on_go(self, msg):
        self.started = True
        self.get_logger().info("GO")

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
            return

        state = self.localizer.get_state()
        x, y, yaw, vel = state

        if not self.improved and self.controller.is_finished:
            self.update_goal()
            self.update_traj(x, y)

        steering, velocity = self.controller.compute_control(state)
        # self.get_logger().info(f"Steering: {steering}, Velocity: {velocity}")
        self.actuation.send_control(steering, velocity)

        self.err_pub.publish(Float64(data=self.tracking_error(x, y)))


    def tracking_error(self, x, y):
        """Errore trasversale con segno [m] rispetto al segmento fisso
        waypoint precedente -> goal. Positivo = veicolo a sinistra."""
        # a = self._points[(self.curr - 1) % len(self._points)]
        # b = self.goal
        # dx, dy = b[0] - a[0], b[1] - a[1]
        # return (dx * (y - a[1]) - dy * (x - a[0])) / math.hypot(dx, dy)

        return cross_track_error(self.ref_path, x, y)
    
    def make_path_msg(self, pts):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        return msg
    

    def update_goal(self):
        """
        Update the goal to the next point in the path. If the end of the path
        is reached, it wraps around to the beginning. The current index is
        incremented, and the goal marker is updated.
        """
        self.curr += 1
        self.curr %= len(self._points)
        self.goal = self._points[self.curr]
        self.controller.is_finished = False

    def update_traj(self, x, y):
        """
        Update the trajectory based on the current state and the goal. It
        generates a linear trajectory from the current position to the goal
        position, and updates the controller's trajectory points.
        The trajectory is visualized using the ShowPath interface.
        """
        xs = np.linspace(x, self.goal[0], self.TRAJ_LEN)
        ys = np.linspace(y, self.goal[1], self.TRAJ_LEN)
        self.controller.traj_x = xs
        self.controller.traj_y = ys

if __name__ == '__main__':
    static_path_follower.main()

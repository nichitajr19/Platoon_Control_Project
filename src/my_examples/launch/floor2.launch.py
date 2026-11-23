#! /usr/bin/env python3
import math
import os
from better_launch import BetterLaunch, launch_this

# Fast DDS shared-memory transport breaks with many processes in Docker
# ("RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed" from ~4 vehicles on).
# Use UDP only; the child nodes inherit this. Export another value to override.
os.environ.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")

MAP_NAME = "floor2"
POINTS: list = [-2.3, -7.1, 10.5, 11.7, 5.7, 15.0, -7.3, -4.3]

# TEST positions: 1/3 and 2/3 of the right side of the path. Replace with the real ones.
LIGHT_NAMES: list = ['light_a', 'light_b']
LIGHT_POS: list = [1.97, -0.83, 6.23, 5.43]     # [x_a, y_a, x_b, y_b]


def vehicle_name(i: int) -> str:
    """svea_a, svea_b, ... svea_z, then svea_26, svea_27, ..."""
    return f"svea_{chr(ord('a') + i)}" if i < 26 else f"svea_{i}"


def poses_along_path(points: list, n: int) -> list:
    """Spread n poses at equal arc-length spacing along the closed polygon
    defined by points ([x0, y0, x1, y1, ...]). Heading = segment direction."""
    pts = [(points[k], points[k + 1]) for k in range(0, len(points), 2)]
    segs = []
    for k in range(len(pts)):
        (x0, y0), (x1, y1) = pts[k], pts[(k + 1) % len(pts)]
        segs.append((x0, y0, x1, y1, math.hypot(x1 - x0, y1 - y0)))
    perimeter = sum(s[4] for s in segs)

    poses = []
    for i in range(n):
        d = i * perimeter / n
        for x0, y0, x1, y1, length in segs:
            if d <= length:
                t = d / length
                poses.append((x0 + t * (x1 - x0),
                              y0 + t * (y1 - y0),
                              math.atan2(y1 - y0, x1 - x0)))
                break
            d -= length
    return poses

@launch_this
def main(
    is_sim: bool = True,
    use_foxglove: bool = True,
    initial_pose_x: float = -7.4,
    initial_pose_y: float = -15.4,
    initial_pose_a: float = +0.9,
    target_velocity: float = 1.2,
    fillet_radius: float = 0.8,
    real_ld: bool = False,
    wait_for_go: bool = False,
    ab_test: bool = False,
    speed_mode: str = "constant",
    lights: bool = True,
    n_vehicles: int = 1,
    use_acc_estimator: bool = True,
    use_lidar: bool = True,
):
    # conversion of string parameters to boolean
    is_sim = str(is_sim).lower() in ("true", "1", "yes")
    use_foxglove = str(use_foxglove).lower() in ("true", "1", "yes")
    real_ld = str(real_ld).lower() in ("true", "1", "yes")
    wait_for_go = str(wait_for_go).lower() in ("true", "1", "yes")
    ab_test = str(ab_test).lower() in ("true", "1", "yes")
    lights = str(lights).lower() in ("true", "1", "yes")
    use_acc_estimator = str(use_acc_estimator).lower() in ("true", "1", "yes")
    use_lidar = str(use_lidar).lower() in ("true", "1", "yes")
    n_vehicles = max(1, int(n_vehicles))

    bl = BetterLaunch()

    if not is_sim:

        # Start SVEA in real-world mode
        bl.include("svea_core", "svea.launch.py",
                   is_sim=is_sim, # = False
                   map_name=MAP_NAME,
                   initial_pose_x=initial_pose_x,
                   initial_pose_y=initial_pose_y,
                   initial_pose_a=initial_pose_a)

        # The SVEA launch system is built to be compatible with multiple SVEAs running simultaneously.
        # Default name is "self", so to add the static_path_follower node we need to namespace accordingly.
        with bl.group("self"):
        
            bl.node("my_examples", "static_path_follower.py",
                    name="static_path_follower",
                    params={'points': POINTS, 
                            'is_sim': is_sim,
                            'target_velocity': target_velocity,
                            'fillet_radius': fillet_radius,
                            'real_ld': real_ld,
                            'speed_mode': speed_mode,
                            'light_pos': LIGHT_POS,
                            'light_names': LIGHT_NAMES,
                            'wait_for_go': wait_for_go})
            
            bl.node("my_examples", "acc_estimator.py",
                    name="acc_estimator",
                    params={'cutoff_hz': 1.0})


    if is_sim:
        # Start n_vehicles SVEAs in simulation, each with its own static_path_follower node.
        # n_vehicles == 1: single svea_a at the given initial pose (original behaviour).
        # n_vehicles > 1: vehicles spread evenly along the closed path to avoid overlaps.

        if n_vehicles == 1:
            INITIAL_POSES = {"svea_a": (initial_pose_x, initial_pose_y, initial_pose_a)}
        else:
            INITIAL_POSES = {vehicle_name(i): pose
                             for i, pose in enumerate(poses_along_path(POINTS, n_vehicles))}

        bl.node("nav2_map_server", "map_server",
                name="map_server",
                params=dict(yaml_filename=bl.find('svea_core', f"{MAP_NAME}.yaml"),
                            use_sim_time=False))

        for name, (init_x, init_y, init_a) in INITIAL_POSES.items():
            
            bl.include("svea_core", "svea.launch.py",
                       name=name,
                       is_sim=is_sim,
                       is_indoor=True,
                       map_name=MAP_NAME,
                       use_map=False,
                       use_lidar=use_lidar,
                       initial_pose_x=init_x,
                       initial_pose_y=init_y,
                       initial_pose_a=init_a)

            # Add namespace to static_path_follower node so that it can be run for each SVEA independently
            with bl.group(name):

                bl.node("my_examples", "static_path_follower.py",
                        name="static_path_follower",
                        params={
                            "points": POINTS,
                            "is_sim": is_sim,
                            "target_velocity": target_velocity,
                            "fillet_radius": fillet_radius,
                            "real_ld": real_ld,
                            "speed_mode": speed_mode,
                            "light_pos": LIGHT_POS,
                            'light_names': LIGHT_NAMES,
                            "wait_for_go": wait_for_go,
                            "localization/base_frame": f"{name}/base_link",
                        })

                if use_acc_estimator:
                    bl.node("my_examples", "acc_estimator.py",
                            name="acc_estimator",
                            params={'cutoff_hz': 1.0})

    # Traffic lights: one node per light, positions from LIGHT_POS (marker only)
    if lights:
        for i, light_name in enumerate(LIGHT_NAMES):
            bl.include("el2425", "traffic_light.xml",
                       name=light_name,
                       pos_x=LIGHT_POS[2 * i],
                       pos_y=LIGHT_POS[2 * i + 1])


    if use_foxglove:
        bl.include("foxglove_bridge", "foxglove_bridge_launch.xml")

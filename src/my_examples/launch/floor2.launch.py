#! /usr/bin/env python3
from better_launch import BetterLaunch, launch_this

MAP_NAME = "floor2"
POINTS: list = [-2.3, -7.1, 10.5, 11.7, 5.7, 15.0, -7.3, -4.3]

# TEST positions: 1/3 and 2/3 of the right side of the path. Replace with the real ones.
LIGHT_NAMES: list = ['light_a', 'light_b']
LIGHT_POS: list = [1.97, -0.83, 6.23, 5.43]     # [x_a, y_a, x_b, y_b]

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
):
    # conversion of string parameters to boolean
    is_sim = str(is_sim).lower() in ("true", "1", "yes")
    use_foxglove = str(use_foxglove).lower() in ("true", "1", "yes")
    real_ld = str(real_ld).lower() in ("true", "1", "yes")
    wait_for_go = str(wait_for_go).lower() in ("true", "1", "yes")
    ab_test = str(ab_test).lower() in ("true", "1", "yes")
    lights = str(lights).lower() in ("true", "1", "yes")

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
        # Start two SVEAs (svea_a and svea_b) in simulation, each with its own static_path_follower node

        INITIAL_POSES = {
            "svea_a": (initial_pose_x, initial_pose_y, initial_pose_a),
            # "svea_b": (0.0, 0.0, 0.0),
        }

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

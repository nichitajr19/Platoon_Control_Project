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
    initial_pose_x: float = -2.31,
    initial_pose_y: float = -6.49,
    initial_pose_a: float = +0.96,
    target_velocity: float = 0.4,
    fillet_radius: float = 1.5,
    real_ld: bool = False,
    wait_for_go: bool = False,
    strategy: str = "IDM",
    lights: bool = True,
    follow_mode: bool = False,
    calibrated_speed: bool = True
):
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
        
            bl.node("my_examples", "static_path_follower_yuhao.py",
                    name="static_path_follower",
                    params={'points': POINTS, 
                            'is_sim': is_sim,
                            'target_velocity': target_velocity,
                            'fillet_radius': fillet_radius,
                            'real_ld': real_ld,
                            'wait_for_go': wait_for_go,
                            'strategy': strategy,
                            'light_pos': LIGHT_POS,
                            'light_names': LIGHT_NAMES,
                            'follow_mode': follow_mode,
                            'calibrated_speed': calibrated_speed,})
            
            bl.node("my_examples",
                            "v2v_gate.py",
                            name="v2v_gate", # used for SVEA_a for testing
                            params={
                                "in_topic": "/self/odometry/local",
                                "json_topic": "/team3/v2v/state_json",
                                "vehicle_id": "team3",
                                "in_acc_topic": "/self/estimated_acc",
                                "drop_duration": 5.0,
                                "auto_drop_at": -1.0,}
                            )
            
            bl.node("my_examples", "acc_estimator.py",
                            name="acc_estimator",
                            params={'cutoff_hz': 1.0})

        bl.node("my_examples",
                "v2v_link_monitor.py",
                name="v2v_link_monitor",
                params={
                    "topic": "/svea_b/leader/pose",
                    "timeout": 0.5,
                    "recover_n": 3,
                    "rate": 10.0,
                    },
                )

        bl.node("my_examples",
                "v2v_receiver.py",
                name="v2v_receiver",
                params={
                    "json_topic": "/team4/v2v/state_json",
                    },
                )
        
        # # Added a fake car for real-world testing
        # with bl.group("svea_b"):

        #             bl.node("my_examples", "static_path_follower_yuhao.py",
        #                     name="static_path_follower_b",
        #                     params={
        #                         "points": POINTS,
        #                         "is_sim": True,
        #                         "target_velocity": target_velocity,
        #                         "fillet_radius": fillet_radius,
        #                         "real_ld": real_ld,
        #                         "wait_for_go": wait_for_go,
        #                         "strategy": "minimum_time",
        #                         "light_pos": LIGHT_POS,
        #                         "light_names": LIGHT_NAMES,
        #                         "localization/base_frame": f"svea_b/base_link",
        #                         "follow_mode": False,  # SVEA_b will follow the path defined by points
        #                     })

    if is_sim:
        # Start two SVEAs (svea_a and svea_b) in simulation, each with its own static_path_follower node
        """
        SVEA_a follows SVEA_b
        """

        INITIAL_POSES = {
            "svea_b": (-0.048, -3.792, 0.973),
            "svea_a": (initial_pose_x, initial_pose_y, initial_pose_a),
        }

        bl.node("nav2_map_server", "map_server",
                name="map_server",
                params=dict(yaml_filename=bl.find('svea_core', f"{MAP_NAME}.yaml"),
                            use_sim_time=False))

        for name, (init_x, init_y, init_a) in INITIAL_POSES.items():
            
            if name == "svea_a":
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

                    bl.node("my_examples", "static_path_follower_yuhao.py",
                            name="static_path_follower_a",
                            params={
                                "points": POINTS,
                                "is_sim": is_sim,
                                "target_velocity": target_velocity,
                                "fillet_radius": fillet_radius,
                                "real_ld": real_ld,
                                "wait_for_go": False,
                                "strategy": "IDM",
                                "light_pos": LIGHT_POS,
                                "light_names": LIGHT_NAMES,
                                "localization/base_frame": f"{name}/base_link",
                                "follow_mode": True,  # SVEA_a will follow SVEA_b
                                "calibrated_speed": calibrated_speed,
                            })
                    
                    bl.node("my_examples", "acc_estimator.py",
                            name="acc_estimator_a",
                            params={'cutoff_hz': 1.0})

                    # bl.node("my_examples",
                    #         "v2v_gate.py",
                    #         name="v2v_gate_a", # used for SVEA_a to broadcast
                    #         params={
                    #         "in_topic": "/svea_a/odometry/local",
                    #         "out_pose_topic": "/svea_a/leader/pose",
                    #         "out_vel_topic": "/svea_a/leader/velocity",
                    #         "in_acc_topic": "/svea_a/estimated_acc",
                    #         "out_acc_topic": "/svea_a/leader/acc",
                    #         "drop_duration": 3.0,
                    #         "auto_drop_at": -1.0,})
                    
            
            if name == "svea_b":
                bl.include("svea_core", "svea.launch.py",
                        name=name,
                        is_sim=is_sim,
                        is_indoor=True,
                        map_name=MAP_NAME,
                        use_map=False,
                        initial_pose_x=init_x,
                        initial_pose_y=init_y,
                        initial_pose_a=init_a)
                
                with bl.group(name):

                    bl.node("my_examples", "static_path_follower_yuhao.py",
                            name="static_path_follower_b",
                            params={
                                "points": POINTS,
                                "is_sim": is_sim,
                                "target_velocity": 1.0,
                                "fillet_radius": fillet_radius,
                                "real_ld": real_ld,
                                "wait_for_go": False,
                                "strategy": "minimum_time",
                                "light_pos": LIGHT_POS,
                                "light_names": LIGHT_NAMES,
                                "localization/base_frame": f"{name}/base_link",
                                "follow_mode": False,  # SVEA_b will follow the path defined by points
                                "calibrated_speed": calibrated_speed,
                            })
                    
                    bl.node("my_examples", "acc_estimator.py",
                            name="acc_estimator_b",
                            params={'cutoff_hz': 1.0})

                    bl.node("my_examples",
                            "v2v_gate.py",
                            name="v2v_gate", # used for SVEA_b for testing
                            params={
                                "in_topic": "/svea_b/odometry/local",
                                "out_pose_topic": "/svea_b/leader/pose",
                                "out_vel_topic": "/svea_b/leader/velocity",
                                "in_acc_topic": "/svea_b/estimated_acc",
                                "out_acc_topic": "/svea_b/leader/acc",
                                "drop_duration": 5.0,
                                "auto_drop_at": -1.0,}
                            )
            
        bl.node("my_examples",
                "v2v_link_monitor.py",
                name="v2v_link_monitor",
                params={
                    "topic": "/svea_b/leader/pose",
                    "timeout": 0.5,
                    "recover_n": 3,
                    "rate": 10.0,
                    },
                )

        bl.node("my_examples",
                "v2v_receiver.py",
                name="v2v_receiver",
                params={
                    },
                )
    
    if lights:
        for i, light_name in enumerate(LIGHT_NAMES):
            with bl.group(light_name):
                bl.include("el2425", "traffic_light.xml",
                           name=light_name,
                           pos_x=LIGHT_POS[2*i],
                           pos_y=LIGHT_POS[2*i+1],
                           alpha=1.0)
    if use_foxglove:
        bl.include("foxglove_bridge", "foxglove_bridge_launch.xml")

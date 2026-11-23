#! /usr/bin/env python3
"""Speed step test: SVEA stack + step_test node + acc_estimator.

Real car (namespace `self`):
    ros2 launch my_examples step_test.launch.py is_sim:=false program:=small_steps follow_path:=true
Simulation (namespace `svea_a`), same arguments with is_sim:=true.
See team3_docs/step_test_real_car.md.
"""
from better_launch import BetterLaunch, launch_this

MAP_NAME = "floor2"
POINTS: list = [-2.3, -7.1, 10.5, 11.7, 5.7, 15.0, -7.3, -4.3]   # same path as floor2.launch.py


@launch_this
def main(
    is_sim: bool = True,
    use_foxglove: bool = True,
    initial_pose_x: float = -2.31,
    initial_pose_y: float = -6.49,
    initial_pose_a: float = 0.96,
    program: str = "legacy",      # legacy | small_steps | low_map | brake | custom
    cycles: int = 2,
    v_step: float = 0.5,          # [m/s] legacy program only
    levels: str = "0.3,0.5,0.3",  # [m/s] custom program only, comma separated
    t_hold: float = 2.5,          # [s] legacy and custom programs
    t_rest: float = 3.0,          # [s]
    follow_path: bool = True,     # pure pursuit steering on the floor2 path
    steering: float = 0.0,        # [rad] constant steering when follow_path is false
    allow_negative: bool = False, # brake program: let the negative command through
    wait_for_go: bool = True,
    start_test: bool = True,      # false: only the SVEA stack + acc_estimator (run step_test with ros2 run)
    actuation_model: str = "ideal",   # sim only: ideal | real (identified dead time and lag)
    dead_time: float = -1.0,          # sim only: overrides when >= 0
    dead_time_still: float = -1.0,
    speed_tau: float = -1.0,
):
    to_bool = lambda s: str(s).lower() in ("true", "1", "yes")
    is_sim = to_bool(is_sim)
    use_foxglove = to_bool(use_foxglove)
    follow_path = to_bool(follow_path)
    allow_negative = to_bool(allow_negative)
    wait_for_go = to_bool(wait_for_go)
    start_test = to_bool(start_test)

    name = "svea_a" if is_sim else "self"
    bl = BetterLaunch()

    if is_sim:
        bl.node("nav2_map_server", "map_server",
                name="map_server",
                params=dict(yaml_filename=bl.find('svea_core', f"{MAP_NAME}.yaml"),
                            use_sim_time=False))
        bl.include("svea_core", "svea.launch.py",
                   name=name,
                   is_sim=True,
                   is_indoor=True,
                   map_name=MAP_NAME,
                   use_map=False,
                   initial_pose_x=initial_pose_x,
                   initial_pose_y=initial_pose_y,
                   initial_pose_a=initial_pose_a,
                   actuation_model=actuation_model,
                   dead_time=dead_time,
                   dead_time_still=dead_time_still,
                   speed_tau=speed_tau)
    else:
        bl.include("svea_core", "svea.launch.py",
                   is_sim=False,
                   map_name=MAP_NAME,
                   initial_pose_x=initial_pose_x,
                   initial_pose_y=initial_pose_y,
                   initial_pose_a=initial_pose_a)

    with bl.group(name):
        if start_test:
            bl.node("my_examples", "step_test.py",
                    name="step_test",
                    params={
                        "localization/base_frame": f"{name}/base_link",
                        "program": str(program),
                        "cycles": int(cycles),
                        "v_step": float(v_step),
                        "levels": [float(v) for v in str(levels).split(",")],
                        "t_hold": float(t_hold),
                        "t_rest": float(t_rest),
                        "follow_path": follow_path,
                        "points": POINTS,
                        "steering": float(steering),
                        "allow_negative": allow_negative,
                        "wait_for_go": wait_for_go,
                    })

        bl.node("my_examples", "acc_estimator.py",
                name="acc_estimator",
                params={'cutoff_hz': 1.0})

    if use_foxglove:
        bl.include("foxglove_bridge", "foxglove_bridge_launch.xml")

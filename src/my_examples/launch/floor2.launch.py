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


# Ring road ("rotonda") in the middle corridor of floor2. Largest circle that keeps
# about 1 m from the walls: radius 2.9 m at (1.2, 3.0). The tables and the small
# clutter of the map must be moved away (in the real room) / ignored (map_obstacle_stop).
RING_CENTER: tuple = (1.2, 3.0)
RING_RADIUS: float = 2.5

SVEA_LENGTH: float = 0.586     # [m] bumper to bumper (svea_core/models/platooning.py)
V2V_TOPIC: str = "/team3/v2v/state_json"   # JSON state of every car (agreed between the teams)


def leader_of(names: list, i: int, closed: bool):
    """Car followed by names[i]: the one before it in the list. The first car leads
    (None), except on the ring, where it follows the last one (closed chain)."""
    if i > 0:
        return names[i - 1]
    return names[-1] if closed and len(names) > 1 else None


def poses_on_ring(cx: float, cy: float, radius: float, n: int) -> list:
    """n poses evenly spaced on the circle, heading along it (counter-clockwise).
    Car i is behind car i-1 (clockwise from it): svea_a leads, svea_b follows it, ..."""
    poses = []
    for i in range(n):
        a = -2 * math.pi * i / n
        poses.append((cx + radius * math.cos(a), cy + radius * math.sin(a), a + math.pi / 2))
    return poses


def vehicle_name(i: int) -> str:
    """svea_a, svea_b, ... svea_z, then svea_26, svea_27, ..."""
    return f"svea_{chr(ord('a') + i)}" if i < 26 else f"svea_{i}"


def poses_along_path(points: list, n: int) -> list:
    """Spread n poses at equal arc-length spacing along the closed polygon
    defined by points ([x0, y0, x1, y1, ...]). Heading = segment direction.
    Car i is behind car i-1 along the driving direction: svea_a leads."""
    pts = [(points[k], points[k + 1]) for k in range(0, len(points), 2)]
    segs = []
    for k in range(len(pts)):
        (x0, y0), (x1, y1) = pts[k], pts[(k + 1) % len(pts)]
        segs.append((x0, y0, x1, y1, math.hypot(x1 - x0, y1 - y0)))
    perimeter = sum(s[4] for s in segs)

    poses = []
    for i in range(n):
        d = ((n - i) % n) * perimeter / n
        for x0, y0, x1, y1, length in segs:
            if d <= length:
                t = d / length
                poses.append((x0 + t * (x1 - x0),
                              y0 + t * (y1 - y0),
                              math.atan2(y1 - y0, x1 - x0)))
                break
            d -= length
    return poses

def add_car_following(bl, name: str, leader, p: dict, use_acc_estimator: bool):
    """Nodes of one car, inside its namespace, for car following over V2V:

      v2v_gate          own state -> JSON on V2V_TOPIC (vehicle_id = name)
      v2v_receiver      JSON of the leader only (leader_id) -> leader/pose, leader/velocity, leader/acc
      v2v_link_monitor  leader/pose -> v2v_link_monitor/link_ok
                        (these three in one process, v2v_stack.py)
      follower          static_path_follower_yuhao.py, IDM on the leader (no leader: drives alone)

    Only the JSON topic is shared between the cars, so a leader can also run on another
    PC or be a real car, if a bridge (FleetMQ / Zenoh) carries V2V_TOPIC.
    """
    bl.node("my_examples", "static_path_follower_yuhao.py",
            name="static_path_follower",
            params={
                "points": p["points"],
                "is_sim": p["is_sim"],
                "target_velocity": p["target_velocity"],
                "fillet_radius": p["fillet_radius"],
                "real_ld": p["real_ld"],
                "wait_for_go": p["wait_for_go"],
                "strategy": "IDM" if leader else p["lead_strategy"],
                "light_pos": p["light_pos"],
                "light_names": p["light_names"],
                "use_lights": p["use_lights"],
                "localization/base_frame": f"{name}/base_link",
                "follow_mode": leader is not None,
                "calibrated_speed": True,
                "leader_pose_topic": "leader/pose",
                "leader_vel_topic": "leader/velocity",
                "leader_acc_topic": "leader/acc",
                "link_ok_topic": "v2v_link_monitor/link_ok",
                "gap_mode": "path",
                "car_length": SVEA_LENGTH,
                "time_gap": p["time_gap"],
                "idm_accel": p["idm_accel"],
                "ring": p["ring"],
                "map_obstacle_stop": p["map_obstacle_stop"],
                "speed_source": "mpc" if p["mpc"] else "idm",
            })
    if use_acc_estimator:
        bl.node("my_examples", "acc_estimator.py", name="acc_estimator", params={'cutoff_hz': 1.0})
    # gate + receiver + link monitor in one process (v2v_stack.py): fewer DDS participants
    params = {"in_topic": f"/{name}/odometry/local",
              "in_acc_topic": f"/{name}/estimated_acc" if use_acc_estimator else "",
              "json_topic": V2V_TOPIC,
              "vehicle_id": name,
              "leader_id": leader or "",
              "out_pose_topic": "leader/pose",
              "out_vel_topic": "leader/velocity",
              "out_acc_topic": "leader/acc",
              "topic": "leader/pose",          # link monitor
              "timeout": 0.5,
              "recover_n": 3}
    bl.node("my_examples", "v2v_stack.py", name="v2v", params=params)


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
    track: str = "loop",              # loop: the floor2 path (points) | ring: circle in the middle corridor
    ring_center_x: float = RING_CENTER[0],
    ring_center_y: float = RING_CENTER[1],
    ring_radius: float = RING_RADIUS,
    actuation_model: str = "ideal",   # sim: ideal | real (identified dead time and lag)
    dead_time: float = -1.0,          # sim: [s] override of the dead time while moving
    dead_time_still: float = -1.0,    # sim: [s] override of the dead time from standstill
    speed_tau: float = -1.0,          # sim: [s] override of the time constant
    follow: bool = False,             # sim: car following (IDM, static_path_follower_yuhao) with V2V
    idm_time_gap: float = 1.5,        # follow: IDM desired time gap T [s]
    idm_accel: float = 1.0,           # follow: IDM maximum acceleration a [m/s^2]
    lead_strategy: str = "minimum_time",  # follow, loop: traffic-light strategy of the first car (minimum_time | IDM)
    mpc: bool = False,                # follow + ring: centralized MPC (ring_mpc_node.py) drives all the cars, IDM as fallback
    mpc_enabled: bool = True,         # mpc: False = start with the IDM, switch on with /mpc/enable
    mpc_v_ref: float = 1.2,           # mpc: cruise speed [m/s]
    mpc_horizon: int = 40,            # mpc: prediction horizon [steps of 0.1 s]
    mpc_latency: float = 0.0,         # mpc: extra loop delay [s] added to the dead time in the MPC model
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
    follow = str(follow).lower() in ("true", "1", "yes")
    mpc = str(mpc).lower() in ("true", "1", "yes")
    mpc_enabled = str(mpc_enabled).lower() in ("true", "1", "yes")
    n_vehicles = max(1, int(n_vehicles))
    track = str(track).lower()
    assert lead_strategy in ("minimum_time", "IDM"), f"lead_strategy must be minimum_time or IDM, not {lead_strategy!r}"
    assert track in ("loop", "ring"), f"track must be 'loop' or 'ring', not {track!r}"
    on_ring = track == "ring"
    assert not mpc or (follow and on_ring and is_sim), "mpc:=true needs follow:=true track:=ring (sim)"
    ring = [float(ring_center_x), float(ring_center_y), float(ring_radius) if on_ring else 0.0]
    if on_ring:
        # the lights stand on the loop, not on the ring: a red light would stop the cars
        lights = False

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
                            'wait_for_go': wait_for_go,
                            'ring': ring,
                            'map_obstacle_stop': not on_ring})
            
            bl.node("my_examples", "acc_estimator.py",
                    name="acc_estimator",
                    params={'cutoff_hz': 1.0})


    if is_sim:
        # Start n_vehicles SVEAs in simulation, each with its own static_path_follower node.
        # n_vehicles == 1: single svea_a at the given initial pose (original behaviour).
        # n_vehicles > 1: vehicles spread evenly along the closed path to avoid overlaps.

        if on_ring:
            INITIAL_POSES = {vehicle_name(i): pose
                             for i, pose in enumerate(poses_on_ring(*ring, n_vehicles))}
        elif n_vehicles == 1:
            INITIAL_POSES = {"svea_a": (initial_pose_x, initial_pose_y, initial_pose_a)}
        else:
            INITIAL_POSES = {vehicle_name(i): pose
                             for i, pose in enumerate(poses_along_path(POINTS, n_vehicles))}

        bl.node("nav2_map_server", "map_server",
                name="map_server",
                params=dict(yaml_filename=bl.find('svea_core', f"{MAP_NAME}.yaml"),
                            use_sim_time=False))

        names = list(INITIAL_POSES)
        if follow:
            print("car following: " + ", ".join(
                f"{n} -> {leader_of(names, i, on_ring) or 'leads'}" for i, n in enumerate(names)))

        for i, (name, (init_x, init_y, init_a)) in enumerate(INITIAL_POSES.items()):
            
            bl.include("svea_core", "svea.launch.py",
                       name=name,
                       is_sim=is_sim,
                       is_indoor=True,
                       map_name=MAP_NAME,
                       use_map=False,
                       use_lidar=use_lidar,
                       actuation_model=actuation_model,
                       dead_time=dead_time,
                       dead_time_still=dead_time_still,
                       speed_tau=speed_tau,
                       initial_pose_x=init_x,
                       initial_pose_y=init_y,
                       initial_pose_a=init_a)

            # Add namespace to static_path_follower node so that it can be run for each SVEA independently
            with bl.group(name):

                if follow:
                    add_car_following(bl, name, leader_of(names, i, on_ring), dict(
                        points=POINTS, is_sim=is_sim, target_velocity=target_velocity,
                        fillet_radius=fillet_radius, real_ld=real_ld, wait_for_go=wait_for_go,
                        light_pos=LIGHT_POS, light_names=LIGHT_NAMES, use_lights=lights,
                        ring=ring, map_obstacle_stop=not on_ring, time_gap=idm_time_gap,
                        idm_accel=idm_accel, lead_strategy=lead_strategy, mpc=mpc),
                        use_acc_estimator)
                    continue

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
                            "ring": ring,
                            "map_obstacle_stop": not on_ring,
                        })

                if use_acc_estimator:
                    bl.node("my_examples", "acc_estimator.py",
                            name="acc_estimator",
                            params={'cutoff_hz': 1.0})

    # Centralized MPC of the ring: reads the V2V JSON of all the cars, sends /<car>/mpc/cmd
    if is_sim and mpc:
        bl.node("my_examples", "ring_mpc_node.py", name="ring_mpc",
                params={"vehicles": names,
                        "json_topic": V2V_TOPIC,
                        "ring": ring,
                        "car_length": SVEA_LENGTH,
                        "wait_for_go": wait_for_go,
                        "enabled": mpc_enabled,
                        "v_ref": float(mpc_v_ref),
                        "horizon": int(mpc_horizon),
                        "latency": float(mpc_latency)})

    # Traffic lights: one node per light, positions from LIGHT_POS (marker only)
    if lights:
        for i, light_name in enumerate(LIGHT_NAMES):
            bl.include("el2425", "traffic_light.xml",
                       name=light_name,
                       pos_x=LIGHT_POS[2 * i],
                       pos_y=LIGHT_POS[2 * i + 1])


    if use_foxglove:
        bl.include("foxglove_bridge", "foxglove_bridge_launch.xml")

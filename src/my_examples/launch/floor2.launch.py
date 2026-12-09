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


def poses_in_platoon(points: list, n: int, car_length: float, gap: float) -> list:
    """Place an ordered, compact train on the clear P2->P3 straight segment."""
    pts=[(points[k],points[k+1]) for k in range(0,len(points),2)]
    start,end=pts[2],pts[3]
    dx,dy=end[0]-start[0],end[1]-start[1]
    length=math.hypot(dx,dy)
    spacing=car_length+gap
    margin=2.0
    if spacing<=0 or (n-1)*spacing>length-margin:
        raise ValueError(f"{n} vehicles with {gap:.2f} m gaps do not fit on the straight startup segment")
    yaw=math.atan2(dy,dx)
    leader_t=(length-margin)/length
    return [(start[0]+(leader_t-i*spacing/length)*dx,
             start[1]+(leader_t-i*spacing/length)*dy,yaw) for i in range(n)]


def poses_queued_at_light(points: list, n: int, car_length: float, gap: float,
                          light_x: float, light_y: float, stand_off: float = 0.60) -> list:
    """Place cars in order immediately upstream of a stop line on a closed path."""
    pts = [(points[k], points[k + 1]) for k in range(0, len(points), 2)]
    segments = []
    light_s = None
    progress = 0.0
    for i, a in enumerate(pts):
        b = pts[(i + 1) % len(pts)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        t = min(1.0, max(0.0, ((light_x - a[0]) * dx + (light_y - a[1]) * dy) /
                               (length * length)))
        projected = (a[0] + t * dx, a[1] + t * dy)
        distance = math.hypot(light_x - projected[0], light_y - projected[1])
        if light_s is None or distance < light_s[0]:
            light_s = (distance, progress + t * length)
        segments.append((a, b, length, progress))
        progress += length
    perimeter = progress
    stop_s = light_s[1]
    center_spacing = car_length + gap
    if n > 1 and (n - 1) * center_spacing + stand_off >= perimeter:
        raise ValueError("queued platoon does not fit on the closed path")

    poses = []
    for i in range(n):
        s = (stop_s - stand_off - i * center_spacing) % perimeter
        for a, b, length, start_s in segments:
            if s <= start_s + length or start_s + length == perimeter:
                t = (s - start_s) / length
                poses.append((a[0] + t * (b[0] - a[0]),
                              a[1] + t * (b[1] - a[1]),
                              math.atan2(b[1] - a[1], b[0] - a[0])))
                break
    return poses


def parse_names(text: str) -> list:
    """'nichita_a, nichita_b' -> ['nichita_a', 'nichita_b'] ('' -> [])."""
    return [n.strip() for n in str(text).split(",") if n.strip()]


def add_car_following(bl, name: str, leader, p: dict, use_acc_estimator: bool,
                      leader_topic: str = "", ns: str = ""):
    """Nodes of one car, inside its namespace, for car following over V2V:

      v2v_gate          own state -> JSON on V2V_TOPIC (vehicle_id = name)
      v2v_receiver      JSON of the leader only (leader_id) -> leader/pose, leader/velocity, leader/acc
      v2v_link_monitor  leader/pose -> v2v_link_monitor/link_ok
                        (these three in one process, v2v_stack.py)
      follower          static_path_follower_yuhao.py, IDM on the leader (no leader: drives alone)

    Only the JSON topic is shared between the cars, so a leader can also run on another
    PC or be a real car, if a bridge (FleetMQ / Zenoh) carries the JSON topic.
    leader_topic: JSON topic of the leader when it is not p["v2v_topic"] (leader on
    another PC; several, comma separated, when it may be on any of them); '' = the leader
    is local.
    ns: namespace of the car's own topics when it differs from its V2V name (real SVEA:
    "self", V2V name e.g. svea7); '' = name. Call it inside bl.group(ns or name).
    """
    real = bool(ns) and ns != name
    ns = ns or name
    extra = {} if real else {"localization/base_frame": f"{name}/base_link"}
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
                **extra,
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
                "min_gap": p["min_gap"],
                "idm_decel": p["idm_decel"],
                "max_decel": p["max_decel"],
                "ring": p["ring"],
                "map_obstacle_stop": p["map_obstacle_stop"],
                "speed_source": "mpc" if p["mpc"] else "idm",   # p["mpc"]: this car is commanded
            })
    if use_acc_estimator:
        bl.node("my_examples", "acc_estimator.py", name="acc_estimator", params={'cutoff_hz': 1.0})
    # gate + receiver + link monitor in one process (v2v_stack.py): fewer DDS participants
    params = {"in_topic": f"/{ns}/odometry/local",
              "in_acc_topic": f"/{ns}/estimated_acc" if use_acc_estimator else "",
              "cap_topic": f"/{ns}/idm/speed_cap",   # "speed_cap" in the JSON: for a central MPC
              "json_topic": p["v2v_topic"],
              "leader_json_topic": leader_topic,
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
    light_nodes: bool = True,         # lights: false = start no light node here; the cars read
                                      # /light_x/state from another machine (FleetMQ), one clock
    map_obstacle_stop: bool = True,
    n_vehicles: int = 1,
    use_acc_estimator: bool = True,
    use_lidar: bool = True,
    track: str = "loop",              # loop: closed floor2 route | straight (alias floor2): open waypoint route | ring: circle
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
    idm_min_gap: float = 0.5,         # follow: IDM minimum gap s0 [m] (bumper to bumper)
    idm_decel: float = 1.0,           # follow: IDM comfortable deceleration b [m/s^2]
    idm_max_decel: float = -1.0,      # follow: braking limit of the IDM [m/s^2]; <= 0 = none
    lead_strategy: str = "minimum_time",  # follow, loop: traffic-light strategy of the first car (minimum_time | IDM)
    mpc: bool = False,                # follow + ring/straight: centralized MPC, IDM as fallback
    mpc_enabled: bool = True,         # mpc: False = start with the IDM, switch on with /mpc/enable
    mpc_v_ref: float = 1.2,           # mpc: cruise speed [m/s]
    mpc_horizon: int = 40,            # mpc: prediction horizon [steps of 0.1 s]
    mpc_latency: float = 0.0,         # mpc: extra loop delay [s] added to the dead time in the MPC model
    mpc_time_gap: float = 0.4,        # mpc: h of the safety gap d_min + h v [s] (the IDM's T)
    mpc_min_gap: float = 0.3,         # mpc: d_min of the safety gap [m] (the IDM's s0)
    mpc_accel: float = 1.0,           # mpc: acceleration limit [m/s^2] (the IDM's a)
    mpc_decel: float = 1.3,           # mpc: braking limit [m/s^2]
    same_spacing: bool = False,       # true: IDM and MPC share the spacing and the limits:
                                      # h = idm_time_gap, d_min = idm_min_gap, a_acc = idm_accel,
                                      # braking limit mpc_decel for both (fair IDM vs MPC tests)
    mpc_clock_correction: bool = True,  # mpc: estimate the clock offset of every sender
    mpc_gap_ref: float = 1.5,         # straight MPC: desired bumper gap [m]
    mpc_q_v: float = 1.0,             # straight MPC: speed tracking weight
    mpc_q_g: float = 0.5,             # straight MPC: gap tracking weight
    mpc_q_dv: float = 1.0,            # straight MPC: predecessor speed matching weight
    mpc_r_du: float = 5.0,            # straight MPC: command change penalty
    mpc_rho1: float = 1000.0,         # straight MPC: linear safety slack penalty
    mpc_rho2: float = 1000.0,         # straight MPC: quadratic safety slack penalty
    mpc_robust_stop: bool = False,    # straight MPC: soft stop lines, yellow dilemma zone, no command
                                      # when the solver fails (False = original behaviour)
    mpc_controlled: str = "",         # mpc: cars the MPC commands, comma separated ('' = all);
                                      # the others keep speed_source:=idm
    mpc_string_stab: str = "off",     # mpc: string stability off | paper | pf (ring_mpc/README.md)
    mpc_ss_gamma: float = -1.0,       # mpc: paper: gamma of the 2nd car; pf: ratio (<= 0: 0.45 / 0.9)
    mpc_ss_eps: float = 0.8,          # mpc: paper: trust region eps^p (the paper's 0.5 oscillates)
    mpc_ss_rho: float = 100.0,        # mpc: weight of the string-stability slack
    mpc_max_state_age: float = 0.5,   # mpc: [s] no command if a car's state is older (several machines: 1.0)
    # --- MPC over several machines (team3_docs/v2v_two_pcs_summary.md section 7)
    mpc_mode: str = "central",        # central: ONE machine solves for every car | replicated: every
                                      # machine solves for every car and commands its own
    mpc_host: bool = True,            # central: true = this machine runs the MPC; false = it receives
                                      # its cars' plans (mpc_cmd_relay.py)
    mpc_vehicles: str = "",           # mpc: ALL the cars in ring order, on every machine ('' = this machine's)
    mpc_machines: str = "",           # central host: cars of the other machines, "svea7:svea7; stefano:stefano_a,stefano_b"
    mpc_plan_len: int = 10,           # central: commands of the plan sent to the other machines (1 s)
    machine_name: str = "",           # name of this machine in the MPC topics ('' = first part of v2v_topic)
    initial_gap: float = 1.5,         # straight track: bumper gap at startup [m]
    spacing: float = 1.7,             # loop queue: bumper gap between stopped cars [m]
    start_at_light: bool = False,     # queue all cars upstream of light_a
    light_stand_off: float = 0.60,    # front car center distance before light_a [m]
    light_count: int = 2,             # number of lights to launch (1 for isolated scenarios)
    ring_light: bool = False,         # ring: light_a ON the ring at ring_light_angle; its state from
                                      # experiment.py (fleet_topic, schedule key light) or, without
                                      # fleet_topic, from a timed light node (light_*_time)
    ring_light_angle: float = 20.0,   # ring: position of light_a [deg, ccw from +x]; 20 = just
                                      # ahead of slot 0 with 9 cars
    light_alpha: float = 1.0,         # light phase jitter [s]
    light_red_time: float = 12.0,
    light_yellow_time: float = 2.0,
    light_green_time: float = 5.0,
    # --- cars split over several PCs (FleetMQ), see team3_docs/fleetmq_two_pcs.md
    vehicle_names: str = "",          # car names, comma separated ('' = svea_a, ...); sets n_vehicles. Real car: its V2V name
    total_slots: int = 0,             # sim: cars on ALL the PCs: the spacing is computed for this many (0 = n_vehicles)
    first_slot: int = 0,              # sim: slot of this PC's first car (0 = first PC; 2 = after 2 cars of the other PC)
    v2v_topic: str = V2V_TOPIC,       # follow: JSON topic this PC's cars publish on (one per PC with FleetMQ)
    remote_v2v_topic: str = "",       # JSON topics of the other machines' cars (FleetMQ), comma separated; '' = none
    first_leader: str = "",           # follow: car of the other PC that this PC's first car follows ('' = none)
    go_topic: str = "",               # JSON go topic go_all.py sends on from this machine (FleetMQ); '' = none
    remote_go_topics: str = "",       # JSON go topics of the other machines, comma separated: go_relay.py
                                      # turns them into /go here; '' = none
    fleet_topic: str = "",            # experiment.py fleet state, the same on every machine, e.g.
                                      # /yuhao/fleet_json (the host's): fleet_relay.py applies it
                                      # here; the machine named in it publishes it over FleetMQ
):
    # conversion of string parameters to boolean
    is_sim = str(is_sim).lower() in ("true", "1", "yes")
    use_foxglove = str(use_foxglove).lower() in ("true", "1", "yes")
    real_ld = str(real_ld).lower() in ("true", "1", "yes")
    wait_for_go = str(wait_for_go).lower() in ("true", "1", "yes")
    ab_test = str(ab_test).lower() in ("true", "1", "yes")
    lights = str(lights).lower() in ("true", "1", "yes")
    map_obstacle_stop = str(map_obstacle_stop).lower() in ("true", "1", "yes")
    use_acc_estimator = str(use_acc_estimator).lower() in ("true", "1", "yes")
    use_lidar = str(use_lidar).lower() in ("true", "1", "yes")
    follow = str(follow).lower() in ("true", "1", "yes")
    mpc = str(mpc).lower() in ("true", "1", "yes")
    mpc_enabled = str(mpc_enabled).lower() in ("true", "1", "yes")
    start_at_light = str(start_at_light).lower() in ("true", "1", "yes")
    light_nodes = str(light_nodes).lower() in ("true", "1", "yes")
    mpc_robust_stop = str(mpc_robust_stop).lower() in ("true", "1", "yes")
    same_spacing = str(same_spacing).lower() in ("true", "1", "yes")
    mpc_clock_correction = str(mpc_clock_correction).lower() in ("true", "1", "yes")
    # spacing policy and limits: IDM gap s0 + v T (+ dynamic term), MPC safety gap d_min + h v
    idm_max_decel = float(idm_max_decel)
    limits = {"h_safe": float(mpc_time_gap), "d_min": float(mpc_min_gap),
              "a_acc": float(mpc_accel), "a_dec": float(mpc_decel)}
    if same_spacing:
        limits = {"h_safe": float(idm_time_gap), "d_min": float(idm_min_gap),
                  "a_acc": float(idm_accel), "a_dec": float(mpc_decel)}
        idm_max_decel = float(mpc_decel)
    if follow:
        print(f"IDM: T {float(idm_time_gap)} s, s0 {float(idm_min_gap)} m, a {float(idm_accel)}, "
              f"b {float(idm_decel)}, braking limit "
              f"{idm_max_decel if idm_max_decel > 0 else 'none'}"
              + (f" | MPC: h {limits['h_safe']} s, d_min {limits['d_min']} m, "
                 f"a_acc {limits['a_acc']}, a_dec {limits['a_dec']}" if mpc else "")
              + (" (same_spacing)" if same_spacing else ""))
    names_arg = parse_names(vehicle_names)
    if names_arg:
        assert len(set(names_arg)) == len(names_arg), f"duplicated names in vehicle_names: {names_arg}"
        n_vehicles = len(names_arg)
    n_vehicles = max(1, int(n_vehicles))
    total_slots = int(total_slots) if int(total_slots) > 0 else n_vehicles
    first_slot = int(first_slot)
    assert 0 <= first_slot and first_slot + n_vehicles <= total_slots, \
        f"cars in slots {first_slot}..{first_slot + n_vehicles - 1}, but total_slots is {total_slots}"
    first_leader = str(first_leader).strip()
    remote_topics = parse_names(remote_v2v_topic)
    remote_v2v_topic = ",".join(remote_topics)       # the leader may be on any of them
    assert not first_leader or remote_topics, "first_leader needs remote_v2v_topic (its JSON topic)"
    mpc_host = str(mpc_host).lower() in ("true", "1", "yes")
    mpc_mode = str(mpc_mode).lower()
    assert mpc_mode in ("central", "replicated"), f"mpc_mode must be central or replicated, not {mpc_mode!r}"
    machine_name = str(machine_name).strip() or (v2v_topic.strip("/").split("/")[0] or "team3")
    fleet_topic = str(fleet_topic).strip()
    assert not fleet_topic or fleet_topic.startswith("/"), f"fleet_topic {fleet_topic!r}: start with /"
    fleet_host = bool(fleet_topic) and fleet_topic.strip("/").split("/")[0] == machine_name
    # With another PC (FleetMQ) the cars publish on a local topic and v2v_batcher.py packs all
    # of them into one message on v2v_topic: the FleetMQ SDK keeps only the latest message of a
    # topic, so separate messages of several cars overwrite each other and get lost.
    car_topic = f"{v2v_topic}_local" if remote_v2v_topic else v2v_topic
    track = str(track).lower()
    mpc_string_stab = str(mpc_string_stab).lower()
    assert mpc_string_stab in ("off", "paper", "pf"), \
        f"mpc_string_stab must be off, paper or pf, not {mpc_string_stab!r}"
    ss_params = {"ss_mode": mpc_string_stab, "ss_gamma": float(mpc_ss_gamma),
                 "ss_eps": float(mpc_ss_eps), "ss_rho": float(mpc_ss_rho)}
    mpc_sel = parse_names(mpc_controlled)
    if track == "floor2":
        track = "straight"   # alias: the floor2 lap driven as open progress (straight MPC)
    assert lead_strategy in ("minimum_time", "IDM"), f"lead_strategy must be minimum_time or IDM, not {lead_strategy!r}"
    assert track in ("loop", "ring", "straight"), \
        f"track must be 'loop', 'straight' (alias 'floor2') or 'ring', not {track!r}"
    light_count = max(1, min(len(LIGHT_NAMES), int(light_count)))
    active_light_names = LIGHT_NAMES[:light_count]
    active_light_pos = LIGHT_POS[:2 * light_count]
    assert not start_at_light or (track in ("loop", "straight") and lights), \
        "start_at_light:=true requires the loop or straight track with lights:=true"
    on_ring = track == "ring"
    on_straight = track == "straight"
    # Keep the waypoint order used by the path follower (counter-clockwise).
    # Repeat the first point so the MPC can project progress across the closing
    # segment without treating a lap boundary as a jump back to s=0.
    route_points = POINTS + POINTS[:2] if on_straight else POINTS
    assert not mpc or (follow and (on_ring or on_straight)), \
        "mpc:=true needs follow:=true and track:=ring or straight"
    ring = [float(ring_center_x), float(ring_center_y), float(ring_radius) if on_ring else 0.0]
    ring_light = str(ring_light).lower() in ("true", "1", "yes") and on_ring
    if on_ring and not ring_light:
        # the lights stand on the loop, not on the ring: a red light would stop the cars
        lights = False
    if ring_light:
        ang = math.radians(float(ring_light_angle))
        lights = True
        active_light_names = LIGHT_NAMES[:1]
        active_light_pos = [ring[0] + ring[2] * math.cos(ang), ring[1] + ring[2] * math.sin(ang)]
        if str(fleet_topic).strip():
            light_nodes = False          # experiment.py sets the light on every machine
        print(f"ring light: light_a at ({active_light_pos[0]:.2f}, {active_light_pos[1]:.2f}), "
              f"{float(ring_light_angle):.0f} deg; state "
              + ("from experiment.py (fleet_topic)" if str(fleet_topic).strip() else
                 "from a light node here" if light_nodes else "from another machine"))

    bl = BetterLaunch()

    # parameters of the car-following nodes, the same for simulated and real cars
    car_p = dict(points=route_points, is_sim=is_sim, target_velocity=target_velocity,
                 fillet_radius=fillet_radius, real_ld=real_ld, wait_for_go=wait_for_go,
                 light_pos=active_light_pos, light_names=active_light_names, use_lights=lights,
                 ring=ring, map_obstacle_stop=map_obstacle_stop and not on_ring,
                 time_gap=idm_time_gap, idm_accel=idm_accel, min_gap=float(idm_min_gap),
                 idm_decel=float(idm_decel), max_decel=idm_max_decel, lead_strategy=lead_strategy,
                 v2v_topic=car_topic)

    def slot_poses() -> list:
        """Start poses of the total_slots cars of ALL the machines (each takes first_slot..)."""
        if on_ring:
            return poses_on_ring(*ring, total_slots)
        if start_at_light:
            # The loop and open-progress MPC use the same physical waypoint path;
            # seed either controller in the same queue at the selected stop line.
            return poses_queued_at_light(POINTS, total_slots, SVEA_LENGTH, float(spacing),
                                         LIGHT_POS[0], LIGHT_POS[1],
                                         stand_off=float(light_stand_off))
        if on_straight:
            return poses_in_platoon(route_points, total_slots, SVEA_LENGTH, float(initial_gap))
        if total_slots == 1:
            return [(initial_pose_x, initial_pose_y, initial_pose_a)]
        return poses_along_path(POINTS, total_slots)

    def commanded(name: str) -> bool:
        """Does the MPC command this car (speed_source:=mpc)?"""
        return mpc and (not mpc_sel or name in mpc_sel)

    if not is_sim:
        assert len(names_arg) <= 1, f"is_sim:=false is one car: vehicle_names={names_arg}"
        real_name = names_arg[0] if names_arg else "svea_real"
        names = [real_name]
        # On the ring the real car takes its slot, as a simulated car would (unless a pose
        # is given): print it, it is where the car must be put down.
        default_pose = [float(initial_pose_x), float(initial_pose_y), float(initial_pose_a)] == \
            [-7.4, -15.4, 0.9]
        use_slot = default_pose and (on_ring or start_at_light or on_straight or total_slots > 1)
        if use_slot:
            initial_pose_x, initial_pose_y, initial_pose_a = slot_poses()[first_slot]
        print(f"real car {real_name}: initial pose x={float(initial_pose_x):.2f} "
              f"y={float(initial_pose_y):.2f} yaw={float(initial_pose_a):.2f} rad "
              f"({math.degrees(float(initial_pose_a)):.0f} deg)"
              + (f", slot {first_slot} of {total_slots}" if use_slot else ""))
        if os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "").upper() != "LOCALHOST":
            print("several real SVEAs (all in the 'self' namespace) must not share DDS: "
                  "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST on each car")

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
            if follow:
                # the same car following as a simulated car: IDM on first_leader (or alone),
                # or the MPC command on /self/mpc/cmd; V2V name real_name, namespace self
                add_car_following(bl, real_name, first_leader or None,
                                  dict(car_p, mpc=commanded(real_name)), True,
                                  remote_v2v_topic if first_leader else "", ns="self")
                print(f"real car {real_name}: follows {first_leader or 'nobody (leads)'}"
                      f", speed from {'the MPC' if commanded(real_name) else 'the IDM'}")
            else:
                bl.node("my_examples", "static_path_follower.py",
                        name="static_path_follower",
                        params={'points': POINTS,
                                'is_sim': is_sim,
                                'target_velocity': target_velocity,
                                'fillet_radius': fillet_radius,
                                'real_ld': real_ld,
                                'speed_mode': speed_mode,
                                'light_pos': active_light_pos,
                                'light_names': active_light_names,
                                'wait_for_go': wait_for_go,
                                'ring': ring,
                                'map_obstacle_stop': map_obstacle_stop and not on_ring})

                bl.node("my_examples", "acc_estimator.py",
                        name="acc_estimator",
                        params={'cutoff_hz': 1.0})

                # V2V of the real car without car following: its state as JSON, and with
                # first_leader the leader's state and the link monitor
                if names_arg or remote_topics:
                    bl.node("my_examples", "v2v_stack.py", name="v2v",
                            params={"in_topic": "/self/odometry/local",
                                    "in_acc_topic": "/self/estimated_acc",
                                    "cap_topic": "/self/idm/speed_cap",
                                    "json_topic": car_topic,
                                    "leader_json_topic": remote_v2v_topic if first_leader else "",
                                    "vehicle_id": real_name,
                                    "leader_id": first_leader,
                                    "out_pose_topic": "leader/pose",
                                    "out_vel_topic": "leader/velocity",
                                    "out_acc_topic": "leader/acc",
                                    "topic": "leader/pose",          # link monitor
                                    "timeout": 0.5,
                                    "recover_n": 3})
                    print(f"real car: V2V as {real_name} on {car_topic}"
                          + (f", leader {first_leader} on {remote_v2v_topic}" if first_leader else ""))


    if is_sim:
        # Start n_vehicles SVEAs in simulation, each with its own static_path_follower node.
        # n_vehicles == 1: single svea_a at the given initial pose (original behaviour).
        # n_vehicles > 1: vehicles spread evenly along the closed path to avoid overlaps.

        # total_slots / first_slot: with cars on two PCs, each PC takes its own slots of the
        # same spacing, so the cars of the two simulations do not overlap.
        names = names_arg or [vehicle_name(i) for i in range(n_vehicles)]
        slots = slot_poses()
        INITIAL_POSES = dict(zip(names, slots[first_slot:first_slot + n_vehicles]))

        bl.node("nav2_map_server", "map_server",
                name="map_server",
                params=dict(yaml_filename=bl.find('svea_core', f"{MAP_NAME}.yaml"),
                            use_sim_time=False))

        def leader_and_topic(i: int):
            """(leader, its JSON topic if remote else ''): the first car follows first_leader
            (a car of the other PC) when given, the others the car before them."""
            if i == 0 and first_leader:
                return first_leader, remote_v2v_topic
            # the local chain closes on itself only when the ring is all on this PC
            return leader_of(names, i, on_ring and total_slots == n_vehicles), ""

        if follow:
            print("car following: " + ", ".join(
                f"{n} -> {leader_and_topic(i)[0] or 'leads'}" for i, n in enumerate(names)))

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
                    leader, leader_topic = leader_and_topic(i)
                    add_car_following(bl, name, leader, dict(car_p, mpc=commanded(name)),
                                      use_acc_estimator, leader_topic)
                    continue

                bl.node("my_examples", "static_path_follower.py",
                        name="static_path_follower",
                        params={
                            "points": route_points,
                            "is_sim": is_sim,
                            "target_velocity": target_velocity,
                            "fillet_radius": fillet_radius,
                            "real_ld": real_ld,
                            "speed_mode": speed_mode,
                            "light_pos": active_light_pos,
                            'light_names': active_light_names,
                            "wait_for_go": wait_for_go,
                            "localization/base_frame": f"{name}/base_link",
                            "ring": ring,
                            "map_obstacle_stop": map_obstacle_stop and not on_ring,
                        })

                if use_acc_estimator:
                    bl.node("my_examples", "acc_estimator.py",
                            name="acc_estimator",
                            params={'cutoff_hz': 1.0})

    # MPC. Every car of every machine is in mpc_vehicles (ring order); this machine's are
    # `names`. central: the host solves for all and sends the other machines' plans on
    # /<machine>/mpc/cmd_json, where mpc_cmd_relay.py publishes them. replicated: every
    # machine solves for all and commands only its own cars.
    mpc_names = parse_names(mpc_vehicles) or names
    missing = [n for n in names if n not in mpc_names]
    assert not mpc or not missing, f"mpc_vehicles must contain this machine's cars {missing}"
    assert not (mpc and on_ring) or len(mpc_names) == total_slots, \
        f"ring: mpc_vehicles has {len(mpc_names)} cars, total_slots is {total_slots}"
    machines = {}
    for item in str(mpc_machines).split(";"):
        if item.strip():
            m, cars = item.split(":", 1)
            machines[m.strip()] = parse_names(cars)
    cmd_map = [] if is_sim else [f"{names[0]}:/self/mpc/cmd"]   # the real follower listens there
    solver_here = mpc and (mpc_mode == "replicated" or mpc_host)
    if solver_here:
        mpc_common = {"vehicles": mpc_names,
                      "json_topics": [car_topic] + remote_topics,
                      "mode": mpc_mode,
                      "local": names,
                      "machines": [f"{m}:{','.join(c)}" for m, c in machines.items()] or [""],
                      "cmd_topic_map": cmd_map or [""],
                      "plan_len": int(mpc_plan_len),
                      "max_state_age": float(mpc_max_state_age),
                      "car_length": SVEA_LENGTH,
                      "wait_for_go": wait_for_go,
                      "enabled": mpc_enabled,
                      "v_ref": float(mpc_v_ref),
                      "horizon": int(mpc_horizon),
                      "latency": float(mpc_latency),
                      "controlled": mpc_sel or [""],
                      "clock_correction": mpc_clock_correction,
                      **limits,
                      **ss_params}
        print(f"MPC ({mpc_mode}) on {machine_name} for {', '.join(mpc_names)}; commands here for "
              f"{', '.join(names)}" + "".join(f"; {m}: {', '.join(c)}" for m, c in machines.items()
                                              if mpc_mode == "central"))
    if solver_here and on_ring:
        bl.node("my_examples", "ring_mpc_node.py", name="ring_mpc",
                params={**mpc_common, "ring": ring})
    if solver_here and on_straight:
        bl.node("my_examples", "straight_mpc_node.py", name="straight_mpc",
                params={**mpc_common,
                        "path_points": route_points, "light_pos": active_light_pos,
                        "light_names": active_light_names, "use_lights": lights,
                        "gap_ref": float(mpc_gap_ref),
                        "q_v": float(mpc_q_v), "q_g": float(mpc_q_g),
                        "q_dv": float(mpc_q_dv), "r_du": float(mpc_r_du),
                        "rho1": float(mpc_rho1), "rho2": float(mpc_rho2),
                        "robust_stop": mpc_robust_stop})
    if mpc and mpc_mode == "central" and not mpc_host:
        relay_topic = f"/{machine_name}/mpc/cmd_json"
        bl.node("my_examples", "mpc_cmd_relay.py", name="mpc_cmd_relay",
                params={"cmd_topic": relay_topic, "vehicles": names,
                        "cmd_topic_map": cmd_map or [""]})
        print(f"MPC commands for {', '.join(names)} from the central MPC on {relay_topic}")

    # Traffic lights: one node per light, positions from LIGHT_POS (marker only)
    if lights and not light_nodes and not (ring_light and fleet_topic):
        print(f"lights: no light node here, {', '.join(active_light_names)} state from another "
              f"machine (FleetMQ: {', '.join(n + '/state' for n in active_light_names)})")
    if lights and light_nodes:
        for i, light_name in enumerate(active_light_names):
            bl.include("el2425", "traffic_light.xml",
                       name=light_name,
                       pos_x=active_light_pos[2 * i],
                       pos_y=active_light_pos[2 * i + 1],
                       alpha=float(light_alpha),
                       red_time=float(light_red_time),
                       yellow_time=float(light_yellow_time),
                       green_time=float(light_green_time))


    # FleetMQ <-> ROS 2 bridge (ros_fmq_bridge, in the container). It reads the topics from this
    # device's config in the FleetMQ web app (SDK - ROS): it sends v2v_topic and publishes
    # remote_v2v_topic. Needs `sudo fleetmq start stream` on the host.
    if remote_topics:
        bl.node("my_examples", "v2v_batcher.py", name="v2v_batcher",
                params={"in_topic": car_topic, "out_topic": v2v_topic})
        # Older images have a bridge that takes the topics from these parameters instead
        # (names without the leading "/", as in the web app); the newer one ignores them.
        # Unbuffered: the bridge prints its topics ("Publish topics : [...]") with print().
        # The go topics are added only when given (comma separated: not tested with the
        # older bridge, the newer one takes the topics from the web app config).
        pub_topics = [v2v_topic] + ([str(go_topic).strip()] if str(go_topic).strip() else [])
        sub_topics = remote_topics + parse_names(remote_go_topics)
        if fleet_topic:                                      # experiment.py runs on the host
            (pub_topics if fleet_host else sub_topics).append(fleet_topic)
        if solver_here and mpc_mode == "central":          # plans for the other machines
            pub_topics += [f"/{m}/mpc/cmd_json" for m in machines]
        if mpc and mpc_mode == "central" and not mpc_host:  # this machine's plans
            sub_topics.append(f"/{machine_name}/mpc/cmd_json")
        bl.node("ros_fmq_bridge", "bridge_node", name="fleetmq_bridge",
                params={"publishTopics": ",".join(t.strip().lstrip("/") for t in pub_topics),
                        "subscribeTopics": ",".join(t.strip().lstrip("/") for t in sub_topics)},
                env={"PYTHONUNBUFFERED": "1"})

    # Fleet state of experiment.py -> fleet_relay.py: target speed, caps, MPC on/off and config
    if fleet_topic:
        relay_cars = [f"{names[0]}:self"] if not is_sim else names
        bl.node("my_examples", "fleet_relay.py", name="fleet_relay",
                params={"fleet_topic": fleet_topic, "cars": relay_cars,
                        "drive_light": ring_light,
                        "light_pos": [float(v) for v in active_light_pos[:2]] or [0.0, 0.0]})
        print(f"fleet state on {fleet_topic} ("
              + ("experiment.py runs here" if fleet_host else "from another machine")
              + f"), applied to {', '.join(names)}")

    # Start signal from the other machines: go_all.py there -> FleetMQ -> go_relay.py -> /go here
    go_topic = str(go_topic).strip()
    remote_go = parse_names(remote_go_topics)
    if remote_go:
        bl.node("my_examples", "go_relay.py", name="go_relay", params={"go_topics": remote_go})

    # Cars of this PC and of the other one (FleetMQ) as boxes on /v2v/markers, for Foxglove
    if remote_topics and (follow or not is_sim):
        bl.node("my_examples", "v2v_markers.py", name="v2v_markers",
                params={"json_topics": [car_topic] + remote_topics,
                        "local_topic": car_topic})

    if use_foxglove:
        bl.include("foxglove_bridge", "foxglove_bridge_launch.xml")

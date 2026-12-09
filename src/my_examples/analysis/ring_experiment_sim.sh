#!/bin/bash
# The lab experiment (experiment.py + a schedule) in simulation on ONE machine, 9 cars on the
# ring with the light, as in the lab but without FleetMQ:
#
#   bash src/my_examples/analysis/ring_experiment_sim.sh [schedule] [name] [extra launch args]
#   bash ring_experiment_sim.sh ring_light light_sim_01          (default: ring_light)
#   N=8 bash ring_experiment_sim.sh ring_full full_sim_8         (8 cars, as the lab 2026-12-09)
#
# Inside the container. Launches floor2 (track ring, 9 cars svea_a..svea_i, IDM a 0.5 T 1.0,
# same_spacing, MPC, ring_light, fleet_topic /team3/fleet_json), records a bag, runs the
# schedule, stops everything and runs lab_ring_bags.py (figures in bags/<name>_plots).
# Uses ROS_DOMAIN_ID 78 (nothing else must run on it).
SCHED=${1:-ring_light}; NAME=${2:-${SCHED}_sim_$(date +%H%M%S)}
shift 2 2>/dev/null; EXTRA="$*"
N=${N:-9}
CARS=$(for i in $(seq 0 $((N - 1))); do printf "svea_\\x$(printf %x $((97 + i)))\n"; done | paste -sd,)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAGS="$HERE/bags"; LOG="$BAGS/logs_$NAME"; mkdir -p "$LOG"; rm -rf "$BAGS/$NAME"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-78} ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 daemon stop >/dev/null 2>&1

cleanup() {
    pkill -INT -f "ros2 launch my_examples floor2" 2>/dev/null; sleep 4
    pkill -9 -f "sim_svea.py|static_path_follower|acc_estimator.py|v2v_stack.py|ring_mpc_node.py|fleet_relay.py|map_server|static_transform_publisher|ros2 launch my_examples floor2" 2>/dev/null
    sleep 1
}
trap cleanup EXIT

ros2 launch my_examples floor2.launch.py track:=ring n_vehicles:=$N follow:=true actuation_model:=real \
    wait_for_go:=true use_foxglove:=false use_lidar:=false target_velocity:=1.2 \
    idm_accel:=0.5 idm_time_gap:=1.0 idm_min_gap:=0.5 same_spacing:=true \
    mpc:=true mpc_enabled:=false ring_light:=true fleet_topic:=/team3/fleet_json $EXTRA \
    > "$LOG/launch.log" 2>&1 &
for i in $(seq 300); do      # the cars start one after the other
    ros2 topic list 2>/dev/null | grep -q "/${CARS##*,}/idm/speed_cap" && break
    sleep 1
done
echo "stack up after ${i} s"; sleep 5

# length of the schedule (+ margin): background jobs of a script ignore SIGINT, so the
# recorder is stopped by timeout, as in ring_test.sh
DUR=$(ros2 run my_examples experiment.py "$SCHED" --fleet-topic /x --dry-run | head -1 | sed -E 's/.* ([0-9]+) s$/\1/')
timeout -s INT -k 10 $((DUR + 30)) ros2 bag record -s mcap -o "$BAGS/$NAME" /team3/v2v/state_json /mpc/status /mpc/solve_time \
    /mpc/max_slack /mpc/gaps /mpc/cmds /mpc/enable /mpc/config /go /scenario/event /fleet/v_ref \
    /light_a/state > "$LOG/bag.log" 2>&1 &
REC=$!
sleep 3
ros2 run my_examples experiment.py "$SCHED" --fleet-topic /team3/fleet_json --n $((N + 1)) \
    --cars "$CARS" 2>&1 | tee "$LOG/experiment.log"
wait $REC
ANA=(python3 "$HERE/lab_ring_bags.py" --host-bag "$BAGS/$NAME" --vehicles "$CARS" --light-angle 20
     --out "$BAGS/${NAME}_plots")
if python3 -c "import mcap, mcap_ros2" 2>/dev/null; then
    "${ANA[@]}"
else
    echo "analysis (needs pip install mcap mcap-ros2-support matplotlib), e.g. outside the container:"
    echo "  python3 src/my_examples/analysis/lab_ring_bags.py --host-bag src/my_examples/analysis/bags/$NAME \\"
    echo "      --vehicles $CARS --light-angle 20 --out src/my_examples/analysis/bags/${NAME}_plots"
fi

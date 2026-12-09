#!/bin/bash
# Ring road with N cars following each other (IDM over V2V) and one disturbance.
#
#   bash src/my_examples/analysis/ring_test.sh [N] [car] [speed] [duration] [name] [extra launch args]
#   bash ring_test.sh 7 svea_c 0.2 3 ring_7_slow       (default: 7 cars, svea_c at 0.2 m/s for 3 s)
#
# Inside the container. Starts floor2.launch.py track:=ring follow:=true actuation_model:=real,
# sends /go, records a bag, caps the speed of <car> at <speed> for <duration> s about
# T_DIST s after the start, keeps recording for a while, then stops everything.
# Bag: src/my_examples/analysis/bags/<name>.  Plot: python3 ring_waves.py bags/<name>
# Uses ROS_DOMAIN_ID 77 (nothing else must run on it).
# N_GO_EXTRA=1: one more listener on /go (the ring MPC node with mpc:=true).
# T_MPC_ON=<s>: /mpc/enable true that many seconds after /go (launch with mpc:=true
# mpc_enabled:=false): the MPC takes over inside the jam.
N=${1:-7}; CAR=${2:-svea_c}; SPD=${3:-0.2}; DUR=${4:-3}; NAME=${5:-ring_${N}_${CAR}_$(date +%H%M%S)}
shift 5 2>/dev/null; EXTRA="$*"
T_DIST=${T_DIST:-30}      # [s] after /go: disturbance
T_AFTER=${T_AFTER:-50}    # [s] recorded after the disturbance
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAGS="$HERE/bags"; LOG="$BAGS/logs_$NAME"; mkdir -p "$LOG"; rm -rf "$BAGS/$NAME"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 daemon stop >/dev/null 2>&1

cleanup() {
    pkill -INT -f "ros2 launch my_examples floor2" 2>/dev/null; sleep 4
    pkill -9 -f "sim_svea.py|static_path_follower|acc_estimator.py|v2v_stack.py|ring_mpc_node.py|map_server|static_transform_publisher|ros2 launch my_examples floor2" 2>/dev/null
    sleep 1
}
trap cleanup EXIT

ros2 launch my_examples floor2.launch.py track:=ring n_vehicles:=$N follow:=true actuation_model:=real \
    wait_for_go:=true use_foxglove:=false use_lidar:=false $EXTRA > "$LOG/launch.log" 2>&1 &
LAST=svea_$(printf "\\x$(printf %x $((96 + N)))")
for i in $(seq 240); do      # the cars start one after the other
    ros2 topic list 2>/dev/null | grep -q "/$LAST/idm/speed_cap" && break
    sleep 1
done
echo "stack up after ${i} s"; sleep 3

timeout -s INT -k 5 $((T_DIST + DUR + T_AFTER + 5)) ros2 bag record -s mcap -o "$BAGS/$NAME" \
    -e '/svea_[a-z]/(odometry/local|idm/.*|v2v_link_monitor/link_ok|mpc/cmd)|/mpc/.*' > "$LOG/bag.log" 2>&1 &
REC=$!
sleep 2
# disturbance node started now (DDS discovery burst at the start, not during the test)
ros2 run my_examples set_speed.py $CAR $SPD $DUR $((T_DIST + 3)) > "$LOG/set_speed.log" 2>&1 &
sleep 3
ros2 run my_examples go.py $(( N + ${N_GO_EXTRA:-0} ))
if [ -n "$T_MPC_ON" ]; then
    (sleep "$T_MPC_ON"; echo "MPC on"; ros2 topic pub -t 5 -r 2 /mpc/enable std_msgs/msg/Bool "{data: true}" \
        > "$LOG/mpc_enable.log" 2>&1) &
fi
echo "disturbance in $T_DIST s: $CAR at $SPD m/s for $DUR s"
wait $REC
grep -E "^car following" "$LOG/launch.log"
python3 "$HERE/ring_waves.py" "$BAGS/$NAME"

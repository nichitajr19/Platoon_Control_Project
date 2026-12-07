#!/usr/bin/env bash
# Open-lane platoon comparison runner.
# Usage: straight_test.sh [N] [idm|mpc] [duration] [run_name] [launch args...]
set -euo pipefail
N=${1:-7}; MODE=${2:-idm}; DURATION=${3:-90}
NAME=${4:-straight_${MODE}_$(date +%H%M%S)}
for _arg in 1 2 3 4; do (($#)) && shift; done
EXTRA=("$@")
[[ "$MODE" == idm || "$MODE" == mpc ]] || { echo "mode must be idm or mpc" >&2; exit 2; }
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAGS="$HERE/bags"; LOG="$BAGS/logs_$NAME"
mkdir -p "$LOG"; rm -rf "$BAGS/$NAME"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 daemon stop >/dev/null 2>&1 || true

cleanup() {
    pkill -INT -f "ros2 launch my_examples floor2" 2>/dev/null || true
    sleep 3
    pkill -9 -f "sim_svea.py|static_path_follower|acc_estimator.py|v2v_stack.py|straight_mpc_node.py|map_server|static_transform_publisher|ros2 launch my_examples floor2" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

MPC=false; [[ "$MODE" == mpc ]] && MPC=true
ros2 launch my_examples floor2.launch.py track:=straight n_vehicles:="$N" follow:=true \
    mpc:="$MPC" mpc_enabled:=true lights:=true wait_for_go:=true \
    actuation_model:=real use_foxglove:=false use_lidar:=false "${EXTRA[@]}" >"$LOG/launch.log" 2>&1 &
LAST="svea_$(printf "\\x$(printf %x $((96 + N)))")"
for i in $(seq 240); do
    ros2 topic list 2>/dev/null | grep -q "/$LAST/idm/speed_cap" && break
    sleep 1
done
echo "stack up after ${i}s; mode=$MODE"
if [[ "$MPC" == true ]]; then
    for _ in $(seq 30); do
        ros2 topic list 2>/dev/null | grep -qx '/mpc/status' && break
        sleep 1
    done
    if ! ros2 topic list 2>/dev/null | grep -qx '/mpc/status'; then
        echo "Straight MPC did not start; refusing to label this an MPC run." >&2
        echo "Launch log ($LOG/launch.log), last 40 lines:" >&2
        tail -n 40 "$LOG/launch.log" >&2
        exit 1
    fi
fi
sleep 3
timeout -s INT -k 5 $((DURATION + 15)) ros2 bag record -s mcap -o "$BAGS/$NAME" \
    -e '/svea_[a-z]/(odometry/local|idm/.*|mpc/cmd)|/mpc/.*|/light_[a-z]/(state|time_left)' \
    >"$LOG/bag.log" 2>&1 &
REC=$!
sleep 3
ros2 run my_examples go.py "$N"
TOGGLE_AT=${TOGGLE_AT:-0}
if (( TOGGLE_AT > 0 )); then
    sleep "$TOGGLE_AT"
    TOGGLE_TO=${TOGGLE_TO:-false}
    ros2 topic pub --once /mpc/enable std_msgs/msg/Bool "{data: $TOGGLE_TO}"
    REMAIN=$((DURATION - TOGGLE_AT)); (( REMAIN > 0 )) && sleep "$REMAIN"
else
    sleep "$DURATION"
fi
kill -INT "$REC" 2>/dev/null || true
wait "$REC" || true
python3 "$HERE/straight_waves.py" "$BAGS/$NAME"

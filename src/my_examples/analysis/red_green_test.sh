#!/usr/bin/env bash
# Repeatable IDM or centralized MPC red-to-green experiment, isolated to light_a.
#
#   bash src/my_examples/analysis/red_green_test.sh [run_name] [vehicle_count] [idm|mpc]
#
# Launches the floor2 loop, queues all cars before light_a, records an MCAP,
# retries /go for several seconds, and runs until every vehicle clears the light.
# The companion plot is saved beside the bag as <run_name>.png.
set -o pipefail
# Keep background ROS processes in their own process groups with normal signal
# handling so SIGINT can stop ros2 bag record and let it finalize the MCAP.
set -m

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAGS="$HERE/bags"
RUN_NAME="${1:-red_green_idm_$(date +%H%M%S)}"
N_CARS="${2:-5}"
CONTROLLER="${3:-idm}"
LAUNCH_PID=""
REC_PID=""

if [[ -f /opt/svea/jazzy/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/svea/jazzy/setup.bash
fi
WORKSPACE_SETUP="$HERE/../../../install/setup.bash"
if [[ -f "$WORKSPACE_SETUP" ]]; then
    # shellcheck disable=SC1090
    source "$WORKSPACE_SETUP"
fi
if ! command -v ros2 >/dev/null 2>&1; then
    echo "ros2 is not on PATH; source the SVEA/workspace setup first." >&2
    exit 2
fi
if [[ ! "$N_CARS" =~ ^[1-9][0-9]*$ || "$N_CARS" -gt 26 ]]; then
    echo "vehicle_count must be an integer from 1 through 26" >&2
    exit 2
fi
CONTROLLER="${CONTROLLER,,}"
if [[ "$CONTROLLER" != "idm" && "$CONTROLLER" != "mpc" ]]; then
    echo "controller must be idm or mpc" >&2
    exit 2
fi
BASE_RUN_NAME="$RUN_NAME"
RETRY=1
while [[ -e "$BAGS/$RUN_NAME" || -e "$BAGS/logs_$RUN_NAME" ]]; do
    RUN_NAME="${BASE_RUN_NAME}_retry${RETRY}"
    RETRY=$((RETRY + 1))
done
if [[ "$RUN_NAME" != "$BASE_RUN_NAME" ]]; then
    echo "Run name already exists; using $RUN_NAME to preserve the previous bag and logs."
fi
BAG="$BAGS/$RUN_NAME"
LOG="$BAGS/logs_$RUN_NAME"
mkdir -p "$BAGS" "$LOG"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

group_has_live_processes() {
    ps -eo pgid=,stat= | awk -v group="$1" \
        '$1 == group && $2 !~ /^Z/ { live = 1 } END { exit !live }'
}

stop_process_group() {
    local pid="$1"
    [[ -n "$pid" ]] || return 0
    kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
    for _ in $(seq 1 100); do
        group_has_live_processes "$pid" || break
        sleep 0.1
    done
    if group_has_live_processes "$pid"; then
        echo "Process group $pid did not stop on SIGINT; sending SIGTERM." >&2
        kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
        for _ in $(seq 1 30); do
            group_has_live_processes "$pid" || break
            sleep 0.1
        done
    fi
    if group_has_live_processes "$pid"; then
        echo "Process group $pid did not stop on SIGTERM; sending SIGKILL." >&2
        kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
    fi
    wait "$pid" 2>/dev/null || true
}

cleanup() {
    trap - EXIT INT TERM
    [[ -z "$REC_PID" ]] || stop_process_group "$REC_PID"
    [[ -z "$LAUNCH_PID" ]] || stop_process_group "$LAUNCH_PID"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

TRACK=loop
if [[ "$CONTROLLER" == "mpc" ]]; then
    TRACK=straight
fi
LAUNCH_ARGS=(
    "track:=$TRACK"
    "n_vehicles:=$N_CARS" follow:=true actuation_model:=real
    wait_for_go:=true use_foxglove:=false use_lidar:=false
    lights:=true light_count:=1 light_alpha:=0.0
    light_red_time:=20.0 light_yellow_time:=2.0 light_green_time:=5.0
    start_at_light:=true light_stand_off:=0.60 spacing:=1.7 initial_gap:=1.7 target_velocity:=1.2
    idm_time_gap:=0.8 idm_accel:=1.0 lead_strategy:=minimum_time
    map_obstacle_stop:=false
)
if [[ "$CONTROLLER" == "mpc" ]]; then
    # Match the IDM's free-road target, but ease the command-change penalty and
    # predecessor speed matching so followers can accelerate through the green.
    LAUNCH_ARGS+=(mpc:=true mpc_enabled:=true mpc_v_ref:=1.2 mpc_gap_ref:=1.7
        mpc_q_v:=1.5 mpc_q_g:=0.5 mpc_q_dv:=0.75 mpc_r_du:=4.0
        mpc_rho1:=1000.0 mpc_rho2:=1000.0)
else
    LAUNCH_ARGS+=(mpc:=false)
fi

ros2 launch my_examples floor2.launch.py "${LAUNCH_ARGS[@]}" > "$LOG/launch.log" 2>&1 &
LAUNCH_PID=$!

echo "Starting $N_CARS-car $CONTROLLER red-to-green run on ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "Waiting for the stack; launch log: $LOG/launch.log"
LAST_LETTER="$(printf "\\$(printf '%03o' $((96 + N_CARS)))")"
LAST_CAR="svea_$LAST_LETTER"
READY=0
for _ in $(seq 1 240); do
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "floor2 launch exited early; see $LOG/launch.log" >&2
        exit 1
    fi
    if ros2 topic list 2>/dev/null | grep -q "/$LAST_CAR/idm/speed_cap"; then
        READY=1
        break
    fi
    sleep 1
done
if [[ "$READY" -ne 1 ]]; then
    echo "Timed out waiting for $LAST_CAR; see $LOG/launch.log" >&2
    exit 1
fi
if [[ "$CONTROLLER" == "mpc" ]]; then
    echo "Waiting for the centralized MPC status topic..."
    MPC_READY=0
    for _ in $(seq 1 30); do
        if ros2 topic list 2>/dev/null | grep -Fxq "/mpc/status"; then
            MPC_READY=1
            break
        fi
        sleep 1
    done
    if [[ "$MPC_READY" -ne 1 ]]; then
        echo "Straight MPC did not start; see $LOG/launch.log. No scenario was recorded." >&2
        exit 1
    fi
    echo "Straight MPC is ready."
fi
sleep 3

ros2 bag record -s mcap -o "$BAG" \
    -e '/svea_[a-z]/odometry/local|/light_a/(state|time_left)|/scenario/event|/mpc/(status|max_slack|solve_time)' \
    > "$LOG/bag.log" 2>&1 &
REC_PID=$!
sleep 2

python3 "$HERE/red_green_scenario.py" --cars "$N_CARS" \
    --leader-cap 1.0 --red-min-left 17 --phase-timeout 90 \
    --go-repeat 0.5 --go-duration 8 --run-timeout 150 2>&1 | tee "$LOG/scenario.log"
SCENARIO_STATUS=$?

echo "Scenario finished; stopping the MCAP recorder and closing the bag..."
if kill -0 "$REC_PID" 2>/dev/null; then
    # Signal the whole ros2 process group so a CLI wrapper cannot leave the
    # recorder child running after its parent receives SIGINT.
    stop_process_group "$REC_PID"
fi
REC_PID=""

echo "Bag closed; generating the speed/traffic-light plot..."
python3 "$HERE/red_green_plot.py" "$BAG" --controller "$CONTROLLER" 2>&1 | tee "$LOG/plot.log"
PLOT_STATUS=$?
echo "MCAP: $BAG"
echo "Plot: $BAG.png"
if [[ "$SCENARIO_STATUS" -ne 0 ]]; then
    echo "Scenario did not confirm every car passed the light; inspect the plot and logs." >&2
    exit "$SCENARIO_STATUS"
fi
exit "$PLOT_STATUS"

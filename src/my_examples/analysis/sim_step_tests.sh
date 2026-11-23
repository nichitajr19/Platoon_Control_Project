#!/bin/bash
# Step tests of the SIMULATED car, with and without the actuation delay.
#
#   bash src/my_examples/analysis/sim_step_tests.sh [run_id]     (inside the container)
#
# For each actuation model (ideal, real) and program (small_steps, low_map) it starts
# the simulator, records a bag and runs step_test.py once. Bags go to
#   src/my_examples/analysis/bags/step_<program>_sim_<model>_<run_id>
# (same names as the real-car bags, so step_fit.py and the figures read them).
# About 4 minutes in total. Uses its own ROS_DOMAIN_ID (default 77): nothing else
# must be running on it.
#
# Figures afterwards: python3 team3_docs/sim_delay/make_figures.py

RUN=${1:-01}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAGS="$HERE/bags"
LOGS="$BAGS/logs_sim_steps_$RUN"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-77}
mkdir -p "$LOGS"

cleanup() {
    pkill -INT -f "ros2 launch my_examples step_test.launch.py" 2>/dev/null; sleep 3
    pkill -9 -f "sim_svea.py|sim_lidar.py|step_test.py|acc_estimator.py|map_server|static_transform_publisher|ros2 launch my_examples step_test" 2>/dev/null
    sleep 2
}
trap cleanup EXIT

run() {  # model program duration[s]
    local model=$1 program=$2 dur=$3
    local name="step_${program}_sim_${model}_${RUN}"
    echo "=== $name"
    rm -rf "$BAGS/$name"

    ros2 launch my_examples step_test.launch.py is_sim:=true use_foxglove:=false \
        start_test:=false actuation_model:=$model > "$LOGS/$name.launch.log" 2>&1 &
    for i in $(seq 120); do      # the stack starts node after node
        ros2 topic list 2>/dev/null | grep -q /svea_a/estimated_acc && break
        sleep 1
    done
    sleep 3
    grep -h "actuation " "$LOGS/$name.launch.log" | tail -1

    timeout -s INT -k 5 $((dur + 4)) ros2 bag record -s mcap -o "$BAGS/$name" \
        -e '/svea_a/(step/.*|odometry/local|mavros/wheel_odometry/velocity)' \
        > "$LOGS/$name.bag.log" 2>&1 &
    local rec=$!
    sleep 2
    timeout -s INT $dur ros2 run my_examples step_test.py --ros-args -r __ns:=/svea_a \
        -p localization/base_frame:=svea_a/base_link -p program:=$program -p cycles:=1 \
        -p wait_for_go:=false -p follow_path:=true > "$LOGS/$name.step.log" 2>&1
    wait $rec
    cleanup
}

for model in ideal real; do
    run $model small_steps 30
    run $model low_map 40
done

echo
echo "Bags in $BAGS. Check: python3 $HERE/step_fit.py $BAGS/step_*_sim_real_$RUN --out /tmp/fit_sim_real"

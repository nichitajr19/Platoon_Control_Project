#!/bin/bash
# The week-5 ghost-jam runs (ring_test.sh: 7 cars, svea_c at 0.2 m/s for 3 s) with the MPC.
# For each IDM (a, T) of week 5, the MPC gets the same spacing and acceleration
# (h = T, d_min = s0 = 0.5, a_acc = a, v_ref = v0 = 1.2); the IDM is unchanged.
#
#   bash src/my_examples/analysis/ring_vs_idm_batch.sh [scenario ...]     (inside the container)
#
# Scenarios: idm mpc mpc_pf mpc_paper mpc_3of7 mpc_1of7 mpc_late (default: all).
# PARAMS="0.5 1.0" runs one (a, T) only (default: the three of week 5, ';'-separated).
# Bags: analysis/bags/vs_<scenario>_a<a>_T<T>. Figures: python3 ring_vs_idm_plot.py
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCEN=${*:-idm mpc mpc_pf mpc_paper mpc_3of7 mpc_1of7 mpc_late}
export T_DIST=${T_DIST:-30} T_AFTER=${T_AFTER:-115}
IFS=';' read -ra PLIST <<< "${PARAMS:-1.0 1.5;1.0 0.8;0.5 1.0}"
for P in "${PLIST[@]}"; do
    set -- $P; A=$1; T=$2
    IDM="idm_accel:=$A idm_time_gap:=$T"
    MPC="mpc:=true mpc_time_gap:=$T mpc_min_gap:=0.5 mpc_accel:=$A mpc_v_ref:=1.2"
    for S in $SCEN; do
        NAME=vs_${S}_a${A}_T${T}
        echo "=== $NAME ($(date +%H:%M:%S))"
        case $S in
            idm)       N_GO_EXTRA=0 bash "$HERE/ring_test.sh" 7 svea_c 0.2 3 $NAME $IDM ;;
            mpc)       N_GO_EXTRA=1 bash "$HERE/ring_test.sh" 7 svea_c 0.2 3 $NAME $IDM $MPC ;;
            mpc_pf)    N_GO_EXTRA=1 bash "$HERE/ring_test.sh" 7 svea_c 0.2 3 $NAME $IDM $MPC mpc_string_stab:=pf ;;
            mpc_paper) N_GO_EXTRA=1 bash "$HERE/ring_test.sh" 7 svea_c 0.2 3 $NAME $IDM $MPC mpc_string_stab:=paper ;;
            mpc_3of7)  N_GO_EXTRA=1 bash "$HERE/ring_test.sh" 7 svea_c 0.2 3 $NAME $IDM $MPC mpc_controlled:=svea_a,svea_d,svea_f ;;
            mpc_1of7)  N_GO_EXTRA=1 bash "$HERE/ring_test.sh" 7 svea_c 0.2 3 $NAME $IDM $MPC mpc_controlled:=svea_d ;;
            mpc_late)  N_GO_EXTRA=1 T_MPC_ON=$((T_DIST + 40)) bash "$HERE/ring_test.sh" 7 svea_c 0.2 3 $NAME $IDM $MPC mpc_enabled:=false ;;
            *) echo "unknown scenario $S"; exit 1 ;;
        esac > "$HERE/bags/$NAME.out" 2>&1
        grep -A9 "^car  " "$HERE/bags/$NAME.out" | head -9
    done
done
echo "done $(date +%H:%M:%S)"

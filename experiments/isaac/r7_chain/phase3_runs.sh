#!/usr/bin/env bash
# Phase-3 diagnostic runs (no scoring changes). Sequential; stops if a GPU compute process exists.
# Env: XGP_R7_ROOT, XGP_R7_PYTHON; code = $XGP_R7_ROOT/code_cfe4c64 (patched readback overlay).
set -u
R=${XGP_R7_ROOT:?}
export XGP_R7_CODE=$R/code_cfe4c64
H=$R/helpers
O=$R/output/p3
L=$R/logs/p3
mkdir -p "$O" "$L"
PT=$XGP_R7_CODE/tests/acceptance/isaac/stick_click_protocol.json
P3=$XGP_R7_CODE/tests/acceptance/isaac/stick_click_t3_point_v2.json
run() {  # name, env assignments..., -- , args...
  local name=$1; shift
  local envs=()
  while [ "$1" != "--" ]; do envs+=("$1"); shift; done; shift
  if [ -n "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]; then echo "STOP gpu busy before $name"; exit 2; fi
  [ -f "$O/$name/result.json" ] && grep -q '"status": "\(passed\|failed_physics\|completed\)"' "$O/$name/result.json" && { echo "skip $name"; return; }
  local s=$(date +%s)
  env "${envs[@]}" XGP_R7_KIT_LOG=$L/kit_$name.log bash $H/run_remote.sh "$@" --output $O/$name > $L/$name.log 2>&1
  echo "$name exit=$? dur=$(( $(date +%s)-s ))"
}
T4="$H/t4_contact_diag.py"
PF="$H/point_force_diag.py"
# 1. centred-stall observation (extended joint readbacks)
run stall_r7_L3 X=0 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
run stall_baseline_L3 X=0 -- $T4 --resources $R/resources/baseline --protocol $PT --test T4 --case-id L3
# 3a. T3P-path point force at the T4 stall contact point, axial (shell vertical), no horizontal
run a_r7_left_center_8.14 X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 8.14
run a_r7_left_center_16 X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 16
run a_baseline_left_center_8.14 X=0 -- $PF --resources $R/resources/baseline --protocol $P3 --side left --point-local-mm=-0.0121,0.0158,16.7371 --vertical-force 8.14
run a_baseline_left_center_16 X=0 -- $PF --resources $R/resources/baseline --protocol $P3 --side left --point-local-mm=-0.0121,0.0158,16.7371 --vertical-force 16
run a_r7_right_center_8.14 X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side right --point-local-mm=-0.0002,0.0001,16.7321 --vertical-force 8.14
run a_r7_right_center_16 X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side right --point-local-mm=-0.0002,0.0001,16.7321 --vertical-force 16
run a_baseline_right_center_8.14 X=0 -- $PF --resources $R/resources/baseline --protocol $P3 --side right --point-local-mm=0.0036,-0.0065,16.7356 --vertical-force 8.14
run a_baseline_right_center_16 X=0 -- $PF --resources $R/resources/baseline --protocol $P3 --side right --point-local-mm=0.0036,-0.0065,16.7356 --vertical-force 16
# 3a controls: the T3P point itself, without and with the T3P 1 N horizontal force
run a_r7_left_t3p_point_vertical_only_8.14 X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=4.7949,0.0,17.0709 --vertical-force 8.14
run a_r7_left_t3p_point_with_1N_horizontal_8.14 X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=4.7949,0.0,17.0709 --vertical-force 8.14 --horizontal-force 1
# 3a with the cone disabled (diagnostic USD copy)
run ac_r7_left_center_8.14_cone_off X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 8.14 --disable-cone
run ac_r7_left_center_16_cone_off X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 16 --disable-cone
# 3b. T4 probe path translated off-axis along body +x on R7
for d in 0.00025 0.0005 0.001; do
  run b_r7_L3_probe_x+$d XGP_DIAG_PROBE_OFFSET_M=$d,0,0 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
done
# 3c. T4 with the cone loop joint disabled (diagnostic USD copy)
run c_r7_L3_cone_off XGP_DIAG_DISABLE_CONE=1 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
run c_r7_R3_cone_off XGP_DIAG_DISABLE_CONE=1 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id R3
run c_baseline_L3_cone_off XGP_DIAG_DISABLE_CONE=1 -- $T4 --resources $R/resources/baseline --protocol $PT --test T4 --case-id L3
echo PHASE3_DONE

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
# 3h. T3P-path point force at the T4 stall contact point with the T1 zero-tilt fixture
run h_r7_left_center_8.14_tilt_hold X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 8.14 --hold-tilt
run h_r7_left_center_16_tilt_hold X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 16 --hold-tilt
run h_baseline_left_center_16_tilt_hold X=0 -- $PF --resources $R/resources/baseline --protocol $P3 --side left --point-local-mm=-0.0121,0.0158,16.7371 --vertical-force 16 --hold-tilt
# 3d. T4 with the click max joint velocity raised at runtime (native set_dof_max_velocities)
run d_r7_L3_click_vmax10 XGP_DIAG_CLICK_MAX_VELOCITY=10 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
run d_r7_R3_click_vmax10 XGP_DIAG_CLICK_MAX_VELOCITY=10 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id R3
run d_baseline_L3_click_vmax10 XGP_DIAG_CLICK_MAX_VELOCITY=10 -- $T4 --resources $R/resources/baseline --protocol $PT --test T4 --case-id L3
run d_baseline_R3_click_vmax10 XGP_DIAG_CLICK_MAX_VELOCITY=10 -- $T4 --resources $R/resources/baseline --protocol $PT --test T4 --case-id R3
# 3e. T4 with more articulation velocity iterations (diagnostic USD copy)
run e_r7_L3_velocity_iters4 XGP_DIAG_VELOCITY_ITERATIONS=4 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
echo PHASE3B_DONE

#!/usr/bin/env bash
# Phase-4 end-stop chatter diagnostics (no scoring changes, no src/ edits). Every run sets the
# click max joint velocity to 10 m/s at runtime (as phase-3 variant d). Sequential; GPU guard.
# Env: XGP_R7_ROOT, XGP_R7_PYTHON; code = $XGP_R7_ROOT/code_cfe4c64 (patched readback overlay).
set -u
R=${XGP_R7_ROOT:?}
export XGP_R7_CODE=$R/code_cfe4c64
H=$R/helpers
O=$R/output/p4
L=$R/logs/p4
mkdir -p "$O" "$L"
PT=$XGP_R7_CODE/tests/acceptance/isaac/stick_click_protocol.json
P3=$XGP_R7_CODE/tests/acceptance/isaac/stick_click_t3_point_v2.json
for dt in 0.002 0.001; do
  python3 -I -c "import json,sys;p=json.load(open(sys.argv[1]));p['dt_s']=float(sys.argv[2]);open(sys.argv[3],'w').write(json.dumps(p,indent=2))" $PT $dt $O/protocol_dt_$dt.json
done
run() {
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
V=XGP_DIAG_CLICK_MAX_VELOCITY=10
# 1. characterization
run char_r7_L3 $V -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
run char_baseline_L3 $V -- $T4 --resources $R/resources/baseline --protocol $PT --test T4 --case-id L3
# 2a. constant applied point force at the T4 contact point (T3P path), holding past the stop
run a_r7_left_center_8.14_tilt_hold X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 8.14 --hold-tilt --click-max-velocity 10
run a_r7_left_center_16_tilt_hold X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 16 --hold-tilt --click-max-velocity 10
run a_baseline_left_center_16_tilt_hold X=0 -- $PF --resources $R/resources/baseline --protocol $P3 --side left --point-local-mm=-0.0121,0.0158,16.7371 --vertical-force 16 --hold-tilt --click-max-velocity 10
run a_r7_left_center_16_free_tilt X=0 -- $PF --resources $R/resources/r7 --protocol $P3 --side left --point-local-mm=0.0011,0.0,16.7263 --vertical-force 16 --click-max-velocity 10
# 2b. probe PD gains x0.5 / x2 (stiffness and damping together), probe mass x2
run b_r7_L3_gain_x0.5 $V XGP_DIAG_PROBE_GAIN_SCALE=0.5 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
run b_r7_L3_gain_x2 $V XGP_DIAG_PROBE_GAIN_SCALE=2 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
run b_r7_L3_mass_x2 $V XGP_DIAG_PROBE_MASS_SCALE=2 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
# 2c. physics dt 4 ms (= char) vs 2 ms and 1 ms substeps; press controller and probe force stay at 4 ms
run c_r7_L3_physics_dt_0.002 $V XGP_DIAG_PHYSICS_SUBSTEPS=2 -- $T4 --resources $R/resources/r7 --protocol $O/protocol_dt_0.002.json --test T4 --case-id L3
run c_r7_L3_physics_dt_0.001 $V XGP_DIAG_PHYSICS_SUBSTEPS=4 -- $T4 --resources $R/resources/r7 --protocol $O/protocol_dt_0.001.json --test T4 --case-id L3
# 2d. articulation solver position iterations x2 (32 -> 64), diagnostic USD copy
run d_r7_L3_position_iters64 $V XGP_DIAG_POSITION_ITERATIONS=64 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
# 2e. PhysxLimitAPI soft-limit stiffness/damping on the click joints (documented unsupported for articulation joints)
run e_r7_L3_physx_limit_api_soft X=0 $V XGP_DIAG_CLICK_LIMIT_API=100000,50 -- $T4 --resources $R/resources/r7 --protocol $PT --test T4 --case-id L3
echo PHASE4_DONE

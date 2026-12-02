#!/usr/bin/env bash
# Isaac 4 ms stick-tilt diagnosis, step 1-2: full frozen T4 suites (v1 and v2), one Isaac process at a time.
# Variants: scene config production vs physx_default on GPU; production on CPU; a production GPU rerun.
# Env: XGP_R7_ROOT (private dir with code_main/ and resources/main/), XGP_R7_PYTHON.
set -u
P=${XGP_R7_ROOT:?}
guard() {
  for _ in $(seq 12); do
    if [ -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]; then return 0; fi
    sleep 5
  done
  echo "STOP gpu busy: $(nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader | tr '\n' ' ')"; exit 2
}
run() {
  local variant=$1 suite=$2 device=$3; shift 3
  local C=$P/code_main/tests/acceptance
  local CASES=$(python3 -I -c "import json;print(' '.join(c['case_id'] for c in json.load(open('$C/data/ruling20_sdf303_$suite.json'))['cases']))")
  for case in $CASES; do
    local out=$P/output/$variant/T4_$case
    if [ -f $out/result.json ] && grep -q '"status": "\(passed\|failed_physics\)"' $out/result.json; then continue; fi
    guard; mkdir -p $P/logs/$variant
    XGP_R7_DEVICE=$device XGP_R7_TIMEOUT_S=1800 XGP_R7_CODE=$P/code_main XGP_R7_KIT_LOG=$P/logs/$variant/kit_$case.log \
      bash $P/helpers/run_remote.sh tests.acceptance.isaac.stick_click --resources $P/resources/main --output $out \
      --protocol $C/isaac/stick_click_protocol.json --test T4 --case-id $case --suite $C/data/ruling20_sdf303_$suite.json "$@" \
      > $P/logs/$variant/$case.log 2>&1
    echo "$variant $case exit=$? $(python3 -I -c "import json;d=json.load(open('$out/result.json'));print(d['status'],(d.get('score') or {}).get('target_min'))" 2>/dev/null)"
  done
  echo "VARIANT_DONE $variant"
}
run v1_default_gpu v1 cuda:0 --scene-config physx_default
run v2_production_gpu v2 cuda:0 --scene-config production
run v2_default_gpu v2 cuda:0 --scene-config physx_default
run v1_production_cpu v1 cpu --scene-config production
run v2_production_cpu v2 cpu --scene-config production
run v1_production_gpu v1 cuda:0 --scene-config production
echo TILT_SUITES_DONE

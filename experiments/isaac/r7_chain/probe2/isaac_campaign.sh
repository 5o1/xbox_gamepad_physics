#!/usr/bin/env bash
# Isaac T4 campaign for the probe v2 task: one process per case, sequential, GPU guard.
# Env: XGP_R7_ROOT (run dir with code/, helpers/, resources/rel), XGP_R7_PYTHON.
set -u
P=${XGP_R7_ROOT:?}
export XGP_R7_CODE=$P/code
C=$P/code/tests/acceptance
R=$P/resources/rel
PT=$C/isaac/stick_click_protocol.json
V2=$C/data/ruling20_sdf303_v2.json
CASES=$(python3 -I -c "import json;print(' '.join(c['case_id'] for c in json.load(open('$C/data/ruling20_sdf303_v1.json'))['cases']))")
run() {  # variant entry extra-args...
  local variant=$1 entry=$2; shift 2
  for case in $CASES; do
    local out=$P/output/$variant/T4_$case
    if [ -f $out/result.json ] && grep -q '"status": "\(passed\|failed_physics\)"' $out/result.json; then continue; fi
    # A finishing Kit process can still hold the GPU for a few seconds: re-check for up to
    # 60 s and stop only if a compute process persists (never compete with another job).
    local busy=1
    for _ in 1 2 3 4 5 6 7 8 9 10 11 12; do
      if [ -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]; then busy=0; break; fi
      sleep 5
    done
    if [ $busy = 1 ]; then echo "STOP gpu busy before $variant $case: $(nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader | tr '\n' ' ')"; exit 2; fi
    mkdir -p $P/logs/$variant
    local s=$(date +%s)
    XGP_R7_KIT_LOG=$P/logs/$variant/kit_$case.log bash $P/helpers/run_remote.sh $entry --resources $R --output $out \
      --protocol $PT --test T4 --case-id $case "$@" > $P/logs/$variant/$case.log 2>&1
    echo "$variant $case exit=$? dur=$(( $(date +%s)-s )) $(python3 -I -c "import json;d=json.load(open('$out/result.json'));print(d['status'],(d.get('score') or {}).get('target_min'))" 2>/dev/null)"
  done
}
ST=tests.acceptance.isaac.stick_click
VW=$P/helpers/vmax_wrapper.py
run v2_004 $ST --suite $V2
run v1_004 $ST
run v2_001 $ST --suite $V2 --timestep 0.001
run v1_001 $ST --timestep 0.001
run v2_vmax10_004 $VW --suite $V2
run v2_vmax10_001 $VW --suite $V2 --timestep 0.001
echo ISAAC_CAMPAIGN_DONE

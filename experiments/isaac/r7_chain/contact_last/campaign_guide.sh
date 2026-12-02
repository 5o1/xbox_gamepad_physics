#!/usr/bin/env bash
# Isaac frozen v1 T4 with the Guide-carved collision (main code), 4 ms and 1 ms; runs after the Pair campaign.
set -u
P=${XGP_R7_ROOT:?}
until grep -q "ISAAC_PAIR_DONE\|STOP" $P/campaign.out 2>/dev/null; do sleep 30; done
guard() {
  for _ in 1 2 3 4 5 6 7 8 9 10 11 12; do
    if [ -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]; then return 0; fi
    sleep 5
  done
  echo "STOP gpu busy: $(nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader | tr '\n' ' ')"; exit 2
}
run() {
  local variant=$1; shift
  local C=$P/code_base/tests/acceptance R=$P/resources/swept
  local CASES=$(python3 -I -c "import json;print(' '.join(c['case_id'] for c in json.load(open('$C/data/ruling20_sdf303_v1.json'))['cases']))")
  for case in $CASES; do
    local out=$P/output/$variant/T4_$case
    if [ -f $out/result.json ] && grep -q '"status": "\(passed\|failed_physics\)"' $out/result.json; then continue; fi
    guard; mkdir -p $P/logs/$variant
    XGP_R7_CODE=$P/code_base XGP_R7_KIT_LOG=$P/logs/$variant/kit_$case.log bash $P/helpers/run_remote.sh tests.acceptance.isaac.stick_click \
      --resources $R --output $out --protocol $C/isaac/stick_click_protocol.json --test T4 --case-id $case "$@" > $P/logs/$variant/$case.log 2>&1
    echo "$variant $case exit=$? $(python3 -I -c "import json;d=json.load(open('$out/result.json'));print(d['status'],(d.get('score') or {}).get('target_min'))" 2>/dev/null)"
  done
}
run swept_004
run swept_001 --timestep 0.001
echo ISAAC_GUIDE_DONE

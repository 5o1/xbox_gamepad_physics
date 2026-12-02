#!/usr/bin/env bash
# Isaac frozen v1 T4, base (main) vs branch (Pair axis fix), 4 ms then 1 ms; one process at a time, GPU guard.
set -u
P=${XGP_R7_ROOT:?}
guard() {
  for _ in 1 2 3 4 5 6 7 8 9 10 11 12; do
    if [ -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]; then return 0; fi
    sleep 5
  done
  echo "STOP gpu busy: $(nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader | tr '\n' ' ')"; exit 2
}
run() {  # variant tree extra-args...
  local variant=$1 tree=$2; shift 2
  local C=$P/code_$tree/tests/acceptance R=$P/resources/$tree
  local CASES=$(python3 -I -c "import json;print(' '.join(c['case_id'] for c in json.load(open('$C/data/ruling20_sdf303_v1.json'))['cases']))")
  for case in $CASES; do
    local out=$P/output/$variant/T4_$case
    if [ -f $out/result.json ] && grep -q '"status": "\(passed\|failed_physics\)"' $out/result.json; then continue; fi
    guard; mkdir -p $P/logs/$variant
    XGP_R7_CODE=$P/code_$tree XGP_R7_KIT_LOG=$P/logs/$variant/kit_$case.log bash $P/helpers/run_remote.sh tests.acceptance.isaac.stick_click \
      --resources $R --output $out --protocol $C/isaac/stick_click_protocol.json --test T4 --case-id $case "$@" > $P/logs/$variant/$case.log 2>&1
    echo "$variant $case exit=$? $(python3 -I -c "import json;d=json.load(open('$out/result.json'));print(d['status'],(d.get('score') or {}).get('target_min'))" 2>/dev/null)"
  done
}
run branch_004 branch
run base_004 base
run branch_001 branch --timestep 0.001
run base_001 base --timestep 0.001
echo ISAAC_PAIR_DONE

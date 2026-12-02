#!/usr/bin/env bash
# Isaac frozen v1 T4 (protocol dt) for base (main) and branch (no velocity caps): one process per
# case, sequential, GPU guard. Every T4 process also runs the USD and native readbacks.
# Env: XGP_R7_ROOT (run dir with code_base/, code_branch/, helpers/, resources/{base,branch}), XGP_R7_PYTHON.
set -u
P=${XGP_R7_ROOT:?}
run() {  # variant tree
  local variant=$1 tree=$2
  local C=$P/code_$tree/tests/acceptance R=$P/resources/$tree
  local CASES=$(python3 -I -c "import json;print(' '.join(c['case_id'] for c in json.load(open('$C/data/ruling20_sdf303_v1.json'))['cases']))")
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
    XGP_R7_CODE=$P/code_$tree XGP_R7_KIT_LOG=$P/logs/$variant/kit_$case.log bash $P/helpers/run_remote.sh \
      tests.acceptance.isaac.stick_click --resources $R --output $out \
      --protocol $C/isaac/stick_click_protocol.json --test T4 --case-id $case > $P/logs/$variant/$case.log 2>&1
    echo "$variant $case exit=$? dur=$(( $(date +%s)-s )) $(python3 -I -c "import json;d=json.load(open('$out/result.json'));print(d['status'],(d.get('score') or {}).get('target_min'))" 2>/dev/null)"
  done
}
run branch_v1_004 branch
run base_v1_004 base
echo ISAAC_CAMPAIGN_DONE

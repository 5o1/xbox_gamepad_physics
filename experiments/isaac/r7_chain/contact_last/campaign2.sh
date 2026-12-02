#!/usr/bin/env bash
# Isaac contact-last x external-forces flag on selected T4 cases (GPU, authored iterations). Diagnostic.
set -u
P=${XGP_R7_ROOT:?}
export XGP_R7_CODE=$P/code
C=$P/code/tests/acceptance; R=$P/resources/rel; PT=$C/isaac/stick_click_protocol.json
guard() {
  for _ in 1 2 3 4 5 6 7 8 9 10 11 12; do
    if [ -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]; then return 0; fi
    sleep 5
  done
  echo "STOP gpu busy: $(nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader | tr '\n' ' ')"; exit 2
}
t4() {
  local variant=$1 dev=$2 case=$3; shift 3
  local out=$P/output/$variant/T4_$case
  if [ -f $out/result.json ] && grep -q '"status": "\(passed\|failed_physics\)"' $out/result.json; then return; fi
  guard; mkdir -p $P/logs/$variant
  local s=$(date +%s)
  env "$@" XGP_R7_DEVICE=$dev XGP_R7_KIT_LOG=$P/logs/$variant/kit_$case.log bash $P/helpers/run_remote.sh $P/helpers/isaac_t4_contact_last.py \
    --resources $R --output $out --protocol $PT --test T4 --case-id $case > $P/logs/$variant/$case.log 2>&1
  echo "$variant $case exit=$? dur=$(( $(date +%s)-s )) $(python3 -I -c "import json;d=json.load(open('$out/result.json'));print(d['status'],(d.get('score') or {}).get('target_min'),((d.get('score') or {}).get('termination') or {}).get('reason'))" 2>/dev/null)"
}
for case in L3 R3 Guide A View Menu LB Dpad_up; do
  for cl in 0 1; do t4 ext1_cuda_cl$cl cuda:0 $case XGP_EXT_FORCES=1 XGP_CONTACT_LAST=$cl; done
done
echo CAMPAIGN2_DONE

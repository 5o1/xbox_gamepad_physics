#!/usr/bin/env bash
# Isaac contact-last campaign (diagnostic): 1-DOF light key, Guide T4 variants, full v1 T4 suite.
# One process at a time with a GPU guard; Env: XGP_R7_ROOT (run dir: code/, helpers/, resources/rel), XGP_R7_PYTHON.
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
lk() {  # name device args...
  local name=$1 dev=$2; shift 2
  [ -f $P/output/lk/$name.json ] && grep -q '"status": "ok"' $P/output/lk/$name.json && return
  guard; mkdir -p $P/logs/lk $P/output/lk
  XGP_R7_DEVICE=$dev XGP_R7_KIT_LOG=$P/logs/lk/kit_$name.log bash $P/helpers/run_remote.sh $P/helpers/isaac_light_key.py \
    --out $P/output/lk/$name.json "$@" > $P/logs/lk/$name.log 2>&1
  echo "lk $name exit=$? $(tail -1 $P/logs/lk/$name.log | cut -c1-220)"
}
t4() {  # variant device case env...
  local variant=$1 dev=$2 case=$3; shift 3
  local out=$P/output/$variant/T4_$case
  if [ -f $out/result.json ] && grep -q '"status": "\(passed\|failed_physics\)"' $out/result.json; then return; fi
  guard; mkdir -p $P/logs/$variant
  env "$@" XGP_R7_DEVICE=$dev XGP_R7_KIT_LOG=$P/logs/$variant/kit_$case.log bash $P/helpers/run_remote.sh $P/helpers/isaac_t4_contact_last.py \
    --resources $R --output $out --protocol $PT --test T4 --case-id $case > $P/logs/$variant/$case.log 2>&1
  echo "$variant $case exit=$? $(python3 -I -c "import json;d=json.load(open('$out/result.json'));print(d['status'],(d.get('score') or {}).get('target_min'),((d.get('score') or {}).get('termination') or {}).get('reason'))" 2>/dev/null)"
}
for dev in cpu cuda:0; do d=${dev%%:*}; for cl in 0 1; do for n in 10 32 64; do
  lk ${d}_cl${cl}_n${n}_F0.2 $dev --contact-last $cl --pos $n --vel 1 --force 0.2
done; lk ${d}_cl${cl}_n10_F1.0 $dev --contact-last $cl --pos 10 --vel 1 --force 1.0; done; done
for dev in cuda:0 cpu; do d=${dev%%:*}; for cl in 0 1; do
  t4 guide_${d}_cl${cl}_authored $dev Guide XGP_CONTACT_LAST=$cl
  t4 guide_${d}_cl${cl}_10_1 $dev Guide XGP_CONTACT_LAST=$cl XGP_GAMEPAD_ITERS=10,1 XGP_PROBE_ITERS=10,1
done; done
echo PART12_DONE
CASES=$(python3 -I -c "import json;print(' '.join(c['case_id'] for c in json.load(open('$C/data/ruling20_sdf303_v1.json'))['cases']))")
for cl in 0 1; do for case in $CASES; do t4 suite_cuda_cl$cl cuda:0 $case XGP_CONTACT_LAST=$cl; done; done
echo CAMPAIGN_DONE
